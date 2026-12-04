#include "aec.h"
#include "pico.h"
#include <stdint.h>
#include <string.h>

#define TAPS  256
#define FRAME 128

// PCM counts are used directly throughout.
// Mirrored history makes all tap loops contiguous.
static float history[2 * TAPS];
static float active[TAPS];
static float candidate[TAPS];
static unsigned head;
static float previous_far_peak;
static unsigned hold_frames;
static unsigned better_frames;
static unsigned worse_frames;

static inline float magnitude(float x) {
    return x < 0.0f ? -x : x;
}

static inline int16_t pcm16(float x) {
    if (x >= 32767.0f) return 32767;
    if (x <= -32768.0f) return -32768;
    return (int16_t)(x >= 0.0f ? x + 0.5f : x - 0.5f);
}

void aec_init(void) {
    memset(history, 0, sizeof(history));
    memset(active, 0, sizeof(active));
    memset(candidate, 0, sizeof(candidate));
    head = 0;
    previous_far_peak = 0.0f;
    hold_frames = 0;
    better_frames = 0;
    worse_frames = 0;
}

void __not_in_flash_func(aec_process)(const int16_t *far_end,
                                      const int16_t *near_end,
                                      int16_t *out, int n) {
    for (int base = 0; base < n; base += FRAME) {
        int count = n - base;
        if (count > FRAME) count = FRAME;

        float far_peak = 0.0f;
        float mic_peak = 0.0f;

        for (int i = 0; i < count; i++) {
            float f = magnitude((float)far_end[base + i]);
            float m = magnitude((float)near_end[base + i]);
            if (f > far_peak) far_peak = f;
            if (m > mic_peak) mic_peak = m;
        }

        float ref_peak = far_peak > previous_far_peak
                       ? far_peak : previous_far_peak;
        previous_far_peak = far_peak;

        // Initial double-talk heuristic. Speaker gain affects this ratio.
        if ((ref_peak > 64.0f && mic_peak > 2.0f * ref_peak + 256.0f) ||
            mic_peak >= 32000.0f) {
            hold_frames = 12;
        }

        int train = hold_frames == 0 && ref_peak > 64.0f;
        if (hold_frames) hold_frames--;

        // Recompute once per frame to bound floating-point drift.
        float power = 0.0f;
        for (int k = 0; k < TAPS; k++) {
            float v = history[head + k];
            power += v * v;
        }

        float active_energy = 0.0f;
        float candidate_energy = 0.0f;
        float mic_energy = 0.0f;

        for (int i = 0; i < count; i++) {
            float sample = (float)far_end[base + i];
            float mic = (float)near_end[base + i];

            head = (head - 1u) & (TAPS - 1u);
            float old = history[head];
            history[head] = sample;
            history[head + TAPS] = sample;

            power += sample * sample - old * old;
            if (power < 0.0f) power = 0.0f;

            const float *x = &history[head];
            float estimate = 0.0f;
            for (int k = 0; k < TAPS; k++) {
                estimate += active[k] * x[k];
            }

            float residual = mic - estimate;
            out[base + i] = pcm16(residual);
            mic_energy += mic * mic;
            active_energy += residual * residual;

            if (train) {
                float trial = 0.0f;
                for (int k = 0; k < TAPS; k++) {
                    trial += candidate[k] * x[k];
                }

                float err = mic - trial;
                candidate_energy += err * err;

                // Train on both even and odd samples to avoid a near-8 kHz artifact.
                float step = 0.10f * err / (power + 262144.0f);
                for (int k = 0; k < TAPS; k++) {
                    candidate[k] += step * x[k];
                }
            }
        }

        // An obsolete active filter can add energy after the speaker moves.
        // Bypass that frame and allow the candidate to learn the new path.
        float floor_energy = (float)count * 32.0f * 32.0f;
        if (active_energy > 2.0f * mic_energy + floor_energy) {
            memcpy(out + base, near_end + base, (size_t)count * sizeof(*out));
        }

        if (!train) {
            better_frames = 0;
            worse_frames = 0;
            continue;
        }

        if (candidate_energy + floor_energy < 0.90f * active_energy) {
            better_frames++;
        } else {
            better_frames = 0;
        }

        if (candidate_energy > 2.0f * active_energy + floor_energy) {
            worse_frames++;
        } else {
            worse_frames = 0;
        }

        if (better_frames >= 3) {
            memcpy(active, candidate, sizeof(active));
            better_frames = 0;
        } else if (worse_frames >= 3) {
            memcpy(candidate, active, sizeof(candidate));
            worse_frames = 0;
        }
    }
}