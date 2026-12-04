/*
 * aec.c - Acoustic Echo Cancellation (DSP Module)
 *
 * WHAT YOU NEED TO IMPLEMENT
 *   Keep the two function signatures in aec.h unchanged:
 *     1. void aec_init(void)
 *        Called once at boot before audio starts. Reset your filter state here.
 *     2. void aec_process(const int16_t *far_end, const int16_t *near_end,
 *                         int16_t *out, int n)
 *        Called once per audio frame (every 8 ms).
 *          - far_end:  128 samples of remote audio just sent to the local DAC/speaker
 *          - near_end: 128 samples captured from the local INMP441 mic (speech + echo)
 *          - out:      128 samples of echo-cancelled audio to transmit over WiFi
 *          - n:        always 128 (FRAME_SAMPLES)
 *
 * AUDIO FORMAT
 *   - 16 kHz sample rate, mono, 16-bit signed PCM (int16_t, range -32768 to 32767)
 *   - 128 samples/frame = 8.0 ms per frame (125 frames/sec)
 *   - far_end is already time-aligned to the DAC output (captured when popped from
 *     the jitter buffer, not when received over WiFi).
 *
 * HARD CONSTRAINTS (DO NOT BREAK THESE)
 *   1. CPU budget: 8,000 us hard deadline per frame. Aim for < 4,000 us on Core 0
 *      so WiFi does not starve. Watch "aec=" (us) and "micmiss=" in the serial log.
 *      If micmiss > 0, aec_process() is too slow.
 *   2. Math: Currently running on RP2040 (Cortex-M0+, NO hardware FPU). Float math
 *      is emulated in software and will be slow, so use fixed-point / integer math
 *      for now. (We are moving to Pico 2 W later, which has a hardware FPU.)
 *   3. Memory: Core 0 stack is only 2 KB. Put all filter weights, delay lines, and
 *      FFT buffers in "static" globals in this file. Never use large local arrays
 *      and never call malloc/free inside aec_process().
 *   4. No blocking: No printf(), sleep_ms(), or busy-waits inside aec_process().
 *
 * HOW TO TEST WITHOUT SPEAKERS
 *   - Set #define SIM_ECHO 1 in pico_phone.c (default). This injects a 50% copy of
 *     far_end (delayed by 16 samples / 1 ms) into near_end before aec_process().
 *   - Flash both boards and watch the 1 Hz serial line:
 *       S ... micmiss=0 in=1200 out=180 aec=2100
 *       - in:  peak amplitude going into AEC
 *       - out: peak amplitude coming out of AEC (should drop well below "in" when
 *              the remote side is talking and the local mic is quiet)
 *       - aec: worst-case execution time of aec_process() in microseconds
 *   - Set SIM_ECHO 0 once real speakers are wired up.
 *
 * CURRENT PLACEHOLDER
 *   The code below is a basic 128-tap (8 ms) fixed-point NLMS stub just to verify
 *   the pipeline and timing. Feel free to replace everything inside this file
 *   (longer tail, double-talk detector, frequency-domain AEC, residual suppressor,
 *   etc.) as long as it fits the CPU and memory limits above.
 */
#include "aec.h"
#include "pico.h"
#include <string.h>

#define AEC_TAPS 128        // 8 ms tail at 16 kHz

static int16_t x_buf[AEC_TAPS];   // circular far-end delay line
static int16_t w[AEC_TAPS];       // Q15 filter weights
static int x_idx = 0;
static uint32_t x_power = 0;      // sum(x^2) >> 10

void aec_init(void) {
    memset(x_buf, 0, sizeof(x_buf));
    memset(w, 0, sizeof(w));
    x_idx = 0;
    x_power = 0;
}

void __not_in_flash_func(aec_process)(const int16_t *far_end, const int16_t *near_end, int16_t *out, int n) {    for (int i = 0; i < n; i++) {
        // update circular buffer and running power
        int32_t old_x = x_buf[x_idx];
        int32_t new_x = far_end[i];
        x_power -= (uint32_t)(old_x * old_x) >> 10;
        x_buf[x_idx] = (int16_t)new_x;
        x_power += (uint32_t)(new_x * new_x) >> 10;

        // FIR prediction: y = sum(w[k] * x[n - k])
        int32_t acc = 0;
        int idx = x_idx;
        for (int k = 0; k < AEC_TAPS; k++) {
            acc += ((int32_t)w[k] * (int32_t)x_buf[idx]) >> 8;
            if (--idx < 0) idx = AEC_TAPS - 1;
        }
        int32_t y = acc >> 7;

        // error signal = near_end - echo_estimate
        int32_t e = (int32_t)near_end[i] - y;
        if (e > 32767) e = 32767;
        if (e < -32768) e = -32768;
        out[i] = (int16_t)e;

        // NLMS weight update (skip when far-end is quiet)
        if (x_power > 1024u) {
            int32_t denom = (int32_t)(x_power + 4096u);
            int32_t grad = (e << 10) / denom;   // mu = 0.25 after >> 7 below
            idx = x_idx;
            for (int k = 0; k < AEC_TAPS; k++) {
                int32_t wk = (int32_t)w[k] + ((grad * (int32_t)x_buf[idx]) >> 7);
                if (wk > 32767) wk = 32767;
                if (wk < -32768) wk = -32768;
                w[k] = (int16_t)wk;
                if (--idx < 0) idx = AEC_TAPS - 1;
            }
        }

        if (++x_idx >= AEC_TAPS) x_idx = 0;
    }
}