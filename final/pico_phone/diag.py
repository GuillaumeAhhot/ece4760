import wave
import numpy as np

FAR_WAV  = "rec_233606_far.wav"
NEAR_WAV = "rec_233606_near_before_aec.wav"
OUT_WAV  = "rec_233606_out_after_aec.wav"

FS = 16000
FRAME = 128
TAPS = 256

def load(path):
    with wave.open(path, "rb") as w:
        return np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float64)

far, near, out = load(FAR_WAV), load(NEAR_WAV), load(OUT_WAV)
n = min(len(far), len(near), len(out))
far, near, out = far[:n], near[:n], out[:n]

print(f"Samples: {n} ({n/FS:.2f} s)")
for name, x in [("far ", far), ("near", near), ("out ", out)]:
    dc = np.mean(x)
    rms = np.sqrt(np.mean((x - dc) ** 2))
    pk = np.max(np.abs(x))
    clip = 100.0 * np.mean(np.abs(x) >= 32700)
    print(f"{name}: dc={dc:7.1f}  ac_rms={rms:7.1f}  peak={pk:6.0f}  clip={clip:.2f}%")

# 1. Check lag stability in 0.5 s slices (catches slips / refresyncs)
print("\nLag stability (0.5 s slices):")
lags = np.arange(-32, 129)
step = FS // 2
for s in range(0, n - step + 1, step):
    a = far[s:s+step] - np.mean(far[s:s+step])
    b = near[s:s+step] - np.mean(near[s:s+step])
    best_l, best_c = 0, 0.0
    for l in lags:
        x = a[:len(a)-l] if l >= 0 else a[-l:]
        y = b[l:]        if l >= 0 else b[:len(b)+l]
        c = abs(np.dot(x, y)) / (np.linalg.norm(x) * np.linalg.norm(y) + 1e-12)
        if c > best_c:
            best_c, best_l = c, l
    print(f"  {s/FS:4.1f}-{(s+step)/FS:4.1f}s: lag={best_l:3d}  ncorr={best_c:.3f}")

# 2. Offline 256-tap linear FIR upper bound (what a perfect linear AEC could achieve)
def offline_erle(f_sig, n_sig):
    m = len(f_sig) - TAPS
    # Toeplitz / normal equations via autocorrelation
    r = np.correlate(f_sig, f_sig, mode="full")[len(f_sig)-1 : len(f_sig)-1+TAPS]
    p = np.array([np.dot(f_sig[TAPS-k : TAPS-k+m], n_sig[TAPS : TAPS+m]) for k in range(TAPS)])
    R = np.empty((TAPS, TAPS))
    for i in range(TAPS):
        R[i, :] = r[np.abs(np.arange(TAPS) - i)]
    R += np.eye(TAPS) * 1e-3 * r[0]
    w = np.linalg.solve(R, p)
    est = np.convolve(f_sig, w)[:len(n_sig)]
    res = n_sig[TAPS:] - est[TAPS:]
    return 10.0 * np.log10((np.mean(n_sig[TAPS:]**2) + 1.0) / (np.mean(res**2) + 1.0)), w

erle_raw, w_raw = offline_erle(far, near)
erle_ac,  w_ac  = offline_erle(far - np.mean(far), near - np.mean(near))
top_tap = int(np.argmax(np.abs(w_ac)))
print(f"\nOffline 256-tap FIR ceiling: raw={erle_raw:.1f} dB  (DC-removed={erle_ac:.1f} dB)")
print(f"Strongest impulse tap: {top_tap} (weight={w_ac[top_tap]:.3f}), L2 norm={np.linalg.norm(w_ac):.3f}")

# 3. Check how often aec.c's current train / double-talk gates allow training
n_frames = n // FRAME
prev_fp = 0.0
hold = 0
train_cnt = 0
dtd_cnt = 0
low_ref_cnt = 0
for fi in range(n_frames):
    fp = np.max(np.abs(far[fi*FRAME:(fi+1)*FRAME]))
    mp = np.max(np.abs(near[fi*FRAME:(fi+1)*FRAME]))
    rp = max(fp, prev_fp)
    prev_fp = fp
    if (rp > 250.0 and mp > 1.5 * rp + 256.0) or mp >= 32000.0:
        hold = 15
        dtd_cnt += 1
    if rp <= 250.0:
        low_ref_cnt += 1
    if hold == 0 and rp > 250.0:
        train_cnt += 1
    if hold > 0:
        hold -= 1

print(f"\naec.c gates ({n_frames} frames): train={100*train_cnt/n_frames:.1f}%  dtd_trips={dtd_cnt}  low_ref={100*low_ref_cnt/n_frames:.1f}%")