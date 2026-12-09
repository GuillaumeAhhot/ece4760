import wave, numpy as np

def load(p):
    with wave.open(p, "rb") as w:
        return np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float64)

far  = load("rec_232724_far.wav")
near = load("rec_232724_near_before_aec.wav")
out  = load("rec_232724_out_after_aec.wav")

lags = np.arange(-256, 513)
corr = [np.dot(far[:len(far)-max(0,l)] if l>=0 else far[-l:],
               near[l:] if l>=0 else near[:len(near)+l]) for l in lags]
best_lag = lags[int(np.argmax(np.abs(corr)))]
erle = 10 * np.log10((np.mean(near**2) + 1) / (np.mean(out**2) + 1))

print(f"Peak lag: {best_lag} samples ({best_lag/16.0:.2f} ms)")
print(f"RMS  -> far: {np.sqrt(np.mean(far**2)):.1f}, near: {np.sqrt(np.mean(near**2)):.1f}, out: {np.sqrt(np.mean(out**2)):.1f}")
print(f"Peak -> far: {np.max(np.abs(far)):.0f}, near: {np.max(np.abs(near)):.0f}, out: {np.max(np.abs(out)):.0f}")
print(f"ERLE: {erle:.1f} dB")