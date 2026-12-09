import wave, numpy as np

def load(p):
    with wave.open(p, "rb") as w:
        x = np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float64)
        return x - np.mean(x)

far  = load("rec_233606_far.wav")
near = load("rec_233606_near_before_aec.wav")

lags = np.arange(-512, 1025)
ncorr = []
for l in lags:
    a = far[:len(far)-l] if l >= 0 else far[-l:]
    b = near[l:]         if l >= 0 else near[:len(near)+l]
    denom = np.linalg.norm(a) * np.linalg.norm(b) + 1e-12
    ncorr.append(np.dot(a, b) / denom)

ncorr = np.array(ncorr)
best_i = int(np.argmax(np.abs(ncorr)))
median_floor = np.median(np.abs(ncorr))

print(f"Best lag: {lags[best_i]} samples ({lags[best_i]/16.0:.2f} ms)")
print(f"Normalized peak: {abs(ncorr[best_i]):.3f} (noise floor: {median_floor:.3f}, ratio: {abs(ncorr[best_i])/median_floor:.1f}x)")