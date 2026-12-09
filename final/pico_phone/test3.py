import wave, numpy as np

def load(p):
    with wave.open(p, "rb") as w:
        return np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float64)

near = load("rec_233606_near_before_aec.wav")
out  = load("rec_233606_out_after_aec.wav")

def erle_db(a, b):
    return 10.0 * np.log10((np.mean(a**2) + 1.0) / (np.mean(b**2) + 1.0))

print(f"Overall ERLE:   {erle_db(near, out):.1f} dB")
print(f"First 1s ERLE:  {erle_db(near[:16000], out[:16000]):.1f} dB")
print(f"Last 1s ERLE:   {erle_db(near[-16000:], out[-16000:]):.1f} dB")