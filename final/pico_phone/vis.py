import sys
import time
import wave
import struct
import threading
from collections import deque

import serial
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

FS = 16000
FRAME = 128
MAGIC = b"\xAA\x55\xAA\x55"  # 0x55AA55AA little-endian
PKT_FMT = "<IHHHH384h"
PKT_SIZE = struct.calcsize(PKT_FMT)  # 780 bytes
WIN_SAMPLES = FS // 2  # 0.5 s scrolling waveform window


class AudioVisualizer(QtWidgets.QMainWindow):
    def __init__(self, port):
        super().__init__()
        self.port = port
        self.setWindowTitle(f"Pico WiFi Speakerphone | Live AEC Monitor ({port})")
        self.resize(1200, 820)
        self.setStyleSheet("background-color: #0e1117; color: #e6edf3;")

        # Shared ring buffers
        self.lock = threading.Lock()
        self.far_buf = np.zeros(WIN_SAMPLES, dtype=np.int16)
        self.near_buf = np.zeros(WIN_SAMPLES, dtype=np.int16)
        self.out_buf = np.zeros(WIN_SAMPLES, dtype=np.int16)
        self.erle_hist = deque([0.0] * 150, maxlen=150)  # ~12 s history
        self.erle_ema = 0.0
        self.stats = {"aec_us": 0, "lost": 0, "micmiss": 0, "ring": 0, "fps": 0}

        # Recording state
        self.recording = False
        self.rec_far, self.rec_near, self.rec_out = [], [], []

        self._build_ui()

        self.running = True
        self.thread = threading.Thread(target=self._serial_loop, daemon=True)
        self.thread.start()

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self._update_plots)
        self.timer.start(33)  # ~30 FPS UI refresh

    def _build_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(14, 12, 14, 12)
        layout.setSpacing(10)

        # Top telemetry bar
        bar = QtWidgets.QHBoxLayout()
        self.lbl_erle = self._metric_label("ERLE: 0.0 dB", "#3fb950")
        self.lbl_aec = self._metric_label("AEC: 0 / 8000 us", "#58a6ff")
        self.lbl_link = self._metric_label("Lost: 0 | MicMiss: 0 | Ring: 0", "#d29922")

        self.btn_rec = QtWidgets.QPushButton("Record WAV (R)")
        self.btn_rec.setFixedHeight(34)
        self.btn_rec.setStyleSheet(
            "QPushButton { background: #21262d; border: 1px solid #30363d; "
            "border-radius: 6px; padding: 0 14px; font-weight: bold; }"
            "QPushButton:hover { background: #30363d; }"
        )
        self.btn_rec.clicked.connect(self.toggle_record)

        for w in (self.lbl_erle, self.lbl_aec, self.lbl_link):
            bar.addWidget(w)
        bar.addStretch()
        bar.addWidget(self.btn_rec)
        layout.addLayout(bar)

        # Plot container
        pg.setConfigOptions(antialias=True)
        self.glw = pg.GraphicsLayoutWidget()
        self.glw.setBackground("#0e1117")
        layout.addWidget(self.glw)

        t_axis = np.linspace(-WIN_SAMPLES / FS, 0, WIN_SAMPLES)
        self.t_axis = t_axis

        self.p_far, self.c_far = self._add_wave_plot(
            0, "Far-End Reference (Speaker Output)", "#58a6ff"
        )
        self.p_near, self.c_near = self._add_wave_plot(
            1, "Near-End Mic (Before AEC)", "#f85149"
        )
        self.p_out, self.c_out = self._add_wave_plot(
            2, "Transmitted Audio (After AEC)", "#3fb950"
        )

        # Live ERLE plot
        self.p_erle = self.glw.addPlot(row=3, col=0, title="Echo Return Loss Enhancement (ERLE, dB)")
        self.p_erle.showGrid(x=True, y=True, alpha=0.2)
        self.p_erle.setYRange(-2, 30)
        self.p_erle.setLabel("left", "dB")
        self.p_erle.setLabel("bottom", "Recent Frames")
        self.c_erle = self.p_erle.plot(pen=pg.mkPen("#a371f7", width=2))

    def _metric_label(self, text, color):
        lbl = QtWidgets.QLabel(text)
        lbl.setStyleSheet(
            f"background: #161b22; border: 1px solid #30363d; border-radius: 6px; "
            f"padding: 6px 12px; font-family: Consolas; font-size: 13px; "
            f"font-weight: bold; color: {color};"
        )
        return lbl

    def _add_wave_plot(self, row, title, color):
        p = self.glw.addPlot(row=row, col=0, title=title)
        p.showGrid(x=True, y=True, alpha=0.2)
        p.setYRange(-6000, 6000)
        p.setLabel("left", "PCM")
        if row == 2:
            p.setLabel("bottom", "Time (s)")
        curve = p.plot(pen=pg.mkPen(color, width=1.4))
        return p, curve

    def keyPressEvent(self, event):
        if event.key() == QtCore.Qt.Key_R:
            self.toggle_record()

    def toggle_record(self):
        if not self.recording:
            self.rec_far.clear()
            self.rec_near.clear()
            self.rec_out.clear()
            self.recording = True
            self.btn_rec.setText("Stop & Save WAV (R)")
            self.btn_rec.setStyleSheet(
                "QPushButton { background: #da3633; color: white; border-radius: 6px; "
                "padding: 0 14px; font-weight: bold; }"
            )
        else:
            self.recording = False
            ts = time.strftime("%H%M%S")
            self._save_wav(f"rec_{ts}_far.wav", self.rec_far)
            self._save_wav(f"rec_{ts}_near_before_aec.wav", self.rec_near)
            self._save_wav(f"rec_{ts}_out_after_aec.wav", self.rec_out)
            self.btn_rec.setText(f"Saved rec_{ts}_*.wav (R)")
            self.btn_rec.setStyleSheet(
                "QPushButton { background: #21262d; border: 1px solid #30363d; "
                "border-radius: 6px; padding: 0 14px; font-weight: bold; }"
            )

    def _save_wav(self, fname, chunks):
        if not chunks:
            return
        data = np.concatenate(chunks).astype(np.int16)
        with wave.open(fname, "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(FS)
            wf.writeframes(data.tobytes())

    def _serial_loop(self):
        buf = bytearray()
        ser = serial.Serial(self.port, 115200, timeout=0.05)
        try:
            while self.running:
                chunk = ser.read(4096)
                if not chunk:
                    continue
                buf.extend(chunk)
                while len(buf) >= PKT_SIZE:
                    idx = buf.find(MAGIC)
                    if idx < 0:
                        del buf[:-3]
                        break
                    if idx > 0:
                        del buf[:idx]
                    if len(buf) < PKT_SIZE:
                        break

                    raw = bytes(buf[:PKT_SIZE])
                    del buf[:PKT_SIZE]
                    vals = struct.unpack(PKT_FMT, raw)
                    _, aec_us, lost, micmiss, ring = vals[:5]
                    pcm = np.array(vals[5:], dtype=np.int16)
                    far = pcm[0:FRAME]
                    near = pcm[FRAME : 2 * FRAME]
                    out = pcm[2 * FRAME : 3 * FRAME]

                    # Compute ERLE only when far-end speaker is active
                    far_pwr = float(np.mean(far.astype(np.float64) ** 2))
                    if far_pwr > 2500.0:
                        near_pwr = float(np.mean(near.astype(np.float64) ** 2)) + 1.0
                        out_pwr = float(np.mean(out.astype(np.float64) ** 2)) + 1.0
                        erle = 10.0 * np.log10(near_pwr / out_pwr)
                        self.erle_ema = 0.85 * self.erle_ema + 0.15 * erle

                    with self.lock:
                        self.far_buf = np.roll(self.far_buf, -FRAME)
                        self.far_buf[-FRAME:] = far
                        self.near_buf = np.roll(self.near_buf, -FRAME)
                        self.near_buf[-FRAME:] = near
                        self.out_buf = np.roll(self.out_buf, -FRAME)
                        self.out_buf[-FRAME:] = out
                        self.erle_hist.append(self.erle_ema)
                        self.stats.update(
                            aec_us=aec_us, lost=lost, micmiss=micmiss, ring=ring
                        )
                        if self.recording:
                            self.rec_far.append(far.copy())
                            self.rec_near.append(near.copy())
                            self.rec_out.append(out.copy())
        finally:
            ser.close()

    def _update_plots(self):
        with self.lock:
            far = self.far_buf.copy()
            near = self.near_buf.copy()
            out = self.out_buf.copy()
            erle_arr = np.array(self.erle_hist)
            st = dict(self.stats)
            erle_now = self.erle_ema

        self.c_far.setData(self.t_axis, far)
        self.c_near.setData(self.t_axis, near)
        self.c_out.setData(self.t_axis, out)
        self.c_erle.setData(erle_arr)

        self.lbl_erle.setText(f"ERLE: {erle_now:5.1f} dB")
        self.lbl_aec.setText(f"AEC: {st['aec_us']:4d} / 8000 us")
        self.lbl_link.setText(
            f"Lost: {st['lost']} | MicMiss: {st['micmiss']} | Ring: {st['ring']}"
        )

    def closeEvent(self, event):
        self.running = False
        event.accept()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python vis.py COM5")
        sys.exit(1)
    app = QtWidgets.QApplication(sys.argv)
    win = AudioVisualizer(sys.argv[1])
    win.show()
    sys.exit(app.exec_())