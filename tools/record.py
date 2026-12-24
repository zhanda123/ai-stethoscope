"""Приём звука от прошивки mic_test: живой график и запись в WAV.

    python record.py COM5            # график; закройте окно, чтобы сохранить
    python record.py COM5 -o me.wav  # своё имя файла

Канал 1 (левый) - микрофон сердца, канал 2 (правый) - внешний шум.
В WAV пишется сигнал без фильтрации, чтобы потом обрабатывать как угодно.
"""
import argparse
import sys
import threading
import time
import wave

RATE = 4000
BAUD = 921600
WINDOW_S = 6


class Parser:
    """Собирает пакеты A5 5A из потока байт и отбрасывает повреждённые."""

    def __init__(self):
        self.buf = bytearray()
        self.seq = None
        self.lost = 0

    def feed(self, data):
        """Возвращает байты PCM (L,R int16 LE) из всех целых пакетов."""
        self.buf += data
        pcm = bytearray()
        while True:
            start = self.buf.find(b"\xa5\x5a")
            if start < 0:
                del self.buf[:-1]  # последний байт может быть началом пакета
                break
            del self.buf[:start]
            if len(self.buf) < 4:
                break
            count = self.buf[3]
            if not 1 <= count <= 64:
                del self.buf[:2]
                continue
            size = 4 + count * 4 + 1
            if len(self.buf) < size:
                break
            if sum(self.buf[2:size - 1]) & 0xFF != self.buf[size - 1]:
                del self.buf[:2]
                continue
            seq = self.buf[2]
            if self.seq is not None:
                self.lost += (seq - self.seq - 1) & 0xFF
            self.seq = seq
            pcm += self.buf[4:size - 1]
            del self.buf[:size]
        return bytes(pcm)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("port", help="порт платы, например COM5")
    ap.add_argument("-o", "--out", default=time.strftime("heart_%Y%m%d_%H%M%S.wav"))
    args = ap.parse_args()

    try:
        import matplotlib.pyplot as plt
        import numpy as np
        import serial
        from matplotlib.animation import FuncAnimation
        from scipy.signal import butter, sosfiltfilt
    except ImportError as e:
        sys.exit(f"Не хватает библиотеки {e.name}. Установите: pip install -r requirements.txt")

    link = serial.Serial(args.port, BAUD, timeout=0.1)
    parser = Parser()
    recorded = bytearray()
    lock = threading.Lock()
    stop = threading.Event()

    def reader():
        while not stop.is_set():
            pcm = parser.feed(link.read(1024))
            with lock:
                recorded.extend(pcm)

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    band = butter(4, [20, 200], btype="bandpass", fs=RATE, output="sos")
    size = RATE * WINDOW_S
    t = np.arange(size) / RATE - WINDOW_S
    freq = np.fft.rfftfreq(size, 1 / RATE)

    fig, (ax_h, ax_r, ax_f) = plt.subplots(3, 1, figsize=(11, 8))
    line_h, = ax_h.plot(t, np.zeros(size), lw=0.7)
    line_r, = ax_r.plot(t, np.zeros(size), lw=0.7, color="gray")
    line_f, = ax_f.plot(freq, np.zeros(len(freq)), lw=0.7)
    ax_h.set_title("Сердце, 20-200 Гц")
    ax_r.set_title("Внешний микрофон, 20-200 Гц")
    ax_f.set_title("Спектр микрофона сердца")
    ax_f.set_xlim(0, 500)
    fig.tight_layout()

    def update(_):
        with lock:
            tail = bytes(recorded[-size * 4:])
        if len(tail) < size * 4:
            fig.suptitle(f"Жду данные: {len(tail) // 4 / RATE:.1f} из {WINDOW_S} с")
            return
        x = np.frombuffer(tail, dtype="<i2").reshape(-1, 2).astype(float)
        clipped = np.mean(np.abs(x[:, 0]) >= 32700) * 100
        y = sosfiltfilt(band, x - x.mean(axis=0), axis=0)
        line_h.set_ydata(y[:, 0])
        line_r.set_ydata(y[:, 1])
        spec = np.abs(np.fft.rfft(y[:, 0] * np.hanning(size)))
        line_f.set_ydata(spec)
        # общий масштаб, чтобы сравнивать громкость двух микрофонов
        lim = max(np.abs(y).max() * 1.1, 100)
        ax_h.set_ylim(-lim, lim)
        ax_r.set_ylim(-lim, lim)
        ax_f.set_ylim(0, spec.max() * 1.1 + 1)
        warn = f" | ПЕРЕГРУЗКА {clipped:.1f}%" if clipped > 0.1 else ""
        fig.suptitle(f"Потеряно пакетов: {parser.lost}{warn}")

    anim = FuncAnimation(fig, update, interval=200, cache_frame_data=False)
    try:
        plt.show()
    finally:
        stop.set()
        thread.join()
        link.close()
        if recorded:
            with wave.open(args.out, "wb") as w:
                w.setnchannels(2)
                w.setsampwidth(2)
                w.setframerate(RATE)
                w.writeframes(bytes(recorded))
            print(f"Сохранено {len(recorded) / 4 / RATE:.1f} с в {args.out}")
        else:
            print("Данных нет: проверьте порт, кабель (разъём UART) и прошивку.")


if __name__ == "__main__":
    main()
