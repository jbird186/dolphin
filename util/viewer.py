"""ESP32 waveform / on-device FFT viewer. Run: python viewer.py"""
import math
import struct
import threading
import time
import zlib
import json
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

MAGIC = b'DFFT0001'
HEADER = struct.Struct('<IfIIII')
MAX_SAMPLES = 65536  # Transport safety limit, independent of firmware capture size.
MAX_PAYLOAD = HEADER.size + 4 * (MAX_SAMPLES + MAX_SAMPLES * 2 + 1) + 36
COLORS = ['#d85600', '#157db3', '#a13cb5', '#238343']
NAMES = ['A', 'B', 'B-A', 'B+A']


def decode(payload):
    seq, fs, n, bins, count, ok = HEADER.unpack_from(payload)
    if not (math.isfinite(fs) and fs > 0 and 4 <= n <= MAX_SAMPLES
            and n & (n - 1) == 0 and bins <= n * 2 + 1 and ok in (0, 1)):
        raise ValueError('Invalid metadata: fs=%r, samples=%d, bins=%d, signatures=%d, ok=%d' % (fs, n, bins, count, ok))
    if len(payload) != 24 + 4 * (n + bins) + (36 if count else 0):
        raise ValueError('Payload length %d; expected %d from metadata' % (len(payload), 24 + 4 * (n + bins) + (36 if count else 0)))
    values = struct.unpack_from('<%df' % (n + bins + (9 if count else 0)), payload, 24)
    for i, value in enumerate(values):
        if not math.isfinite(value):
            section, index = ('waveform', i) if i < n else (('FFT', i-n) if i < n+bins else ('signature', i-n-bins))
            raise ValueError('ESP32 sent %r in %s value %d (CRC passed)' % (value, section, index))
    return dict(seq=seq, fs=fs, volts=values[:n], spectrum=values[n:n+bins],
                signature=values[n+bins:], count=count, ok=ok, n=n)


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.errors = 0
        self.last_error = ''
        self.last_bad_frame = b''
        self.received_bytes = 0
        self.accepted_frames = 0
        self.recent_bytes = bytearray()

    def reject(self, reason, raw):
        self.errors += 1
        self.last_error = reason
        self.last_bad_frame = bytes(raw)

    def feed(self, data):
        self.received_bytes += len(data)
        self.recent_bytes.extend(data)
        del self.recent_bytes[:-65536]
        self.buffer.extend(data)
        frames = []
        while True:
            start = self.buffer.find(MAGIC)
            if start < 0:
                self.buffer[:] = self.buffer[-7:]
                break
            del self.buffer[:start]
            if len(self.buffer) < 16:
                break
            size, crc = struct.unpack_from('<II', self.buffer, 8)
            if not 40 <= size <= MAX_PAYLOAD:
                self.reject('Invalid packet length: %d bytes' % size, self.buffer[:16])
                del self.buffer[0]
                continue
            if len(self.buffer) < 16 + size:
                break
            payload = bytes(self.buffer[16:16+size])
            if zlib.crc32(payload) != crc:
                self.reject('CRC mismatch: expected %08x, received data gives %08x (length %d)' % (crc, zlib.crc32(payload), size), self.buffer[:16+size])
                del self.buffer[0]
                continue
            del self.buffer[:16+size]
            try:
                frames.append(decode(payload))
                self.accepted_frames += 1
            except (ValueError, struct.error) as exc:
                self.reject(str(exc), MAGIC + struct.pack('<II', size, crc) + payload)
        return frames


class Stream:
    """Read continuously; latch the first detection after arming, before UI refresh."""
    def __init__(self, port, baud):
        import serial
        self.serial = serial.Serial(port, baud, timeout=0.15)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.latest = None
        self.paused = False
        self.armed = False
        self.message = 'Waiting for ESP32 data...'
        self.last_received = time.monotonic()
        self.parser = Parser()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        try:
            while not self.stop.is_set():
                data = self.serial.read(min(max(self.serial.in_waiting, 1), 32768))
                with self.lock:
                    for frame in self.parser.feed(data):
                        self.last_received = time.monotonic()
                        if not self.paused:
                            self.latest = frame
                            if self.armed and frame['ok'] and frame['count']:
                                self.paused, self.armed = True, False
                        self.message = 'Connected'
        except Exception as exc:
            with self.lock:
                self.message = 'Serial error: ' + str(exc)

    def close(self):
        self.stop.set()
        self.thread.join(timeout=1)
        self.serial.close()


class Plot(tk.Canvas):
    def __init__(self, parent, title, xlabel, ylabel):
        super().__init__(parent, background='white', highlightthickness=0, height=245)
        self.title, self.xlabel, self.ylabel = title, xlabel, ylabel
        self.data = None
        self.bind('<Configure>', lambda event: self.redraw())

    def set_data(self, xs, ys, xmax, markers=(), fixed_y=None):
        self.data = xs, ys, xmax, markers, fixed_y
        self.redraw()

    def redraw(self):
        self.delete('all')
        w, h = max(300, self.winfo_width()), max(170, self.winfo_height())
        left, right, top, bottom = 72, w-25, 35, h-48
        self.create_text(left, 16, text=self.title, anchor='w', font=('Segoe UI', 11, 'bold'))
        self.create_text(8, top, text=self.ylabel, anchor='nw')
        self.create_text((left+right)/2, h-12, text=self.xlabel)
        if self.data is None:
            return
        xs, ys, xmax, markers, fixed_y = self.data
        ymin, ymax = fixed_y or ((min(ys), max(ys)) if ys else (-120, 0))
        if not fixed_y:
            pad = max((ymax-ymin)*0.1, 1)
            ymin, ymax = ymin-pad, ymax+pad
        def px(x): return left + x/xmax*(right-left)
        def py(y): return bottom - (y-ymin)/(ymax-ymin)*(bottom-top)
        for i in range(6):
            x, y = left+i*(right-left)/5, top+i*(bottom-top)/5
            self.create_line(x, top, x, bottom, fill='#e2e6eb')
            self.create_line(left, y, right, y, fill='#e2e6eb')
            self.create_text(x, bottom+15, text='%.2g' % (xmax*i/5))
            self.create_text(left-8, y, text='%.3g' % (ymax-(ymax-ymin)*i/5), anchor='e')
        points = []
        for x, y in zip(xs, ys):
            if 0 <= x <= xmax:
                points.extend((px(x), py(max(ymin, min(ymax, y)))))
        if len(points) >= 4:
            self.create_line(*points, fill='#245f9e', width=1)
        for i, (x, y) in enumerate(markers):
            if 0 <= x <= xmax:
                xx, yy = px(x), py(max(ymin, min(ymax, y)))
                self.create_line(xx, top, xx, bottom, fill=COLORS[i], dash=(3, 3))
                self.create_oval(xx-4, yy-4, xx+4, yy+4, fill=COLORS[i], outline='white')
                self.create_text(min(right-18, max(left+18, xx)), top+10+i*15,
                                 text=NAMES[i], fill=COLORS[i])


class App:
    def __init__(self, root):
        self.root, self.stream, self.shown = root, None, None
        root.title('ESP32 waveform and FFT — viewer v1.2')
        root.geometry('1100x780')
        root.minsize(850, 650)
        bar = ttk.Frame(root, padding=10)
        bar.pack(fill='x')
        ttk.Label(bar, text='Serial port').pack(side='left')
        self.port = ttk.Combobox(bar, width=12)
        self.port.pack(side='left', padx=6)
        ttk.Button(bar, text='Refresh', command=self.refresh).pack(side='left')
        ttk.Label(bar, text='Baud').pack(side='left', padx=(15, 4))
        self.baud = ttk.Combobox(bar, values=['921600', '460800', '230400', '115200'], width=9)
        self.baud.set('921600')
        self.baud.pack(side='left')
        self.connection = ttk.Button(bar, text='Connect', command=self.connect)
        self.connection.pack(side='left', padx=10)
        controls = ttk.Frame(root, padding=(10, 0, 10, 8))
        controls.pack(fill='x')
        ttk.Button(controls, text='Pause now', command=lambda: self.mode('pause')).pack(side='left')
        ttk.Button(controls, text='Pause on next detection', command=lambda: self.mode('arm')).pack(side='left', padx=8)
        ttk.Button(controls, text='Resume live / cancel arm', command=lambda: self.mode('live')).pack(side='left')
        ttk.Button(controls, text='Save diagnostics', command=self.save_diagnostics).pack(side='left', padx=8)
        self.status = tk.StringVar(value='Disconnected')
        ttk.Label(root, textvariable=self.status, padding=(10, 5)).pack(fill='x')
        self.diagnostic = tk.StringVar(value='')
        ttk.Label(root, textvariable=self.diagnostic, foreground='#a32920', wraplength=1000, padding=(10, 0)).pack(fill='x')
        self.wave = Plot(root, 'Captured waveform', 'Time (ms)', 'V')
        self.wave.pack(fill='both', expand=True, padx=10, pady=4)
        self.fft = Plot(root, 'ESP32 FFT · 0–100 kHz', 'Frequency (kHz)', 'dBV')
        self.fft.pack(fill='both', expand=True, padx=10, pady=4)
        self.details = tk.StringVar(value='No capture received. Detection refers to the sketch’s signature match.')
        ttk.Label(root, textvariable=self.details, padding=10, wraplength=1000).pack(fill='x')
        self.refresh()
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(50, self.tick)

    def refresh(self):
        try:
            from serial.tools import list_ports
            ports = [p.device for p in list_ports.comports()]
            self.port['values'] = ports
            if ports and not self.port.get(): self.port.set(ports[0])
        except ImportError:
            self.status.set('Install the serial dependency: python -m pip install -r requirements.txt')

    def connect(self):
        if self.stream:
            self.stream.close()
            self.stream = None
            self.connection.config(text='Connect')
            self.status.set('Disconnected — last displayed capture retained')
            return
        try:
            self.stream = Stream(self.port.get(), int(self.baud.get()))
            self.shown = None
            self.connection.config(text='Disconnect')
        except Exception as exc:
            messagebox.showerror('Cannot connect', str(exc))

    def mode(self, mode):
        if self.stream:
            with self.stream.lock:
                self.stream.paused = mode == 'pause'
                self.stream.armed = mode == 'arm'

    def save_diagnostics(self):
        if not self.stream:
            messagebox.showinfo('Diagnostics', 'Connect first to capture serial diagnostics.')
            return
        with self.stream.lock:
            p = self.stream.parser
            report = dict(viewer_version='1.2', port=self.port.get(), baud=self.baud.get(),
                          received_bytes=p.received_bytes, accepted_frames=p.accepted_frames,
                          rejected_frames=p.errors, last_error=p.last_error,
                          serial_status=self.stream.message,
                          last_bad_frame_hex=p.last_bad_frame.hex(),
                          recent_serial_bytes_hex=bytes(p.recent_bytes).hex())
        path = filedialog.asksaveasfilename(title='Save ESP32 diagnostics',
                                           initialfile='esp32_diagnostics.json',
                                           defaultextension='.json', filetypes=[('JSON', '*.json')])
        if path:
            try:
                with open(path, 'w', encoding='utf-8') as output:
                    json.dump(report, output, indent=2)
            except OSError as exc:
                messagebox.showerror('Cannot save diagnostics', str(exc))

    def tick(self):
        if self.stream:
            with self.stream.lock:
                f = self.stream.latest
                state = 'PAUSED' if self.stream.paused else ('LIVE — waiting for next detection' if self.stream.armed else 'LIVE')
                age = time.monotonic() - self.stream.last_received
                status = self.stream.message
                errors = self.stream.parser.errors
                received = self.stream.parser.received_bytes
                accepted = self.stream.parser.accepted_frames
                reason = self.stream.parser.last_error
            self.status.set('%s | %s%s | bytes: %d | accepted: %d | rejected: %d' %
                            (state, status, ' — no valid frame for %.1f s' % age if age > 3 else '', received, accepted, errors))
            self.diagnostic.set('Last rejected frame: ' + reason if reason else '')
            if f is not None and f is not self.shown:
                self.shown = f
                self.draw(f)
        self.root.after(50, self.tick)

    def draw(self, f):
        fs, n = f['fs'], f['n']
        self.wave.set_data([i*1000/fs for i in range(n)], f['volts'], n*1000/fs, fixed_y=(0, 3.3))
        sig = f['signature']
        markers = [(sig[i*2]/1000, sig[i*2+1]) for i in range(4)] if sig else []
        self.fft.set_data([i*fs/(n*4)/1000 for i in range(len(f['spectrum']))], f['spectrum'], 100, markers)
        text = 'Capture %d | %.3f ms | %.0f samples/s | ' % (f['seq'], n*1000/fs, fs)
        if not f['ok']:
            text += 'ESP32 analysis failed; no FFT available.'
        elif not sig:
            text += 'No signature found.'
        else:
            text += '%d signature(s); strongest: ' % f['count']
            text += ' · '.join('%s %.3f kHz / %.1f dBV%s' % (NAMES[i], sig[2*i]/1000, sig[2*i+1],
                                 ' (outside view)' if sig[2*i] > 100000 else '') for i in range(4))
            text += ' | mean %.1f dBV' % sig[8]
        self.details.set(text)

    def close(self):
        if self.stream: self.stream.close()
        self.root.destroy()


if __name__ == '__main__':
    App(tk.Tk()).root.mainloop()
