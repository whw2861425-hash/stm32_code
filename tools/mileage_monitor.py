"""Windows mileage dashboard for debug USART2, PD5 TX / PD6 RX, 115200/8N1."""

import argparse
from collections import deque
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import math
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from motion_command import frame
from record_mileage import FIELDS, decode_record
from serial_control import choose_port


@dataclass(frozen=True)
class MileageSample:
    values: tuple

    @property
    def tick(self):
        return int(float(self.values[0]))

    @property
    def forward(self):
        return float(self.values[2])

    @property
    def left(self):
        return -float(self.values[1])

    @property
    def yaw(self):
        return float(self.values[3])

    @property
    def flags(self):
        return int(float(self.values[7]))

    @property
    def valid(self):
        return float(self.values[8]) == 1


class MileageStream:
    """Recover CRC-protected lines from partial reads and binary VOFA traffic."""

    def __init__(self):
        self.buffer = bytearray()
        self.errors = 0

    def feed(self, data):
        self.buffer.extend(data)
        records = []
        while b'\n' in self.buffer:
            end = self.buffer.index(b'\n') + 1
            line = bytes(self.buffer[:end])
            del self.buffer[:end]
            start = line.rfind(b'ODOM,')
            if start < 0 or (start > 0 and line[start - 1:start] == b'#'):
                continue
            values = decode_record(line[start:])
            if values is None:
                self.errors += 1
            else:
                records.append(MileageSample(tuple(values)))
        if len(self.buffer) > 4096:
            del self.buffer[:-256]
        return records


class MileageReader(threading.Thread):
    def __init__(self, device, events, samples, replay=None):
        super().__init__(daemon=True)
        self.device = device
        self.events = events
        self.samples = samples
        self.replay = replay
        self.stop_requested = threading.Event()
        self.stream = MileageStream()
        self.display_dropped = 0

    def publish(self, record):
        try:
            self.samples.put_nowait((time.monotonic(), record, self.stream.errors))
        except queue.Full:
            self.display_dropped += 1

    def run(self):
        try:
            if self.replay:
                self.events.put(('connected', '回放文件 · ' + self.replay.name))
                with self.replay.open('rb') as source:
                    for chunk in iter(lambda: source.read(4096), b''):
                        for record in self.stream.feed(chunk):
                            if self.stop_requested.is_set():
                                return
                            self.publish(record)
                            self.stop_requested.wait(.05)
            else:
                self.read_serial()
        except Exception as error:
            self.events.put(('error', str(error)))
        finally:
            self.events.put(('done', '回放结束' if self.replay else '串口已断开'))

    def read_serial(self):
        import serial
        # Deassert DTR/RTS before opening to avoid an accidental board reset.
        port = serial.Serial(baudrate=115200, timeout=.05, write_timeout=.3)
        port.dtr = port.rts = False
        port.port = self.device
        try:
            port.open()
            self.events.put(('connected', self.device + ' · 115200 / 8N1'))
            last_record = 0.0
            last_enable = 0.0
            while not self.stop_requested.is_set():
                now = time.monotonic()
                if now - last_record > .5 and now - last_enable >= .5:
                    wire = frame('LOG,1')
                    if port.write(wire) != len(wire):
                        raise OSError('启用里程输出时发生短写')
                    last_enable = now
                data = port.read(min(max(port.in_waiting, 1), 4096))
                for record in self.stream.feed(data):
                    last_record = time.monotonic()
                    self.publish(record)
        finally:
            if port.is_open:
                try:
                    port.write(frame('LOG,0'))
                except OSError:
                    pass
                port.close()


class MileageMonitor:
    BG = '#0c1424'
    PANEL = '#152238'
    TEXT = '#e5edf8'
    MUTED = '#91a3be'
    ACCENT = '#43d9c7'

    def __init__(self, root, args):
        self.root = root
        self.args = args
        self.events = queue.Queue()
        self.samples = queue.Queue(maxsize=2000)
        self.reader = None
        self.track = deque(maxlen=12000)
        self.arrivals = deque(maxlen=200)
        self.last_sample = None
        self.last_rx = None
        self.total = 0
        self.bad = 0
        self.csv_file = None
        self.csv_writer = None
        self.recorded = 0
        self.record_error = None
        self.closing = False
        self.connected = False
        self.dirty_plot = True
        root.title('底盘里程上位机 · USART2')
        root.geometry('1160x780')
        root.minsize(960, 680)
        root.configure(bg=self.BG)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.setup_style()
        self.build_ui()
        self.refresh_ports()
        root.after(50, self.poll)
        if args.replay:
            root.after(150, self.connect)
        elif args.connect:
            root.after(150, self.connect)

    def setup_style(self):
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('TButton', font=('Microsoft YaHei UI', 10), padding=(12, 7),
                        background='#243851', foreground=self.TEXT, borderwidth=0)
        style.map('TButton', background=[('active', '#365675')])
        style.configure('Accent.TButton', background='#167c79', foreground='white')
        style.configure('TCombobox', fieldbackground=self.PANEL, background='#243851',
                        foreground=self.TEXT, arrowcolor=self.TEXT, padding=6)
        style.map('TCombobox', fieldbackground=[('readonly', self.PANEL)],
                  foreground=[('readonly', self.TEXT)])

    def label(self, parent, text, size=10, color=None, bg=None, **options):
        return tk.Label(parent, text=text, fg=color or self.TEXT, bg=bg or self.BG,
                        font=('Microsoft YaHei UI', size), **options)

    def build_ui(self):
        header = tk.Frame(self.root, bg=self.BG)
        header.pack(fill='x', padx=24, pady=(20, 12))
        self.label(header, '底盘里程', 24).pack(side='left')
        self.label(header, '  ODOMETRY / USART2', 10, self.MUTED).pack(side='left', pady=(10, 0))
        self.status = self.label(header, '● 未连接', 11, self.MUTED)
        self.status.pack(side='right')
        toolbar = tk.Frame(self.root, bg=self.PANEL, padx=12, pady=10)
        toolbar.pack(fill='x', padx=24)
        self.port_name = tk.StringVar()
        self.port_box = ttk.Combobox(toolbar, textvariable=self.port_name,
                                    state='readonly', width=36)
        self.port_box.pack(side='left')
        ttk.Button(toolbar, text='刷新', command=self.refresh_ports).pack(side='left', padx=6)
        self.connect_button = ttk.Button(toolbar, text='连接', style='Accent.TButton',
                                        command=self.toggle_connection)
        self.connect_button.pack(side='left', padx=2)
        self.allow_vcp = tk.BooleanVar(value=self.args.allow_vcp)
        tk.Checkbutton(toolbar, text='VCP 已接 PD5/PD6', variable=self.allow_vcp,
                       bg=self.PANEL, fg=self.MUTED, selectcolor=self.BG,
                       activebackground=self.PANEL, activeforeground=self.TEXT,
                       font=('Microsoft YaHei UI', 9)).pack(side='right')
        self.label(self.root, 'PD5 → VCP RX    PD6 ← VCP TX    GND 共地'
                   '      ·      115200 / 8N1    ·    20 Hz / CRC 校验',
                   10, self.MUTED).pack(anchor='w', padx=26, pady=(8, 14))
        cards = tk.Frame(self.root, bg=self.BG)
        cards.pack(fill='x', padx=24)
        self.metrics = {}
        for column, (key, title, unit) in enumerate((
            ('forward', '前向位置 X', 'm'), ('left', '左向位置 Y', 'm'),
            ('yaw', '融合航向', '°'), ('distance', '累计行程', 'm'),
        )):
            panel = tk.Frame(cards, bg=self.PANEL, padx=16, pady=12)
            panel.grid(row=0, column=column, sticky='nsew', padx=(0, 10 if column < 3 else 0))
            cards.columnconfigure(column, weight=1)
            self.label(panel, title, 10, self.MUTED, self.PANEL).pack(anchor='w')
            value = self.label(panel, '—', 27, self.ACCENT, self.PANEL)
            value.pack(anchor='w')
            self.label(panel, unit, 9, self.MUTED, self.PANEL).pack(anchor='e')
            self.metrics[key] = value
        middle = tk.Frame(self.root, bg=self.BG)
        middle.pack(fill='both', expand=True, padx=24, pady=14)
        plot_panel = tk.Frame(middle, bg=self.PANEL)
        plot_panel.pack(side='left', fill='both', expand=True)
        self.label(plot_panel, '全局轨迹    X 前向 / Y 左向', 11,
                   self.TEXT, self.PANEL).pack(anchor='w', padx=16, pady=(12, 2))
        self.canvas = tk.Canvas(plot_panel, bg=self.PANEL, highlightthickness=0)
        self.canvas.pack(fill='both', expand=True, padx=8, pady=8)
        self.canvas.bind('<Configure>', lambda event: self.mark_plot())
        side = tk.Frame(middle, bg=self.PANEL, width=245, padx=16, pady=12)
        side.pack(side='right', fill='y', padx=(12, 0))
        side.pack_propagate(False)
        self.label(side, '数据与质量', 12, bg=self.PANEL).pack(anchor='w', pady=(0, 12))
        self.details = {}
        for key, title in (('clock', '板端时间'), ('wheel', '轮式航向'),
                           ('imu', 'IMU 状态'), ('age', 'IMU 样本龄'),
                           ('valid', '位姿有效性'), ('rate', '接收速率'),
                           ('frames', '有效记录'), ('errors', 'CRC / 格式异常')):
            row = tk.Frame(side, bg=self.PANEL)
            row.pack(fill='x', pady=(0, 12))
            self.label(row, title, 9, self.MUTED, self.PANEL).pack(side='left')
            value = self.label(row, '—', 10, bg=self.PANEL, wraplength=125, justify='right')
            value.pack(side='right')
            self.details[key] = value
        footer = tk.Frame(self.root, bg=self.BG)
        footer.pack(fill='x', padx=24, pady=(0, 8))
        self.record_button = ttk.Button(footer, text='开始记录 CSV', command=self.toggle_record)
        self.record_button.pack(side='left')
        ttk.Button(footer, text='清空显示轨迹', command=self.clear_track).pack(side='left', padx=8)
        self.record_status = self.label(footer, '未记录', 10, self.MUTED)
        self.record_status.pack(side='left')
        self.note = self.label(self.root, '等待连接。轨迹为里程计估计，IMU 数据仅参与位姿估计。',
                               9, self.MUTED, anchor='w')
        self.note.pack(fill='x', padx=26, pady=(0, 14))

    def refresh_ports(self):
        try:
            from serial.tools.list_ports import comports
            ports = list(comports())
        except ImportError:
            self.note.configure(text='缺少 pyserial。请使用项目启动器或安装 pyserial。')
            return
        self.port_choices = {f'{p.device}  ·  {p.description}': p.device for p in ports}
        self.port_box['values'] = list(self.port_choices)
        if self.port_name.get() not in self.port_choices:
            try:
                preferred = choose_port(ports, self.args.port, allow_vcp=True)
                self.port_name.set(next(k for k, v in self.port_choices.items() if v == preferred))
            except (ValueError, StopIteration):
                self.port_name.set('')

    def toggle_connection(self):
        if self.reader and self.reader.is_alive():
            self.reader.stop_requested.set()
            self.connect_button.configure(text='断开中…', state='disabled')
        else:
            self.connect()

    def connect(self):
        if self.reader and self.reader.is_alive():
            return
        try:
            device = None
            if not self.args.replay:
                from serial.tools.list_ports import comports
                requested = self.port_choices.get(self.port_name.get())
                if not requested:
                    raise ValueError('请选择已连接 USART2 的串口。')
                device = choose_port(comports(), requested, self.allow_vcp.get())
        except (ValueError, ImportError) as error:
            messagebox.showerror('连接失败', str(error), parent=self.root)
            return
        self.clear_track()
        self.last_sample = self.last_rx = None
        self.arrivals.clear()
        self.total = self.bad = 0
        self.events = queue.Queue()
        self.samples = queue.Queue(maxsize=2000)
        self.reader = MileageReader(device, self.events, self.samples, self.args.replay)
        self.connect_button.configure(text='连接中…', state='disabled')
        self.reader.start()

    def toggle_record(self):
        if self.csv_file:
            self.stop_record()
            return
        destination = filedialog.asksaveasfilename(
            parent=self.root, title='记录实时里程数据', defaultextension='.csv',
            initialfile=datetime.now().strftime('mileage_%Y%m%d_%H%M%S.csv'),
            filetypes=[('CSV 数据', '*.csv')])
        if not destination:
            return
        try:
            self.csv_file = open(destination, 'x', newline='', encoding='utf-8-sig')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(('host_utc',) + FIELDS)
            self.recorded = 0
            self.record_error = None
            self.record_button.configure(text='停止记录')
            self.record_status.configure(text=Path(destination).name)
        except OSError as error:
            self.stop_record()
            messagebox.showerror('记录失败', str(error), parent=self.root)

    def stop_record(self):
        if self.csv_file:
            try:
                self.csv_file.close()
            except OSError as error:
                self.note.configure(text='关闭记录文件失败 · ' + str(error))
        self.csv_file = self.csv_writer = None
        self.record_button.configure(text='开始记录 CSV')
        self.record_status.configure(text=f'已保存 {self.recorded} 条' if self.recorded else '未记录')

    def accept(self, received, record, errors):
        if self.last_sample:
            previous = self.last_sample
            tick_backwards = record.tick < previous.tick and previous.tick - record.tick < 0x80000000
            distance_reset = float(record.values[4]) + .00001 < float(previous.values[4])
            if tick_backwards or distance_reset:
                self.track.append(None)
        self.last_sample = record
        self.last_rx = received
        self.total += 1
        self.bad = errors
        self.arrivals.append(received)
        if record.valid:
            self.track.append((record.forward, record.left, record.yaw))
        else:
            self.track.append(None)
        if self.csv_writer:
            try:
                self.csv_writer.writerow((datetime.now(timezone.utc).isoformat(),) + record.values)
                self.recorded += 1
                if self.recorded % 20 == 0:
                    self.csv_file.flush()
            except OSError as error:
                self.stop_record()
                self.record_error = '记录中断 · ' + str(error)
        self.dirty_plot = True

    def poll(self):
        try:
            for _ in range(250):
                received, record, errors = self.samples.get_nowait()
                self.accept(received, record, errors)
        except queue.Empty:
            pass
        try:
            while True:
                kind, detail = self.events.get_nowait()
                if kind == 'connected':
                    self.connected = True
                    self.status.configure(text='● ' + detail, fg=self.ACCENT)
                    self.connect_button.configure(text='断开', state='normal')
                elif kind == 'error':
                    self.note.configure(text='连接异常 · ' + detail)
                elif kind == 'done':
                    self.connected = False
                    self.status.configure(text='● ' + detail, fg=self.MUTED)
                    self.connect_button.configure(text='连接', state='normal')
                    self.stop_record()
        except queue.Empty:
            pass
        if self.closing:
            if not self.reader or not self.reader.is_alive():
                self.root.destroy()
                return
        else:
            self.update_display()
        self.root.after(50, self.poll)

    def update_display(self):
        now = time.monotonic()
        fresh = self.connected and self.last_rx is not None and now - self.last_rx < 1
        if self.last_sample:
            s = self.last_sample
            color = self.ACCENT if fresh and s.valid else self.MUTED
            for key, value in (('forward', s.forward), ('left', s.left),
                               ('yaw', math.degrees(s.yaw)), ('distance', float(s.values[4]))):
                self.metrics[key].configure(text=f'{value:+.3f}' if key != 'distance' else f'{value:.3f}',
                                            fg=color)
            flags = s.flags
            quality = '航向融合' if flags & 1 else '编码器回退'
            if flags & 4:
                quality += ' / 姿态拒绝'
            if flags & 32:
                quality = 'IMU 已禁用'
            self.details['clock'].configure(text=f'{s.tick / 1000:.3f} s')
            self.details['wheel'].configure(text=f'{math.degrees(float(s.values[5])):+.2f}°')
            self.details['imu'].configure(text=quality)
            self.details['age'].configure(text='无有效样本' if int(float(s.values[6])) == 0xffffffff
                                          else s.values[6] + ' ms')
            self.details['valid'].configure(text=('有效' if s.valid else '无效') + f' / flags 0x{flags:02X}')
            self.details['frames'].configure(text=str(self.total))
            self.details['errors'].configure(text=str(self.bad))
        recent = [t for t in self.arrivals if now - t < 2]
        interval = recent[-1] - recent[0] if len(recent) > 1 else 0
        rate = (len(recent) - 1) / interval if interval > 0 else 0
        self.details['rate'].configure(text=f'{rate:.1f} Hz')
        if self.connected:
            age = now - self.last_rx if self.last_rx is not None else None
            if fresh:
                self.note.configure(text='已接收 CRC 有效里程数据。轨迹自动等比例缩放，+航向为逆时针。')
            else:
                self.note.configure(text='等待有效里程数据 · 请检查 PD5/PD6 接线、共地及串口占用'
                                    + (f' · 已中断 {age:.1f} s' if age is not None else ''))
        if self.reader and self.reader.display_dropped:
            self.note.configure(text=f'界面队列溢出 {self.reader.display_dropped} 条，CSV 记录可能不连续。')
        if self.record_error:
            self.note.configure(text=self.record_error)
        if self.dirty_plot:
            self.draw_track()
            self.dirty_plot = False

    def mark_plot(self):
        self.dirty_plot = True

    def clear_track(self):
        self.track.clear()
        self.dirty_plot = True

    def draw_track(self):
        c = self.canvas
        c.delete('all')
        width, height = c.winfo_width(), c.winfo_height()
        if width < 140 or height < 120:
            return
        points = [p for p in self.track if p is not None]
        xmin = min([0] + [p[0] for p in points])
        xmax = max([0] + [p[0] for p in points])
        ymin = min([0] + [p[1] for p in points])
        ymax = max([0] + [p[1] for p in points])
        span_x, span_y = max(xmax - xmin, 1), max(ymax - ymin, 1)
        scale = min((width - 100) / (span_x * 1.2), (height - 80) / (span_y * 1.2))
        cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2

        def xy(x, y):
            return width / 2 + (x - cx) * scale, height / 2 - (y - cy) * scale

        step = 10 ** math.floor(math.log10(max(span_x, span_y) / 5))
        while step * scale < 55:
            step *= 2
        for axis, low, high in ((0, cx - width / (2 * scale), cx + width / (2 * scale)),
                                (1, cy - height / (2 * scale), cy + height / (2 * scale))):
            value = math.ceil(low / step) * step
            while value <= high:
                if abs(value) < step * .000001:
                    value = 0.0
                px, py = xy(value, value)
                if axis == 0 and 35 <= px <= width - 18:
                    c.create_line(px, 18, px, height - 27, fill='#22344c')
                    c.create_text(px, height - 15, text=f'{value:.2f}', fill=self.MUTED, font=('Segoe UI', 9))
                elif axis == 1 and 18 <= py <= height - 27:
                    c.create_line(35, py, width - 18, py, fill='#22344c')
                    c.create_text(30, py, text=f'{value:.2f}', fill=self.MUTED, anchor='e', font=('Segoe UI', 9))
                value += step
        segment = []
        for p in self.track:
            if p is None:
                if len(segment) >= 4:
                    c.create_line(*segment, fill=self.ACCENT, width=2)
                segment = []
            else:
                segment.extend(xy(p[0], p[1]))
        if len(segment) >= 4:
            c.create_line(*segment, fill=self.ACCENT, width=2)
        if points:
            x, y, yaw = points[-1]
            px, py = xy(x, y)
            c.create_oval(px - 5, py - 5, px + 5, py + 5, fill=self.ACCENT, outline='')
            c.create_line(px, py, px + 27 * math.cos(yaw), py - 27 * math.sin(yaw),
                          fill='#f6bf66', width=3, arrow='last')
        else:
            c.create_text(width / 2, height / 2, text='等待有效位姿记录',
                          fill=self.MUTED, font=('Microsoft YaHei UI', 14))
        c.create_text(width - 20, height - 36, text='X / m →', fill=self.MUTED, anchor='e')
        c.create_text(42, 13, text='↑ Y / m', fill=self.MUTED, anchor='w')

    def close(self):
        self.closing = True
        self.stop_record()
        if self.reader:
            self.reader.stop_requested.set()
        self.status.configure(text='● 正在关闭', fg=self.MUTED)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port')
    parser.add_argument('--allow-vcp', action='store_true')
    parser.add_argument('--connect', action='store_true')
    parser.add_argument('--replay', type=Path, help='Replay raw ODOM wire records, without opening a serial port')
    args = parser.parse_args()
    root = tk.Tk()
    MileageMonitor(root, args)
    root.mainloop()


if __name__ == '__main__':
    main()
