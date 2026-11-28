"""Live and replay plots for the local PX4 simulation CSV."""

import argparse
import csv
import math
from pathlib import Path
import socket
import time
import tkinter as tk
from tkinter import ttk


PALETTE = ("#5fd9ca", "#8cb8ff", "#f5bd76")
TEXT = "#c4d5e4"
MISSING = float("nan")


def numeric(row, name):
    try:
        return float(row[name])
    except (KeyError, TypeError, ValueError):
        return MISSING


class CsvTail:
    def __init__(self, path):
        self.path = path
        self.header = None
        self.offset = 0
        self.rows = []

    def read(self):
        try:
            with self.path.open("r", encoding="utf-8", newline="") as stream:
                stream.seek(self.offset)
                for line in stream.readlines():
                    if not line.endswith("\n"):
                        break
                    self.offset += len(line.encode("utf-8"))
                    values = next(csv.reader([line]))
                    if self.header is None:
                        self.header = values
                    elif len(values) == len(self.header):
                        self.rows.append(dict(zip(self.header, values)))
        except FileNotFoundError:
            pass


class Plot(tk.Canvas):
    def __init__(self, parent, title):
        super().__init__(parent, background="#111f2b", highlightthickness=0, width=480, height=190)
        self.title = title

    def draw(self, series, equal_scale=False):
        self.delete("all")
        width, height = self.winfo_width(), self.winfo_height()
        self.create_text(12, 14, anchor="w", text=self.title, fill=TEXT)
        points = [(x, y) for rows, _, _ in series for x, y in rows if math.isfinite(x) and math.isfinite(y)]
        if not points or width < 100 or height < 70:
            self.create_text(width / 2, height / 2, text="暂无数据", fill=TEXT)
            return
        lo_x, hi_x = min(x for x, _ in points), max(x for x, _ in points)
        lo_y, hi_y = min(y for _, y in points), max(y for _, y in points)
        margin_x = max(0.10, (hi_x - lo_x) * 0.06)
        margin_y = max(0.10, (hi_y - lo_y) * 0.12)
        lo_x, hi_x, lo_y, hi_y = lo_x - margin_x, hi_x + margin_x, lo_y - margin_y, hi_y + margin_y
        x0, x1, y0, y1 = 51, width - 15, height - 28, 31
        if equal_scale:
            scale = max((hi_x - lo_x) / (x1 - x0), (hi_y - lo_y) / (y0 - y1))
            center_x, center_y = (lo_x + hi_x) / 2, (lo_y + hi_y) / 2
            span_x, span_y = scale * (x1 - x0) / 2, scale * (y0 - y1) / 2
            lo_x, hi_x, lo_y, hi_y = center_x - span_x, center_x + span_x, center_y - span_y, center_y + span_y

        for index in range(5):
            fraction = index / 4
            x = x0 + (x1 - x0) * fraction
            y = y0 - (y0 - y1) * fraction
            self.create_line(x, y0, x, y1, fill="#2a3c4b")
            self.create_line(x0, y, x1, y, fill="#2a3c4b")
            self.create_text(x, y0 + 12, text=f"{lo_x + (hi_x - lo_x) * fraction:.1f}", fill=TEXT)
            self.create_text(x0 - 5, y, anchor="e", text=f"{lo_y + (hi_y - lo_y) * fraction:.2f}", fill=TEXT)

        for rows, color, dashed in series:
            segment = []
            for x, y in [*rows, (MISSING, MISSING)]:
                if math.isfinite(x) and math.isfinite(y):
                    segment.extend((x0 + (x1 - x0) * (x - lo_x) / (hi_x - lo_x),
                                    y0 - (y0 - y1) * (y - lo_y) / (hi_y - lo_y)))
                else:
                    if len(segment) >= 4:
                        self.create_line(*segment, fill=color, width=2, dash=(5, 4) if dashed else ())
                    elif segment:
                        px, py = segment
                        self.create_oval(px - 2, py - 2, px + 2, py + 2, fill=color, outline="")
                    segment = []


class Dashboard:
    def __init__(self, root, args):
        self.root = root
        self.args = args
        self.nav = CsvTail(args.log)
        self.truth = CsvTail(args.truth) if args.truth else None
        self.client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if args.velocity and not args.replay else None
        self.pulse_end = 0.0
        self.speed = (0, 0, 0)
        self.index = tk.IntVar(value=0)
        self.playing = False
        self.clock = 0.0
        self.last_event = None

        root.title("PX4 导航调试 / " + ("回放" if args.replay else "实时"))
        root.geometry("1220x790")
        controls = ttk.Frame(root, padding=8)
        controls.pack(fill="x")
        self.status = ttk.Label(controls, text="等待导航 CSV")
        self.status.pack(side="left")
        self.control_notice = ttk.Label(controls)
        self.control_notice.pack(side="right")
        self.estimate = ttk.Label(root, padding=(8, 0, 8, 5), text="")
        self.estimate.pack(fill="x")

        charts = ttk.Frame(root, padding=(8, 0))
        charts.pack(fill="both", expand=True)
        charts.columnconfigure(0, weight=1, uniform="charts")
        charts.columnconfigure(1, weight=1, uniform="charts")
        charts.rowconfigure(0, weight=3)
        charts.rowconfigure(1, weight=2)
        self.xy = Plot(charts, "XY 轨迹 / m · 绿估计  橙真值")
        self.altitude = Plot(charts, "相对高度 / m · 横轴 s")
        self.velocity = Plot(charts, "局部速度 / m/s · 绿东  蓝北  橙上 · 虚线期望")
        self.xy.grid(row=0, column=0, sticky="nsew", padx=(0, 3), pady=(0, 4))
        self.altitude.grid(row=0, column=1, sticky="nsew", padx=(3, 0), pady=(0, 4))
        self.velocity.grid(row=1, column=0, columnspan=2, sticky="nsew")
        self.events = tk.Listbox(root, height=5, background="#111f2b", foreground=TEXT, borderwidth=0)
        self.events.pack(fill="x", padx=8, pady=(6, 0))

        footer = ttk.Frame(root, padding=8)
        footer.pack(fill="x")
        if args.replay:
            ttk.Button(footer, text="播放 / 暂停", command=self.toggle).pack(side="left")
            self.slider = tk.Scale(footer, from_=0, to=0, orient="horizontal", variable=self.index,
                                   command=lambda _: self.render())
            self.slider.pack(fill="x", expand=True)
        elif self.client:
            for text, speed in (("前 0.2", (0.2, 0, 0)), ("左 0.2", (0, 0.2, 0)),
                                ("上 0.15", (0, 0, 0.15)), ("有效零速", (0, 0, 0))):
                ttk.Button(footer, text=text, command=lambda value=speed: self.pulse(value)).pack(side="left", padx=3)
            ttk.Button(footer, text="结束外部输入", command=self.invalidate).pack(side="left", padx=3)
            ttk.Label(footer, text="测试脉冲持续 0.65 秒 · 航点到达后接收").pack(side="left", padx=12)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.update()

    def send(self, valid):
        timestamp = time.time_ns() // 1_000_000
        vx, vy, vz = self.speed
        packet = f"V1 {timestamp} {int(valid)} {vx} {vy} {vz}"
        self.client.sendto(packet.encode("ascii"), ("127.0.0.1", self.args.speed_port))

    def pulse(self, velocity):
        self.speed = velocity
        self.pulse_end = time.monotonic() + 0.65
        self.control_notice.configure(text=f"测试指令 {velocity} m/s")

    def invalidate(self):
        self.pulse_end = 0.0
        self.speed = (0, 0, 0)
        self.send(False)
        self.control_notice.configure(text="外部输入已标记无效")

    def close(self):
        if self.client:
            self.invalidate()
            self.client.close()
        self.root.destroy()

    def toggle(self):
        if self.index.get() >= len(self.nav.rows) - 1:
            self.index.set(0)
        self.clock = time.monotonic() - numeric(self.nav.rows[self.index.get()], "elapsed_ms") / 1000 if self.nav.rows else 0
        self.playing = not self.playing

    def update(self):
        self.nav.read()
        if self.truth:
            self.truth.read()
        if self.args.replay:
            end = max(0, len(self.nav.rows) - 1)
            self.slider.configure(to=end)
            current = self.index.get()
            if self.playing:
                elapsed = (time.monotonic() - self.clock) * 1000
                while current < end and numeric(self.nav.rows[current + 1], "elapsed_ms") <= elapsed:
                    current += 1
                self.index.set(current)
                self.playing = current < end
        elif self.nav.rows:
            self.index.set(len(self.nav.rows) - 1)
        self.render()
        self.root.after(100, self.update)

        if self.client and self.pulse_end and time.monotonic() < self.pulse_end:
            self.send(True)
        elif self.pulse_end:
            self.pulse_end = 0.0
            self.control_notice.configure(text="测试脉冲已结束")

    def render(self):
        if not self.nav.rows:
            return
        index = self.index.get()
        row = self.nav.rows[index]
        wall = numeric(row, "unix_ms")
        live_lag = (time.time_ns() / 1_000_000 - wall) / 1000
        link = row.get("link", "?")
        if not self.args.replay and live_lag > 1.0:
            link = "日志停止"
        else:
            link = "连接" if link == "1" else "离线"
        range_m = numeric(row, "range_m")
        range_text = f"{range_m:.2f} m" if math.isfinite(range_m) else "—"
        self.status.configure(text=(
            f"任务 {row.get('stage')}    来源 {row.get('source')}    PX4 {row.get('mode')}    "
            f"链路 {link}    定位 {row.get('state_valid')}    光流输入 {row.get('flow')}    "
            f"下视 {range_text}    解锁 {row.get('armed')}    着陆 {row.get('landed')}"))
        position = [numeric(row, axis) for axis in ("east", "north", "up")]
        if all(map(math.isfinite, position)):
            location = " / ".join(f"{coordinate:.2f}" for coordinate in position)
            self.estimate.configure(text=f"局部 ENU  {location} m    样本年龄 {row.get('position_age_ms')} ms"
                                         f"    EKF 标志 {row.get('estimator_flags')}")
        else:
            self.estimate.configure(text="等待有效的局部位姿")

        events = []
        previous = None
        for sample in self.nav.rows[:index + 1]:
            key = tuple(sample.get(name) for name in ("stage", "event", "ack_command", "ack_result"))
            if key != previous:
                events.append(f"{numeric(sample, 'elapsed_ms') / 1000:6.2f}s  {key[0]}  {key[1]}"
                              f"   ACK {key[2]} / {key[3]}")
                previous = key
        if events[-1:] != self.last_event:
            self.events.delete(0, tk.END)
            for event in events[-50:]:
                self.events.insert(tk.END, event)
            self.events.see(tk.END)
            self.last_event = events[-1:]

        rows = self.nav.rows[:index + 1]
        first = next((sample for sample in rows if sample.get("state_valid") == "1"), {})
        up_start = numeric(first, "up")
        east_start, north_start = numeric(first, "east"), numeric(first, "north")
        if len(rows) > 1000:
            rows = rows[::math.ceil(len(rows) / 1000)] + [row]
        elapsed = [numeric(sample, "elapsed_ms") / 1000 for sample in rows]
        xy = [[(numeric(sample, "east") - east_start, numeric(sample, "north") - north_start)
               for sample in rows]]
        altitude = [list(zip(elapsed, [numeric(sample, "up") - up_start for sample in rows]))]
        if self.truth and self.truth.rows and first:
            raw = self.truth.rows
            start_wall = numeric(first, "unix_ms")
            reference = min(raw, key=lambda sample: abs(numeric(sample, "unix_ms") - start_wall))
            origin_wall = numeric(self.nav.rows[0], "unix_ms")
            trace = [sample for sample in raw[::max(1, math.ceil(len(raw) / 1000))]
                     if start_wall <= numeric(sample, "unix_ms") <= wall]
            xy.append([(numeric(sample, "east") - numeric(reference, "east"),
                        numeric(sample, "north") - numeric(reference, "north")) for sample in trace])
            altitude.append([((numeric(sample, "unix_ms") - origin_wall) / 1000,
                              numeric(sample, "up") - numeric(reference, "up")) for sample in trace])
        self.xy.draw([(points, (PALETTE[0], PALETTE[2])[i], False) for i, points in enumerate(xy)], equal_scale=True)
        self.altitude.draw([(points, (PALETTE[0], PALETTE[2])[i], False) for i, points in enumerate(altitude)])
        speed_series = []
        for axis, color in zip(("ve", "vn", "vu"), PALETTE):
            for key in (axis, "cmd_" + axis):
                speed_series.append((list(zip(elapsed, [numeric(sample, key) for sample in rows])),
                                     color, key != axis))
        self.velocity.draw(speed_series)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--truth", type=Path)
    parser.add_argument("--replay", action="store_true")
    parser.add_argument("--velocity", action="store_true")
    parser.add_argument("--speed-port", type=int, default=14660)
    args = parser.parse_args()
    root = tk.Tk()
    Dashboard(root, args)
    root.mainloop()


if __name__ == "__main__":
    main()
