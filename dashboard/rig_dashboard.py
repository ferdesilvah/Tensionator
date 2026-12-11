"""Dyneema capstan rig dashboard.

    python rig_dashboard.py            # pick the COM port in the GUI
    python rig_dashboard.py --sim      # simulated rig (no hardware)
    python rig_dashboard.py --sim --sim-drop 20   # sim that "unplugs" every 20 s

Architecture
  Link thread  : owns the serial port, reconnects automatically, validates checksums,
                 and writes the CSV log itself — logging never waits on the GUI.
  GUI (Tk)     : drains a queue every 100 ms, redraws plots every 300 ms.
Dependencies: pyserial, numpy, matplotlib (tkinter ships with Python).
"""
from __future__ import annotations

import argparse
import csv
import os
import queue
import threading
import time
import tkinter as tk
from datetime import datetime, timezone
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import numpy as np
import serial
from serial.tools import list_ports
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402

from rig_protocol import DATA_FIELDS, ParseError, Sample, command, parse_sample, split_line

BAUD = 115200
SIM_PORT = "SIM"
STALL_PING_S = 2.0       # no data this long -> send PING
STALL_RECONNECT_S = 5.0  # no data this long -> close and reopen the port
TEST_MODES = {"HOLD", "RAMP", "RAMPF", "CYCLE", "INCR"}
UNLOADED_MAX_N = 5.0     # |force| above this when zeroing position counts as "loaded"
DRUM_DIAMETER_MM = 22.479               # bare capstan drum, from CAD
DRUM_RADIUS_MM = DRUM_DIAMETER_MM / 2   # 11.2395 mm
ROPE_DIA_RANGE_MM = (0.1, 5.0)          # sanity limits for the rope-size entry


def reff_for_rope(rope_dia_mm: float) -> float:
    """Rope-centreline winding radius (firmware `reff`) for one layer of rope on the drum."""
    lo, hi = ROPE_DIA_RANGE_MM
    if not lo <= rope_dia_mm <= hi:
        raise ValueError(f"rope diameter must be {lo:g}–{hi:g} mm")
    return DRUM_RADIUS_MM + rope_dia_mm / 2


class Tooltip:
    """Small help box shown while the pointer rests on a widget."""

    DELAY_MS = 500

    def __init__(self, widget: tk.Widget, text: str):
        self.widget, self.text = widget, text
        self.tip: tk.Toplevel | None = None
        self.job: str | None = None
        widget.bind("<Enter>", self._schedule, add="+")
        widget.bind("<Leave>", self._hide, add="+")
        widget.bind("<ButtonPress>", self._hide, add="+")

    def _schedule(self, _e=None) -> None:
        self._cancel()
        self.job = self.widget.after(self.DELAY_MS, self._show)

    def _cancel(self) -> None:
        if self.job is not None:
            self.widget.after_cancel(self.job)
            self.job = None

    def _show(self) -> None:
        self.job = None
        x = self.widget.winfo_rootx() + 12
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 4
        self.tip = tw = tk.Toplevel(self.widget)
        tw.wm_overrideredirect(True)
        tw.wm_geometry(f"+{x}+{y}")
        tk.Label(tw, text=self.text, justify="left", background="#ffffe0", relief="solid",
                 borderwidth=1, wraplength=340, font=("Segoe UI", 9), padx=6, pady=4).pack()

    def _hide(self, _e=None) -> None:
        self._cancel()
        if self.tip is not None:
            self.tip.destroy()
            self.tip = None


class TabTooltip(Tooltip):
    """Tooltip for ttk.Notebook tabs: shows texts[i] while the pointer rests on tab i."""

    def __init__(self, nb: ttk.Notebook, texts: list[str]):
        super().__init__(nb, "")
        self.texts = texts
        self.tab: int | None = None
        nb.bind("<Motion>", self._motion, add="+")

    def _tab_at(self, x: int, y: int) -> int | None:
        nb = self.widget
        if not nb.identify(x, y) or nb.identify(x, y) == "client":
            return None
        try:
            i = nb.index(f"@{x},{y}")
        except tk.TclError:
            return None
        return i if isinstance(i, int) and 0 <= i < len(self.texts) else None

    def _schedule(self, e=None) -> None:     # <Enter>: wait for <Motion> to pick the tab
        if e is not None:
            self._motion(e)

    def _motion(self, e) -> None:
        i = self._tab_at(e.x, e.y)
        if i == self.tab:
            return
        self._hide()
        self.tab = i
        if i is not None:
            self.text = self.texts[i]
            self.job = self.widget.after(self.DELAY_MS, self._show)

    def _show(self) -> None:
        super()._show()
        if self.tip is not None:             # below the tab strip, not the whole notebook
            x = self.widget.winfo_pointerx() + 12
            y = self.widget.winfo_rooty() + 30
            self.tip.wm_geometry(f"+{x}+{y}")

    def _hide(self, _e=None) -> None:
        super()._hide()
        if _e is not None and _e.type == tk.EventType.Leave:
            self.tab = None


TAB_HELP = [
    "Hold — creep test\n"
    "Use it to: keep the rope at one constant tension for minutes to hours.\n"
    "End goal: line travel vs. time at a fixed load — how fast the rope (and its "
    "termination) creeps, and whether it survives sustained load.",

    "Step — manual force steps\n"
    "Use it to: change the tension by a set amount and then let go, e.g. pretensioning "
    "or walking up through load levels by hand.\n"
    "End goal: force vs. travel at chosen load points, and how much the force relaxes "
    "after each step while the motor holds still.",

    "Ramp — pull until torn\n"
    "Use it to: load the rope continuously until it is torn apart (or reaches fmax), at "
    "either a constant displacement rate or a constant force rate. Knot slips do not end "
    "the test; they are logged as SLIP events and the pull continues.\n"
    "End goal: breaking load, travel at break, the force–displacement curve (stiffness), "
    "and when and how far the termination slipped on the way.",

    "Cycle — fatigue test\n"
    "Use it to: load and unload the rope repeatedly between a low and a high force.\n"
    "End goal: cycles to failure, and how stretch and stiffness change from cycle to cycle "
    "(permanent elongation building up).",

    "Setup — prepare the rig (not a test)\n"
    "Use it to: jog the rope, zero position, tare and calibrate the load cell, fix force or "
    "motor direction, set the rope size and other parameters, or run without the load cell.\n"
    "End goal: a calibrated, correctly configured rig, so the test data can be trusted.",
]

MODE_HELP = {
    "hold": "HOLD — creep test at constant tension.\n"
            "Ramps the tension to the setpoint at the approach rate, then keeps adjusting the "
            "motor to hold that force while the rope creeps. Pressing again during a hold changes "
            "the setpoint (and restarts the duration timer) without restarting the test. Stops on STOP, on break, or when the PC's "
            "duration timer runs out. If the board resets mid-hold, it resumes on its own.",
    "step_add": "INCR — force step up.\n"
                "Raises the tension by the set amount from wherever it is now, at the set rate, "
                "then stops. The motor holds its position afterwards, so the force will drift "
                "down as the rope creeps.",
    "step_remove": "INCR — force step down.\n"
                   "Lowers the tension by the set amount from wherever it is now, at the set rate, "
                   "then stops and holds position.",
    "ramp": "RAMP — constant displacement rate (pull until torn).\n"
            "Winds rope in at a fixed mm/min regardless of force. Force drops from knot slip "
            "are logged as SLIP and the pull continues. Ends when the force stays near zero "
            "(below 10 N or 5 % of peak) for 2 s — the rope is torn — or at fmax or the "
            "travel limit.",
    "rampf": "RAMPF — constant force rate (pull until torn).\n"
             "Raises the tension at a fixed N/s, adjusting motor speed as needed. After a knot "
             "slip it winds in to catch up and carries on (logged as SLIP). Ends when the "
             "force stays near zero for 2 s — the rope is torn — or at fmax or the travel limit.",
    "cycle": "CYCLE — fatigue cycling between two forces.\n"
             "Winds in at the set mm/min until the force reaches High, then unwinds until it falls "
             "to Low; that is one cycle. Optionally pauses at each limit for the dwell time. Ends "
             "after the cycle count (0 = run until stopped), on break, or if the rope goes slack.",
}


def iso_now(t: float) -> str:
    return datetime.fromtimestamp(t, timezone.utc).isoformat(timespec="milliseconds")


# =============================================================================== logging
class CsvLogger:
    """Thread-safe CSV writer: <stem>.csv (samples) and <stem>_events.csv."""

    def __init__(self):
        self.lock = threading.Lock()
        self.f = self.ef = None
        self.w = self.ew = None
        self.path: Path | None = None
        self.rows = 0
        self.t_start = 0.0
        self._last_flush = self._last_sync = 0.0
        # Latest device RUN event (test start, the OLED timer's zero), kept even while not
        # recording: auto-record opens the files after the command is sent, so the RUN reply
        # can arrive first. start() copies it into the new events file.
        self.last_run: tuple[float, str] | None = None

    @property
    def active(self) -> bool:
        return self.f is not None

    def start(self, folder: Path, tag: str, meta: dict[str, str]) -> Path:
        with self.lock:
            self._close_locked()
            folder.mkdir(parents=True, exist_ok=True)
            stem = datetime.now().strftime("%Y%m%d_%H%M%S") + (f"_{tag}" if tag else "")
            self.path = folder / f"{stem}.csv"
            self.f = open(self.path, "w", newline="", encoding="utf-8")
            self.ef = open(folder / f"{stem}_events.csv", "w", newline="", encoding="utf-8")
            self.w, self.ew = csv.writer(self.f), csv.writer(self.ef)
            self.w.writerow(["host_time_utc", "host_unix_s", "elapsed_s", *DATA_FIELDS])
            self.ew.writerow(["host_time_utc", "host_unix_s", "kind", "detail"])
            self.t_start = time.time()
            for k, v in meta.items():
                self.ew.writerow([iso_now(self.t_start), f"{self.t_start:.3f}", "META", f"{k}={v}"])
            if self.last_run:
                t, detail = self.last_run
                self.ew.writerow([iso_now(t), f"{t:.3f}", "DEV", detail])
            self.rows = 0
            return self.path

    def sample(self, t: float, s: Sample) -> None:
        with self.lock:
            if not self.w:
                return
            self.w.writerow([iso_now(t), f"{t:.3f}", f"{t - self.t_start:.3f}", s.dev_ms, s.seq,
                             f"{s.force:.2f}", s.raw, f"{s.pos:.4f}", f"{s.vel:.4f}", s.mode,
                             f"{s.setpoint:.1f}", s.fault])
            self.rows += 1
            self._maybe_flush(t)

    def event(self, t: float, kind: str, detail: str) -> None:
        with self.lock:
            if kind == "DEV" and detail.startswith("RUN,"):
                self.last_run = (t, detail)
            if not self.ew:
                return
            self.ew.writerow([iso_now(t), f"{t:.3f}", kind, detail])
            self.ef.flush()

    def _maybe_flush(self, t: float) -> None:
        if t - self._last_flush > 1.0:
            self.f.flush()
            self._last_flush = t
        if t - self._last_sync > 10.0:   # survive a PC crash / power cut mid-creep
            os.fsync(self.f.fileno())
            os.fsync(self.ef.fileno())
            self._last_sync = t

    def stop(self) -> None:
        with self.lock:
            self._close_locked()

    def _close_locked(self) -> None:
        for fh in (self.f, self.ef):
            if fh:
                fh.flush()
                os.fsync(fh.fileno())
                fh.close()
        self.f = self.ef = self.w = self.ew = None


# =============================================================================== serial link
class Link(threading.Thread):
    """Owns the port. Posts (kind, host_time, payload) tuples to `inbox`."""

    def __init__(self, inbox: queue.Queue, logger: CsvLogger, sim_drop: float = 0.0):
        super().__init__(daemon=True)
        self.inbox, self.logger, self.sim_drop = inbox, logger, sim_drop
        self.port: str | None = None
        self.serial_number: str | None = None   # lets us find the board if its COM number changes
        self.want = False
        self.connected = False
        self.cmds: queue.Queue[str] = queue.Queue()
        self.ser = None
        self.bad_lines = 0
        self.seq_gaps = 0
        self._last_seq: int | None = None
        self._last_ms: int | None = None
        self._halt = threading.Event()

    # ---- called from the GUI thread ----
    def connect(self, port: str) -> None:
        self.port, self.serial_number, self.want = port, None, True

    def disconnect(self) -> None:
        self.want = False

    def send(self, text: str) -> bool:
        if not self.connected:
            return False            # never queue commands for "later": stale commands are unsafe
        self.cmds.put(text)
        return True

    def shutdown(self) -> None:
        self._halt.set()

    # ---- thread body ----
    def _post(self, kind: str, payload) -> None:
        self.inbox.put((kind, time.time(), payload))

    def _status(self, text: str) -> None:
        self._post("status", text)

    def _resolve_port(self) -> str | None:
        if self.port == SIM_PORT:
            return SIM_PORT
        ports = list(list_ports.comports())
        for p in ports:
            if p.device == self.port:
                if p.serial_number:
                    self.serial_number = p.serial_number
                if not self.serial_number or p.serial_number == self.serial_number:
                    return p.device
        if self.serial_number:                       # re-enumerated under another COM number
            for p in ports:
                if p.serial_number == self.serial_number:
                    return p.device
        return None

    def _open(self) -> bool:
        dev = self._resolve_port()
        if dev is None:
            self._status(f"waiting for {self.port}")
            return False
        try:
            if dev == SIM_PORT:
                from rig_sim import SimDevice
                self.ser = SimDevice(drop_every_s=self.sim_drop)
            else:
                s = serial.Serial()
                s.port, s.baudrate, s.timeout, s.write_timeout = dev, BAUD, 0.1, 1.0
                # UNO R4 (native USB): opening the port never resets it (only a 1200-baud
                # "touch" does, which we never do). Assert DTR so the USB CDC link is "open".
                s.dtr = True
                s.rts = False
                s.open()
                self.ser = s
        except (serial.SerialException, OSError) as e:
            self._status(f"open {dev} failed: {e}")
            self.ser = None
            return False
        self.connected = True
        self._last_seq = None
        self._status(f"connected {dev}")
        self.logger.event(time.time(), "LINK", f"connected {dev}")
        self.cmds.put("GET")
        return True

    def _close(self, why: str) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:  # noqa: BLE001 — closing a dead port can raise anything
                pass
        was = self.connected
        self.ser, self.connected = None, False
        while not self.cmds.empty():                 # drop anything not yet sent
            self._post("log", f"not sent (link down): {self.cmds.get_nowait()}")
        if was:
            self.logger.event(time.time(), "LINK", f"lost: {why}")
        self._status(f"disconnected: {why}" if not self.want else f"reconnecting ({why})")

    def run(self) -> None:
        buf = b""
        last_rx = time.monotonic()
        pinged = False
        while not self._halt.is_set():
            if not self.want:
                if self.ser is not None:
                    self._close("by user")
                time.sleep(0.1)
                continue
            if self.ser is None:
                if not self._open():
                    time.sleep(1.0)
                    continue
                buf, last_rx, pinged = b"", time.monotonic(), False
            try:
                while not self.cmds.empty():
                    txt = self.cmds.get_nowait()
                    self.ser.write(command(txt))
                    self._post("sent", txt)
                    self.logger.event(time.time(), "CMD", txt)
                n = self.ser.in_waiting
                data = self.ser.read(n if n else 1)
            except (serial.SerialException, OSError) as e:
                self._close(str(e).splitlines()[0] if str(e) else type(e).__name__)
                time.sleep(0.5)
                continue
            now = time.monotonic()
            if data:
                last_rx, pinged = now, False
                buf += data
                *lines, buf = buf.split(b"\n")
                for ln in lines:
                    try:
                        self._on_line(ln.decode("ascii", "replace"))
                    except Exception as e:  # noqa: BLE001 — one bad line must never kill the link thread
                        self.bad_lines += 1
                        self._post("log", f"line handler error: {e!r}")
                if len(buf) > 4096:
                    buf = b""
            elif now - last_rx > STALL_RECONNECT_S:
                self._close(f"no data for {STALL_RECONNECT_S:.0f} s")
            elif now - last_rx > STALL_PING_S and not pinged:
                self.cmds.put("PING")
                pinged = True
        self._close("shutdown")

    def _on_line(self, line: str) -> None:
        line = line.strip()
        if not line:
            return
        t = time.time()
        try:
            f = split_line(line)
        except ParseError:
            self.bad_lines += 1          # partial line after (re)connect, or corruption
            return
        typ = f[0]
        if typ == "D":
            try:
                s = parse_sample(f)
            except ParseError:
                self.bad_lines += 1
                return
            if self._last_ms is not None and s.dev_ms + 1000 < self._last_ms:
                # device clock went backwards: it rebooted (its BOOT line may have been
                # sent before we reopened the port)
                self.logger.event(t, "DEV", f"REBOOT_DETECTED,uptime_ms={s.dev_ms}")
                self._post("event", ["REBOOT_DETECTED", f"uptime {s.dev_ms} ms"])
                self._last_seq = None
            self._last_ms = s.dev_ms
            if self._last_seq is not None and s.seq > self._last_seq + 1:
                self.seq_gaps += s.seq - self._last_seq - 1
            self._last_seq = s.seq
            self.logger.sample(t, s)
            self._post("sample", s)
        elif typ == "E":
            self._last_seq = None if len(f) > 2 and f[2] == "BOOT" else self._last_seq
            self.logger.event(t, "DEV", ",".join(f[2:]))
            self._post("event", f[2:])
        elif typ == "K":
            self._post("ack", f[1:])
        elif typ == "X":
            self.logger.event(t, "ERR", ",".join(f[1:]))
            self._post("err", f[1:])
        elif typ == "P" and len(f) >= 3:
            self._post("param", (f[1], f[2]))


# =============================================================================== plot data
class Series:
    """Growable numpy columns: host time (s since t0), force, position, setpoint."""

    def __init__(self):
        self.clear()

    def clear(self) -> None:
        self.n = 0
        self.a = np.empty((4, 4096))

    def add(self, t: float, f: float, p: float, sp: float) -> None:
        if self.n == self.a.shape[1]:
            self.a = np.concatenate([self.a, np.empty_like(self.a)], axis=1)
        self.a[:, self.n] = (t, f, p, sp)
        self.n += 1

    def view(self) -> np.ndarray:
        return self.a[:, :self.n]


def envelope(x: np.ndarray, ys: list[np.ndarray], max_pts: int = 3000):
    """Min/max decimation so short spikes (e.g. a break peak) survive downsampling."""
    n = len(x)
    if n <= max_pts:
        return x, ys
    b = int(np.ceil(n / (max_pts // 2)))
    m = (n // b) * b
    xo = np.repeat(x[:m:b], 2)
    out = []
    for y in ys:
        r = y[:m].reshape(-1, b)
        out.append(np.column_stack([r.min(axis=1), r.max(axis=1)]).ravel())
    return xo, out


# =============================================================================== GUI
class App:
    def __init__(self, root: tk.Tk, sim: bool, sim_drop: float):
        self.root = root
        root.title("Dyneema rig")
        root.geometry("1400x860")
        self.inbox: queue.Queue = queue.Queue()
        self.logger = CsvLogger()
        self.link = Link(self.inbox, self.logger, sim_drop)
        self.link.start()
        self.data = Series()
        self.t0 = time.time()
        self.last: Sample | None = None
        self.params: dict[str, str] = {}
        self.hold_deadline: float | None = None
        self.rate_t, self.rate_n, self.rate_hz = time.monotonic(), 0, 0.0

        self.out_dir = tk.StringVar(value=str(Path(__file__).resolve().parent / "data"))
        self.auto_rec = tk.BooleanVar(value=True)
        self._build()
        if sim:
            self.port_var.set(SIM_PORT)
            self._connect()
        root.protocol("WM_DELETE_WINDOW", self._on_close)
        root.after(100, self._poll)
        root.after(300, self._redraw)

    # ---------------------------------------------------------------- layout
    def _build(self) -> None:
        top = ttk.Frame(self.root, padding=4)
        top.pack(fill="x")
        ttk.Label(top, text="Port").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=28)
        self.port_cb.pack(side="left", padx=2)
        ttk.Button(top, text="↻", width=3, command=self._refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(top, text="Connect", command=self._toggle_connect)
        self.conn_btn.pack(side="left", padx=4)
        self.link_lbl = ttk.Label(top, text="disconnected", width=40)
        self.link_lbl.pack(side="left", padx=6)
        self.stats_lbl = ttk.Label(top, text="")
        self.stats_lbl.pack(side="right")
        self._refresh_ports()

        # readouts
        ro = ttk.Frame(self.root, padding=(6, 0))
        ro.pack(fill="x")
        big = ("Segoe UI", 22, "bold")
        self.f_lbl = ttk.Label(ro, text="---.-- N", font=big, width=12)
        self.f_lbl.pack(side="left")
        self.p_lbl = ttk.Label(ro, text="---.---- mm", font=("Segoe UI", 16), width=14)
        self.p_lbl.pack(side="left", padx=10)
        self.mode_lbl = ttk.Label(ro, text="mode: -", font=("Segoe UI", 14), width=16)
        self.mode_lbl.pack(side="left")
        self.fault_lbl = tk.Label(ro, text="", font=("Segoe UI", 14, "bold"), fg="white")
        self.fault_lbl.pack(side="left", padx=6)
        self.hold_lbl = ttk.Label(ro, text="", font=("Segoe UI", 12))
        self.hold_lbl.pack(side="left", padx=10)
        self.rec_lbl = ttk.Label(ro, text="not recording", font=("Segoe UI", 11))
        self.rec_lbl.pack(side="right")
        # red/green "set up" lights: green once done this connection, red after (re)connect
        self.zero_ind = self._make_ind(ro, "Pos zeroed")
        self.tare_ind = self._make_ind(ro, "Force tared")

        body = ttk.PanedWindow(self.root, orient="horizontal")
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body, padding=4, width=380)
        right = ttk.Frame(body)
        body.add(left, weight=0)
        body.add(right, weight=1)
        self._build_controls(left)
        self._build_plot(right)

    def _entry(self, parent, label: str, default: str, row: int, width: int = 9) -> tk.StringVar:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=1)
        v = tk.StringVar(value=default)
        ttk.Entry(parent, textvariable=v, width=width).grid(row=row, column=1, sticky="w", pady=1)
        return v

    def _build_controls(self, left: ttk.Frame) -> None:
        safety = ttk.LabelFrame(left, text="Safety", padding=4)
        safety.pack(fill="x")
        tk.Button(safety, text="STOP", bg="#c62828", fg="white", font=("Segoe UI", 14, "bold"),
                  command=lambda: self._send("STOP")).grid(row=0, column=0, rowspan=2, sticky="nsew", padx=2)
        ttk.Button(safety, text="E-stop (no decel)", command=lambda: self._send("ESTOP")).grid(row=0, column=1, sticky="ew")
        ttk.Button(safety, text="Clear fault", command=lambda: self._send("CLR")).grid(row=1, column=1, sticky="ew")
        ttk.Button(safety, text="Motor ON", command=lambda: self._send("ON")).grid(row=0, column=2, sticky="ew")
        ttk.Button(safety, text="Motor OFF…", command=self._motor_off).grid(row=1, column=2, sticky="ew")
        safety.columnconfigure(0, weight=1)

        nb = ttk.Notebook(left)
        nb.pack(fill="x", pady=4)

        # --- creep hold
        h = ttk.Frame(nb, padding=6)
        nb.add(h, text="Hold")
        self.h_sp = self._entry(h, "Setpoint (N)", "500", 0)
        self.h_rate = self._entry(h, "Approach rate (N/s)", "20", 1)
        self.h_dur = self._entry(h, "Duration (min, 0 = ∞)", "60", 2)
        bh = ttk.Button(h, text="Start / update hold", command=self._start_hold)
        bh.grid(row=3, column=0, columnspan=2, sticky="ew", pady=4)
        Tooltip(bh, MODE_HELP["hold"])
        ttk.Label(h, text="Duration is timed by this PC. If the PC or link\n"
                          "drops, the rig keeps holding until STOP.", foreground="#666").grid(row=4, column=0, columnspan=2, sticky="w")

        # --- force step (INCR)
        st = ttk.Frame(nb, padding=6)
        nb.add(st, text="Step")
        self.st_amt = self._entry(st, "Amount (N)", "50", 0)
        self.st_rate = self._entry(st, "Rate (N/s)", "20", 1)
        sb = ttk.Frame(st)
        sb.grid(row=2, column=0, columnspan=2, sticky="ew", pady=4)
        b_add = ttk.Button(sb, text="Add force", command=lambda: self._start_step(+1))
        b_add.pack(side="left", expand=True, fill="x")
        Tooltip(b_add, MODE_HELP["step_add"])
        b_rem = ttk.Button(sb, text="Remove force", command=lambda: self._start_step(-1))
        b_rem.pack(side="left", expand=True, fill="x")
        Tooltip(b_rem, MODE_HELP["step_remove"])
        ttk.Label(st, text="Changes the tension by this amount from where\n"
                           "it is now, then stops (motor holds position;\n"
                           "force will drift with creep).", foreground="#666").grid(row=3, column=0, columnspan=2, sticky="w")

        # --- ramp
        r = ttk.Frame(nb, padding=6)
        nb.add(r, text="Ramp")
        self.r_rate = self._entry(r, "Displacement rate (mm/min)", "50", 0)
        br = ttk.Button(r, text="Start displacement ramp", command=self._start_ramp)
        br.grid(row=1, column=0, columnspan=2, sticky="ew", pady=4)
        Tooltip(br, MODE_HELP["ramp"])
        self.rf_rate = self._entry(r, "Force rate (N/s)", "10", 2)
        brf = ttk.Button(r, text="Start force-rate ramp", command=self._start_rampf)
        brf.grid(row=3, column=0, columnspan=2, sticky="ew", pady=4)
        Tooltip(brf, MODE_HELP["rampf"])
        ttk.Label(r, text="Pulls through knot slips (logged as SLIP).\nEnds when the rope is torn (≈0 N for 2 s),\nat fmax, or at the travel limit.", foreground="#666").grid(row=4, column=0, columnspan=2, sticky="w")

        # --- cycle
        c = ttk.Frame(nb, padding=6)
        nb.add(c, text="Cycle")
        self.c_lo = self._entry(c, "Low force (N)", "100", 0)
        self.c_hi = self._entry(c, "High force (N)", "600", 1)
        self.c_rate = self._entry(c, "Rate (mm/min)", "60", 2)
        self.c_n = self._entry(c, "Cycles (0 = ∞)", "100", 3)
        self.c_dwell = self._entry(c, "Dwell at limits (s)", "0", 4)
        bc = ttk.Button(c, text="Start cycling", command=self._start_cycle)
        bc.grid(row=5, column=0, columnspan=2, sticky="ew", pady=4)
        Tooltip(bc, MODE_HELP["cycle"])

        # --- setup
        s = ttk.Frame(nb, padding=6)
        nb.add(s, text="Setup")
        self.m_dist = self._entry(s, "Move (mm, + tightens)", "5", 0)
        self.m_speed = self._entry(s, "Speed (mm/s)", "2", 1)
        bf = ttk.Frame(s)
        bf.grid(row=2, column=0, columnspan=2, sticky="ew")
        ttk.Button(bf, text="Tighten", command=lambda: self._move(+1)).pack(side="left", expand=True, fill="x")
        ttk.Button(bf, text="Loosen", command=lambda: self._move(-1)).pack(side="left", expand=True, fill="x")
        ttk.Button(bf, text="Zero pos", command=lambda: self._send("ZERO")).pack(side="left", expand=True, fill="x")
        ttk.Separator(s).grid(row=3, column=0, columnspan=2, sticky="ew", pady=6)
        ttk.Button(s, text="Tare (rope slack!)", command=self._tare).grid(row=4, column=0, columnspan=2, sticky="ew")
        self.cal_n = self._entry(s, "Known load (N)", "98.07", 5)
        ttk.Button(s, text="Calibrate with known load", command=self._cal).grid(row=6, column=0, columnspan=2, sticky="ew")
        ff = ttk.Frame(s)
        ff.grid(row=7, column=0, columnspan=2, sticky="ew")
        ttk.Button(ff, text="Flip force sign", command=self._flipcal).pack(side="left", expand=True, fill="x")
        ttk.Button(ff, text="Flip motor direction", command=self._flipdir).pack(side="left", expand=True, fill="x")
        ttk.Button(ff, text="Reset run timer", command=lambda: self._send("TRESET")).pack(side="left", expand=True, fill="x")
        ttk.Separator(s).grid(row=8, column=0, columnspan=2, sticky="ew", pady=6)
        ttk.Label(s, text="Parameter").grid(row=9, column=0, sticky="w")
        self.p_key = ttk.Combobox(s, width=9, values=["fmax", "kp", "ki", "vhold", "vload", "accel", "travel",
                                                       "brkdrop", "brkmin", "reff", "dirinv", "stream"])
        self.p_key.grid(row=9, column=1, sticky="w")
        self.p_val = self._entry(s, "Value", "", 10)
        pf = ttk.Frame(s)
        pf.grid(row=11, column=0, columnspan=2, sticky="ew")
        ttk.Button(pf, text="Set", command=self._set_param).pack(side="left", expand=True, fill="x")
        ttk.Button(pf, text="Get all", command=lambda: self._send("GET")).pack(side="left", expand=True, fill="x")
        ttk.Button(pf, text="Save to EEPROM", command=lambda: self._send("SAVE")).pack(side="left", expand=True, fill="x")
        ttk.Separator(s).grid(row=12, column=0, columnspan=2, sticky="ew", pady=6)
        bm = ttk.Frame(s)
        bm.grid(row=13, column=0, columnspan=2, sticky="ew")
        ttk.Button(bm, text="Bench mode (no load cell)…", command=self._bench_on).pack(side="left", expand=True, fill="x")
        ttk.Button(bm, text="Exit bench mode", command=lambda: self._send("NOCELL 0")).pack(side="left", expand=True, fill="x")
        assert nb.index("end") == len(TAB_HELP), "TAB_HELP must have one entry per tab"
        TabTooltip(nb, TAB_HELP)
        ttk.Separator(s).grid(row=14, column=0, columnspan=2, sticky="ew", pady=6)
        self.rope_dia = self._entry(s, "Dyneema diameter (mm)", "0.8", 15)
        self.rope_info = ttk.Label(s, foreground="#666")
        self.rope_info.grid(row=16, column=0, columnspan=2, sticky="w")
        self.rope_dia.trace_add("write", lambda *_: self._update_rope_info())
        self._update_rope_info()
        ttk.Button(s, text="Set rope size (reff) and save", command=self._set_rope).grid(
            row=17, column=0, columnspan=2, sticky="ew")

        # --- logging
        lg = ttk.LabelFrame(left, text="Logging", padding=4)
        lg.pack(fill="x", pady=4)
        ttk.Entry(lg, textvariable=self.out_dir, width=34).grid(row=0, column=0, sticky="ew")
        ttk.Button(lg, text="…", width=3, command=self._browse).grid(row=0, column=1)
        self.tag_var = tk.StringVar(value="")
        th = ttk.Frame(lg)
        th.grid(row=1, column=0, columnspan=2, sticky="w")
        ttk.Label(th, text="Sample tag").pack(anchor="w")
        ttk.Label(th, text="Run ID - termination - spec - material - dyneema\ne.g. 001-screw-uni-PLA-08R",
                  foreground="#666", font=("Segoe UI", 8)).pack(anchor="w")
        ttk.Entry(lg, textvariable=self.tag_var, width=34).grid(row=2, column=0, columnspan=2, sticky="ew")
        self.rec_btn = ttk.Button(lg, text="Start recording", command=self._toggle_rec)
        self.rec_btn.grid(row=3, column=0, columnspan=2, sticky="ew", pady=2)
        ttk.Checkbutton(lg, text="Auto-start recording when a test starts", variable=self.auto_rec).grid(row=4, column=0, columnspan=2, sticky="w")

        # --- console
        con = ttk.LabelFrame(left, text="Console", padding=4)
        con.pack(fill="both", expand=True)
        self.console = tk.Text(con, height=12, width=46, font=("Consolas", 9), state="disabled", wrap="word")
        self.console.pack(fill="both", expand=True)
        self.console.tag_configure("err", foreground="#c62828")
        self.console.tag_configure("ev", foreground="#1565c0")
        self.cmd_var = tk.StringVar()
        e = ttk.Entry(con, textvariable=self.cmd_var)
        e.pack(fill="x")
        e.bind("<Return>", lambda _e: (self._send(self.cmd_var.get()), self.cmd_var.set("")))

    def _build_plot(self, right: ttk.Frame) -> None:
        bar = ttk.Frame(right)
        bar.pack(fill="x")
        ttk.Label(bar, text="Window").pack(side="left")
        self.win_var = tk.StringVar(value="10 min")
        ttk.Combobox(bar, textvariable=self.win_var, width=8, state="readonly",
                     values=["1 min", "10 min", "60 min", "All"]).pack(side="left", padx=4)
        ttk.Label(bar, text="View").pack(side="left")
        self.view_var = tk.StringVar(value="vs time")
        ttk.Combobox(bar, textvariable=self.view_var, width=16, state="readonly",
                     values=["vs time", "force vs position"]).pack(side="left", padx=4)
        self.pause_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="Freeze", variable=self.pause_var).pack(side="left", padx=6)
        ttk.Button(bar, text="Clear plot", command=self._clear_plot).pack(side="left")

        self.fig = Figure(figsize=(8, 6), dpi=100, layout="constrained")
        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self._make_axes("vs time")

    def _make_axes(self, view: str) -> None:
        self._view_mode = view
        self.fig.clear()
        if view == "vs time":
            self.ax_f = self.fig.add_subplot(211)
            self.ax_p = self.fig.add_subplot(212, sharex=self.ax_f)
            self.ax_p.set_ylabel("line travel (mm)")
            self.ax_p.set_xlabel("time (s)")
            self.axes = (self.ax_f, self.ax_p)
        else:
            self.ax_f = self.fig.add_subplot(111)
            self.ax_f.set_xlabel("line travel at drum (mm)")
            self.ax_p = None
            self.axes = (self.ax_f,)
        self.ln_f, = self.ax_f.plot([], [], lw=1.0, color="#1f77b4", label="force")
        self.ln_sp, = self.ax_f.plot([], [], lw=0.8, color="#ff7f0e", ls="--", label="setpoint")
        self.ln_p = self.ax_p.plot([], [], lw=1.0, color="#2ca02c")[0] if self.ax_p else None
        self.ax_f.set_ylabel("force (N)")
        self.ax_f.legend(loc="upper left", fontsize=8)
        for ax in self.axes:
            ax.grid(True, alpha=0.3)

    # ---------------------------------------------------------------- actions
    def _log(self, text: str, tag: str = "") -> None:
        self.console.configure(state="normal")
        self.console.insert("end", time.strftime("%H:%M:%S ") + text + "\n", tag)
        if int(self.console.index("end-1c").split(".")[0]) > 2000:
            self.console.delete("1.0", "500.0")
        self.console.see("end")
        self.console.configure(state="disabled")

    def _send(self, text: str) -> bool:
        text = text.strip()
        if not text:
            return False
        if not self.link.send(text):
            self._log(f"not connected — '{text}' not sent", "err")
            return False
        return True

    def _num(self, var: tk.StringVar, name: str) -> float | None:
        try:
            return float(var.get())
        except ValueError:
            messagebox.showerror("Input", f"{name}: not a number")
            return None

    def _refresh_ports(self) -> None:
        ports = [p.device for p in list_ports.comports()]
        self.port_cb["values"] = ports + [SIM_PORT]
        if not self.port_var.get() and ports:
            self.port_var.set(ports[0])

    def _toggle_connect(self) -> None:
        if self.link.want:
            self.link.disconnect()
            self.conn_btn.configure(text="Connect")
        else:
            self._connect()

    @staticmethod
    def _set_ind(dot: tk.Label, ok: bool) -> None:
        dot.configure(fg="#2e7d32" if ok else "#c62828")

    def _make_ind(self, parent: ttk.Frame, name: str) -> tk.Label:
        """Status light: a coloured dot followed by a plain label. Returns the dot."""
        f = ttk.Frame(parent)
        f.pack(side="right", padx=(0, 14))
        dot = tk.Label(f, text="●", font=("Segoe UI", 14))
        dot.pack(side="left")
        ttk.Label(f, text=name, font=("Segoe UI", 11)).pack(side="left", padx=(2, 0))
        self._set_ind(dot, False)
        return dot

    def _connect(self) -> None:
        port = self.port_var.get().split(" ")[0]
        if not port:
            return
        self._set_ind(self.tare_ind, False)
        self._set_ind(self.zero_ind, False)
        self.link.connect(port)
        self.conn_btn.configure(text="Disconnect")

    def _motor_off(self) -> None:
        if self.last and abs(self.last.force) > 20 and not messagebox.askyesno(
                "Motor OFF", f"Rope is loaded ({self.last.force:.0f} N).\nThe gearbox will back-drive and "
                             "dump the load uncontrolled.\nUse 'Loosen' to unload instead.\n\nDe-energise anyway?"):
            return
        self._send("OFF")

    def _bench_on(self) -> None:
        if messagebox.askyesno(
                "Bench mode", "Bench mode runs the motor with NO force sensing and NO overload protection.\n"
                              "Only MOVE is allowed. Detach the rope (or leave it slack and free).\n\n"
                              "Enter bench mode?"):
            self._send("NOCELL 1")

    def _maybe_autorec(self, test: str) -> None:
        if self.auto_rec.get() and not self.logger.active:
            self._start_rec(test)

    def _start_hold(self) -> None:
        sp, rate, dur = self._num(self.h_sp, "setpoint"), self._num(self.h_rate, "rate"), self._num(self.h_dur, "duration")
        if None in (sp, rate, dur):
            return
        if self._send(f"HOLD {sp:g} {rate:g}"):
            self._maybe_autorec("hold")
            self.hold_deadline = time.time() + dur * 60 if dur and dur > 0 else None
            if self.logger.active:
                self.logger.event(time.time(), "UI", f"hold {sp:g} N, {rate:g} N/s, {dur:g} min")

    def _start_step(self, sign: int) -> None:
        amt, rate = self._num(self.st_amt, "amount"), self._num(self.st_rate, "rate")
        if amt is None or rate is None:
            return
        if self._send(f"INCR {sign * abs(amt):g} {rate:g}"):
            self._maybe_autorec("step")

    def _start_ramp(self) -> None:
        v = self._num(self.r_rate, "rate")
        if v is not None and self._send(f"RAMP {v:g}"):
            self._maybe_autorec("ramp")

    def _start_rampf(self) -> None:
        v = self._num(self.rf_rate, "rate")
        if v is not None and self._send(f"RAMPF {v:g}"):
            self._maybe_autorec("rampf")

    def _start_cycle(self) -> None:
        vals = [self._num(v, n) for v, n in ((self.c_lo, "low"), (self.c_hi, "high"), (self.c_rate, "rate"),
                                             (self.c_n, "cycles"), (self.c_dwell, "dwell"))]
        if None in vals:
            return
        lo, hi, rate, n, dwell = vals
        if self._send(f"CYCLE {lo:g} {hi:g} {rate:g} {int(n)} {dwell:g}"):
            self._maybe_autorec("cycle")

    def _move(self, sign: int) -> None:
        d, v = self._num(self.m_dist, "distance"), self._num(self.m_speed, "speed")
        if d is not None and v is not None:
            self._send(f"MOVE {sign * abs(d):g} {v:g}")

    def _tare(self) -> None:
        if messagebox.askyesno("Tare", "Tare sets the current reading as 0 N and stores it.\n"
                                       "Is the rope completely slack / unloaded?"):
            self._send("TARE")

    def _cal(self) -> None:
        n = self._num(self.cal_n, "known load")
        if n is not None and messagebox.askyesno("Calibrate", f"Is exactly {n:g} N applied to the load cell now?"):
            self._send(f"CAL {n:g}")

    def _flipcal(self) -> None:
        if messagebox.askyesno("Flip force sign", "Reverse the sign of the force reading and store it?\n"
                                                  "Use this if tightening the rope reads negative."):
            self._send("FLIPCAL")

    def _flipdir(self) -> None:
        cur = self.params.get("dirinv")
        if cur is None:
            messagebox.showerror("Flip motor direction", "Current direction setting unknown — connect, or press Get all.")
            return
        try:
            new = 0 if int(float(cur)) else 1
        except ValueError:
            messagebox.showerror("Flip motor direction", f"Unexpected dirinv value '{cur}'.")
            return
        if messagebox.askyesno("Flip motor direction", "Reverse which way the motor turns to tighten, and store it?\n"
                                                       "Use this if Tighten / Add force loosens the rope.\n"
                                                       "Motor must be stopped."):
            if self._send(f"SET dirinv {new}"):
                self._send("SAVE")
                self._send("GET")

    def _update_rope_info(self) -> None:
        try:
            r = reff_for_rope(float(self.rope_dia.get()))
            txt = f"drum r {DRUM_RADIUS_MM:.4f} mm → reff {r:.4f} mm"
        except ValueError:
            txt = f"drum r {DRUM_RADIUS_MM:.4f} mm → reff ?"
        cur = self.params.get("reff")
        self.rope_info.configure(text=txt + (f"  (rig now: {cur})" if cur is not None else ""))

    def _set_rope(self) -> None:
        d = self._num(self.rope_dia, "Dyneema diameter")
        if d is None:
            return
        try:
            r = reff_for_rope(d)
        except ValueError as e:
            messagebox.showerror("Rope size", str(e))
            return
        if self.last is not None and self.last.mode != "IDLE":
            messagebox.showerror("Rope size", f"The rig is in {self.last.mode}. Stop it first — reff can only change while idle.")
            return
        if messagebox.askyesno("Rope size", f"Set reff = {r:.4f} mm\n"
                                            f"(drum r {DRUM_RADIUS_MM:.4f} + {d:g} / 2)\n"
                                            "and save it to the board?"):
            if self._send(f"SET reff {r:.4f}"):
                self._send("SAVE")
                self._send("GET")

    def _set_param(self) -> None:
        k, v = self.p_key.get().strip(), self.p_val.get().strip()
        if k and v:
            self._send(f"SET {k} {v}")

    def _browse(self) -> None:
        d = filedialog.askdirectory(initialdir=self.out_dir.get())
        if d:
            self.out_dir.set(d)

    def _toggle_rec(self) -> None:
        if self.logger.active:
            self.logger.stop()
            self._log(f"recording stopped ({self.logger.rows} rows)")
        else:
            self._start_rec("")

    def _start_rec(self, test: str) -> None:
        tag = "_".join(x for x in (self.tag_var.get().strip().replace(" ", "_"), test) if x)
        meta = {"port": self.port_var.get(), "tag": self.tag_var.get(), "test": test,
                **{f"param.{k}": v for k, v in self.params.items()}}
        try:
            path = self.logger.start(Path(self.out_dir.get()), tag, meta)
        except OSError as e:
            messagebox.showerror("Logging", f"Cannot open log file:\n{e}")
            return
        self._log(f"recording → {path}")

    def _clear_plot(self) -> None:
        self.data.clear()
        self.t0 = time.time()

    def _on_close(self) -> None:
        running = self.last is not None and self.last.mode in TEST_MODES and self.link.connected
        if running and not messagebox.askyesno(
                "Quit", f"A {self.last.mode} test is running on the rig.\nIt will keep running without logging.\n\nQuit anyway?"):
            return
        self.logger.stop()
        self.link.shutdown()
        self.root.after(300, self.root.destroy)

    # ---------------------------------------------------------------- periodic
    def _poll(self) -> None:
        try:
            for _ in range(5000):
                kind, t, payload = self.inbox.get_nowait()
                self._dispatch(kind, t, payload)
        except queue.Empty:
            pass
        now = time.time()
        if self.hold_deadline is not None:
            if self.last is None or self.last.mode != "HOLD":
                if self.last is not None and self.last.mode == "IDLE":
                    self.hold_deadline = None
                    self.hold_lbl.configure(text="")
            else:
                rem = self.hold_deadline - now
                if rem <= 0:
                    if self._send("STOP"):
                        self._log("hold duration elapsed → STOP", "ev")
                        self.logger.event(now, "UI", "hold duration elapsed, STOP sent")
                        self.hold_deadline = None
                else:
                    self.hold_lbl.configure(text=f"hold ends in {int(rem // 60)}:{int(rem % 60):02d}")
        mon = time.monotonic()
        if mon - self.rate_t >= 2.0:
            self.rate_hz = self.rate_n / (mon - self.rate_t)
            self.rate_t, self.rate_n = mon, 0
        self.stats_lbl.configure(text=f"{self.rate_hz:4.1f} Hz | bad lines {self.link.bad_lines} | "
                                      f"missed samples {self.link.seq_gaps}")
        if self.logger.active:
            self.rec_lbl.configure(text=f"● REC {self.logger.path.name}  {self.logger.rows} rows", foreground="#c62828")
            self.rec_btn.configure(text="Stop recording")
        else:
            self.rec_lbl.configure(text="not recording", foreground="#666")
            self.rec_btn.configure(text="Start recording")
        self.root.after(100, self._poll)

    def _dispatch(self, kind: str, t: float, payload) -> None:
        if kind == "sample":
            s: Sample = payload
            self.last = s
            self.rate_n += 1
            self.data.add(t - self.t0, s.force, s.pos, s.setpoint if s.mode in ("HOLD", "RAMPF", "CYCLE", "INCR") else np.nan)
            self.f_lbl.configure(text=f"{s.force:8.2f} N")
            self.p_lbl.configure(text=f"{s.pos:9.4f} mm")
            self.mode_lbl.configure(text=f"mode: {s.mode}")
            if s.fault != "NONE":
                self.fault_lbl.configure(text=f" FAULT: {s.fault} ", bg="#c62828")
            else:
                self.fault_lbl.configure(text="", bg=self.root.cget("bg"))
        elif kind == "status":
            self.link_lbl.configure(text=payload)
            self._log(f"link: {payload}")
        elif kind == "event":
            name = payload[0] if payload else "?"
            self._log("EVENT " + ",".join(payload),
                      "err" if name in ("FAULT", "BREAK", "BOOT", "NORESUME", "REBOOT_DETECTED") else "ev")
            if name == "TARED":
                self._set_ind(self.tare_ind, True)
            elif name in ("BOOT", "REBOOT_DETECTED"):   # position counter restarts on reboot
                self._set_ind(self.zero_ind, False)
            if name in ("BOOT", "REBOOT_DETECTED") and self.last is not None and self.last.mode in TEST_MODES:
                self._log(f"device rebooted during {self.last.mode}! (HOLD resumes automatically if load was kept)", "err")
        elif kind == "ack":
            self._log("ok " + ",".join(payload))
            if payload and payload[0] == "ZERO":
                loaded = self.last is not None and abs(self.last.force) > UNLOADED_MAX_N
                self._set_ind(self.zero_ind, not loaded)
                if loaded:
                    self._log(f"position zeroed under load ({self.last.force:.1f} N) — slacken the rope "
                              "and press Zero pos again", "err")
        elif kind == "err":
            self._log("ERROR " + ",".join(payload), "err")
        elif kind == "param":
            k, v = payload
            self.params[k] = v
            self._log(f"  {k} = {v}")
            if k == "reff":
                self._update_rope_info()
        elif kind == "sent":
            pass
        elif kind == "log":
            self._log(payload, "err")

    def _redraw(self) -> None:
        try:
            if not self.pause_var.get() and self.data.n:
                self._draw()
        finally:
            self.root.after(300, self._redraw)

    def _draw(self) -> None:
        a = self.data.view()
        t = a[0]
        win = {"1 min": 60, "10 min": 600, "60 min": 3600}.get(self.win_var.get())
        i0 = int(np.searchsorted(t, t[-1] - win)) if win else 0
        t, f, p, sp = a[0, i0:], a[1, i0:], a[2, i0:], a[3, i0:]
        view = self.view_var.get()
        if view != self._view_mode:
            self._make_axes(view)
        if view == "vs time":
            x, (fy, py, spy) = envelope(t, [f, p, sp])
            self.ln_f.set_data(x, fy)
            self.ln_sp.set_data(x, spy)
            self.ln_p.set_data(x, py)
        else:
            step = max(1, len(p) // 6000)
            self.ln_f.set_data(p[::step], f[::step])
            self.ln_sp.set_data([], [])
        for ax in self.axes:
            ax.relim()
            ax.autoscale_view()
        self.canvas.draw_idle()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="connect to a simulated rig")
    ap.add_argument("--sim-drop", type=float, default=0.0, help="sim: simulate an unplug every N seconds")
    args = ap.parse_args()
    root = tk.Tk()
    App(root, args.sim, args.sim_drop)
    root.mainloop()


if __name__ == "__main__":
    main()
