#!/usr/bin/env python3
# pip install pyserial matplotlib numpy
"""
Anemometer UART Monitor
  Tab 1 - Terminal        : raw UART stream + arbitrary write
  Tab 2 - Graph & Override: live telemetry, SM state, LEDs, events, field override
  Tab 3 - Transfer Fn     : piecewise linear calibration curve (3 reference points)
"""

import re
import queue
import time
import threading
from collections import deque

import tkinter as tk
from tkinter import ttk, scrolledtext

try:
    import serial
    import serial.tools.list_ports
    SERIAL_OK = True
except ImportError:
    SERIAL_OK = False

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
    import numpy as np
    MPL_OK = True
except ImportError:
    MPL_OK = False


# ── Constants ────────────────────────────────────────────────────────────────

MAX_POINTS  = 10_000
STATE_NAMES = ["measuring", "alert", "error"]

DEFAULT_CAL    = {"cal_rpm0": 50.0, "cal_rpm1": 120.0, "cal_rpm2": 205.0}
CAL_REF_SPEEDS = [5.0, 12.0, 22.0]   # must match CAL_SPD0/1/2 in firmware
WIND_ALERT_MS  = 20.0
GUST_LED_MS    = 5000   # how long the gust LED stays lit (ms)

TELEM_RE = re.compile(
    r'\[TELEM\].*?rpm=([\d.eE+\-]+).*?speed=([\d.eE+\-]+).*?pulses=(\d+)'
)
CAL_RE = re.compile(
    r'cal_rpm0=([\d.eE+\-]+).*?cal_rpm1=([\d.eE+\-]+).*?cal_rpm2=([\d.eE+\-]+)'
)
STATS_RE = re.compile(r'\[STATS\]\s+up=(\d+)s\s+free=(\d+)b\s+min=(\d+)b\s+tasks=(\d+)')
TASK_RE  = re.compile(r'\[TELEM\].*?\[TASK\]\s+name=(\S+)\s+cpu=(\d+)%\s+hwm=(\d+)')
EVENT_RE = re.compile(r'\[EVENT\]\s+#\d+\s+(\w+):\s*(.*)')


# ── LED widget ───────────────────────────────────────────────────────────────

class LED:
    """Round indicator using a Unicode circle — no Canvas needed."""

    _OFF = "#555555"

    def __init__(self, parent: ttk.Frame, label: str, on_color: str = "#e74c3c"):
        self._on_color = on_color
        self._frame    = ttk.Frame(parent)
        self._dot      = tk.Label(self._frame, text="●",
                                  font=("TkDefaultFont", 14), foreground=self._OFF)
        self._dot.pack(side=tk.LEFT)
        ttk.Label(self._frame, text=label).pack(side=tk.LEFT, padx=(3, 0))
        self._state = False

    def pack(self, **kw):
        self._frame.pack(**kw)

    def set(self, on: bool):
        if on == self._state:
            return
        self._state = on
        self._dot.config(foreground=self._on_color if on else self._OFF)

    @property
    def is_on(self) -> bool:
        return self._state


# ── Main application ─────────────────────────────────────────────────────────

class App:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Anemometer Monitor")
        self.root.geometry("1000x740")
        self.root.minsize(760, 560)

        self._ser: "serial.Serial | None" = None
        self._reader: "threading.Thread | None" = None
        self._running = False
        self._rx_q: "queue.Queue[str]" = queue.Queue()
        self._t0 = 0.0

        self._ts:     deque = deque(maxlen=MAX_POINTS)
        self._rpm:    deque = deque(maxlen=MAX_POINTS)
        self._speed:  deque = deque(maxlen=MAX_POINTS)
        self._pulses: deque = deque(maxlen=MAX_POINTS)

        self._cal_rpm0 = DEFAULT_CAL["cal_rpm0"]
        self._cal_rpm1 = DEFAULT_CAL["cal_rpm1"]
        self._cal_rpm2 = DEFAULT_CAL["cal_rpm2"]

        self._alert_active = False

        self._stats_uptime   = tk.StringVar(value="---")
        self._stats_free     = tk.StringVar(value="---")
        self._stats_min      = tk.StringVar(value="---")
        self._stats_tasks    = tk.StringVar(value="---")
        self._stats_updated  = tk.StringVar(value="")

        self._task_stats: dict = {}
        self._task_stats_var = tk.StringVar(value="(waiting for stats…)")

        self._build()
        self._poll()

    # ── UI construction ───────────────────────────────────────────────────────

    def _build(self):
        self._build_conn_bar()
        ttk.Separator(self.root, orient=tk.HORIZONTAL).pack(fill=tk.X)

        nb = ttk.Notebook(self.root)
        nb.pack(fill=tk.BOTH, expand=True)

        t1 = ttk.Frame(nb);  nb.add(t1, text="  Terminal  ")
        t2 = ttk.Frame(nb);  nb.add(t2, text="  Graph & Override  ")
        t3 = ttk.Frame(nb);  nb.add(t3, text="  Transfer Function  ")

        self._build_terminal(t1)
        self._build_graph_tab(t2)
        self._build_cal_tab(t3)
        self._refresh_ports()

    # -- connection bar -------------------------------------------------------

    def _build_conn_bar(self):
        bar = ttk.Frame(self.root, padding=(6, 4))
        bar.pack(fill=tk.X)

        ttk.Label(bar, text="Port:").pack(side=tk.LEFT)
        self._port_var = tk.StringVar()
        self._port_cb  = ttk.Combobox(bar, textvariable=self._port_var, width=14)
        self._port_cb.pack(side=tk.LEFT, padx=(2, 10))

        ttk.Label(bar, text="Baud:").pack(side=tk.LEFT)
        self._baud_var = tk.StringVar(value="115200")
        ttk.Entry(bar, textvariable=self._baud_var, width=8).pack(side=tk.LEFT, padx=(2, 10))

        self._conn_btn = ttk.Button(bar, text="Connect", width=11, command=self._toggle)
        self._conn_btn.pack(side=tk.LEFT)
        ttk.Button(bar, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, padx=4)

        self._status_var = tk.StringVar(value="Disconnected")
        self._status_lbl = ttk.Label(bar, textvariable=self._status_var, foreground="#c0392b")
        self._status_lbl.pack(side=tk.LEFT, padx=8)

    # -- terminal tab ---------------------------------------------------------

    def _build_terminal(self, parent):
        self._term = scrolledtext.ScrolledText(
            parent, state=tk.DISABLED, font=("Courier", 9),
            bg="#1e1e1e", fg="#d4d4d4", insertbackground="white",
            wrap=tk.WORD, relief=tk.FLAT,
        )
        self._term.pack(fill=tk.BOTH, expand=True, padx=4, pady=(4, 0))

        ctrl = ttk.Frame(parent)
        ctrl.pack(fill=tk.X, padx=4, pady=2)
        self._autoscroll = tk.BooleanVar(value=True)
        ttk.Checkbutton(ctrl, text="Auto-scroll", variable=self._autoscroll).pack(side=tk.LEFT)
        ttk.Button(ctrl, text="Clear", command=self._clear_term).pack(side=tk.LEFT, padx=6)

        send = ttk.Frame(parent)
        send.pack(fill=tk.X, padx=4, pady=(0, 4))
        self._send_var = tk.StringVar()
        ent = ttk.Entry(send, textvariable=self._send_var)
        ent.pack(side=tk.LEFT, fill=tk.X, expand=True)
        ent.bind("<Return>", lambda _: self._send_raw())
        ttk.Button(send, text="Send", command=self._send_raw).pack(side=tk.LEFT, padx=(4, 0))

    # -- graph & override tab -------------------------------------------------

    def _build_graph_tab(self, parent):
        # Controls row
        ctrl = ttk.Frame(parent, padding=(6, 4))
        ctrl.pack(fill=tk.X)

        ttk.Label(ctrl, text="Window:").pack(side=tk.LEFT)
        self._win_var = tk.StringVar(value="60")
        ttk.Combobox(ctrl, textvariable=self._win_var, width=5,
                     values=["10", "30", "60", "120", "300", "600"]).pack(side=tk.LEFT, padx=(2, 2))
        ttk.Label(ctrl, text="s").pack(side=tk.LEFT, padx=(0, 14))

        self._track_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(ctrl, text="Track live", variable=self._track_var).pack(side=tk.LEFT, padx=(0, 14))

        ttk.Label(ctrl, text="Show:").pack(side=tk.LEFT)
        self._show_rpm   = tk.BooleanVar(value=True)
        self._show_speed = tk.BooleanVar(value=True)
        ttk.Checkbutton(ctrl, text="RPM",       variable=self._show_rpm).pack(side=tk.LEFT)
        ttk.Checkbutton(ctrl, text="Speed m/s", variable=self._show_speed).pack(side=tk.LEFT)

        # Live graph
        if MPL_OK:
            gf = ttk.Frame(parent)
            gf.pack(fill=tk.BOTH, expand=True, padx=4)

            self._fig = Figure(figsize=(7, 2.8), dpi=96, tight_layout=True)
            self._ax  = self._fig.add_subplot(111)
            self._ax.set_xlabel("Time (s)")
            self._ax.set_ylabel("Value")
            self._ax.grid(True, alpha=0.3)
            self._l_rpm,   = self._ax.plot([], [], label="RPM",       color="tab:blue",   lw=1.5, marker="o", markersize=4)
            self._l_speed, = self._ax.plot([], [], label="Speed m/s", color="tab:orange", lw=1.5, marker="o", markersize=4)
            self._ax.axhline(WIND_ALERT_MS, color="tab:red", lw=1.2, linestyle="--",
                             label=f"Alert ({WIND_ALERT_MS} m/s)", alpha=0.7)
            self._ax.legend(loc="upper left", fontsize=8)

            self._canvas = FigureCanvasTkAgg(self._fig, master=gf)
            self._canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

            tb_frame = ttk.Frame(gf)
            tb_frame.pack(fill=tk.X)
            NavigationToolbar2Tk(self._canvas, tb_frame).update()
        else:
            ttk.Label(parent, text="matplotlib not installed — pip install matplotlib numpy",
                      foreground="gray").pack(pady=20)

        ttk.Separator(parent, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=(4, 0))

        # ── Status / LED row ─────────────────────────────────────────────────
        status_row = ttk.Frame(parent, padding=(8, 4))
        status_row.pack(fill=tk.X)

        ttk.Label(status_row, text="SM state:").pack(side=tk.LEFT)
        self._sm_lbl = ttk.Label(status_row, text="---",
                                 font=("TkDefaultFont", 10, "bold"),
                                 foreground="#2980b9")
        self._sm_lbl.pack(side=tk.LEFT, padx=(4, 20))

        self._gust_led  = LED(status_row, "Gust detected",       on_color="#f39c12")
        self._alert_led = LED(status_row, "High Winds detected",  on_color="#e74c3c")
        self._gust_led.pack(side=tk.LEFT, padx=(0, 16))
        self._alert_led.pack(side=tk.LEFT)

        # ── CPU / system stats strip ─────────────────────────────────────────
        stats_row = ttk.Frame(parent, padding=(8, 2))
        stats_row.pack(fill=tk.X)

        def _stat_cell(label, var, unit=""):
            f = ttk.Frame(stats_row)
            f.pack(side=tk.LEFT, padx=(0, 18))
            ttk.Label(f, text=label, font=("TkDefaultFont", 8),
                      foreground="#888").pack(side=tk.LEFT)
            ttk.Label(f, textvariable=var, font=("Courier", 8),
                      foreground="#2980b9").pack(side=tk.LEFT, padx=(3, 0))
            if unit:
                ttk.Label(f, text=unit, font=("TkDefaultFont", 8),
                          foreground="#888").pack(side=tk.LEFT, padx=(1, 0))

        _stat_cell("Uptime:",    self._stats_uptime,  "s")
        _stat_cell("Free heap:", self._stats_free,    "B")
        _stat_cell("Min heap:",  self._stats_min,     "B")
        _stat_cell("Tasks:",     self._stats_tasks)
        ttk.Label(stats_row, textvariable=self._stats_updated,
                  font=("TkDefaultFont", 8), foreground="#aaa").pack(side=tk.LEFT)

        task_row = ttk.Frame(parent, padding=(8, 0))
        task_row.pack(fill=tk.X)
        ttk.Label(task_row, text="Task CPU:", font=("TkDefaultFont", 8),
                  foreground="#888").pack(side=tk.LEFT)
        ttk.Label(task_row, textvariable=self._task_stats_var, font=("Courier", 8),
                  foreground="#2980b9").pack(side=tk.LEFT, padx=(3, 0))

        ttk.Separator(parent, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=(2, 0))

        # ── Override panel ───────────────────────────────────────────────────
        panel = ttk.LabelFrame(parent, text="Live values & field overrides", padding=(8, 4))
        panel.pack(fill=tk.X, padx=6, pady=(2, 2))

        fields_row = ttk.Frame(panel)
        fields_row.pack(fill=tk.X)

        self._ov: dict = {}

        OP_FIELDS = [
            ("RPM",         "rpm",    "float+"),
            ("Speed (m/s)", "speed",  "float+"),
            ("Pulses",      "pulses", "int+"),
        ]
        for col, (lbl, key, typ) in enumerate(OP_FIELDS):
            cell = ttk.Frame(fields_row)
            cell.grid(row=0, column=col, padx=10, pady=2, sticky=tk.W)
            ttk.Label(cell, text=lbl, font=("TkDefaultFont", 9, "bold")).pack(anchor=tk.W)
            live  = tk.StringVar(value="---")
            entry = tk.StringVar()
            self._ov[key] = {"live": live, "entry": entry, "type": typ}
            ttk.Label(cell, textvariable=live, foreground="#7f8c8d",
                      font=("Courier", 9)).pack(anchor=tk.W)
            ttk.Entry(cell, textvariable=entry, width=10).pack(anchor=tk.W, pady=(2, 0))

        CAL_FIELDS = [
            (f"RPM @ {CAL_REF_SPEEDS[0]} m/s", "cal_rpm0", "float+"),
            (f"RPM @ {CAL_REF_SPEEDS[1]} m/s", "cal_rpm1", "float+"),
            (f"RPM @ {CAL_REF_SPEEDS[2]} m/s", "cal_rpm2", "float+"),
        ]
        for i, (lbl, key, typ) in enumerate(CAL_FIELDS):
            cell = ttk.Frame(fields_row)
            cell.grid(row=0, column=len(OP_FIELDS) + i, padx=10, pady=2, sticky=tk.W)
            ttk.Label(cell, text=lbl, font=("TkDefaultFont", 9, "bold")).pack(anchor=tk.W)
            live  = tk.StringVar(value=f"{DEFAULT_CAL[key]}")
            entry = tk.StringVar()
            self._ov[key] = {"live": live, "entry": entry, "type": typ}
            ttk.Label(cell, textvariable=live, foreground="#7f8c8d",
                      font=("Courier", 9)).pack(anchor=tk.W)
            ttk.Entry(cell, textvariable=entry, width=10).pack(anchor=tk.W, pady=(2, 0))

        sc = ttk.Frame(fields_row)
        sc.grid(row=0, column=len(OP_FIELDS) + len(CAL_FIELDS), padx=10, pady=2, sticky=tk.W)
        ttk.Label(sc, text="State", font=("TkDefaultFont", 9, "bold")).pack(anchor=tk.W)
        self._state_live  = tk.StringVar(value="---")
        self._state_entry = tk.StringVar()
        ttk.Label(sc, textvariable=self._state_live, foreground="#7f8c8d",
                  font=("Courier", 9)).pack(anchor=tk.W)
        ttk.Combobox(sc, textvariable=self._state_entry,
                     values=STATE_NAMES, width=13).pack(anchor=tk.W, pady=(2, 0))

        br = ttk.Frame(panel)
        br.pack(fill=tk.X, pady=(6, 0))
        ttk.Button(br, text="Override State", command=self._send_overrides).pack(side=tk.LEFT)
        self._ov_msg = tk.StringVar()
        self._ov_lbl = ttk.Label(br, textvariable=self._ov_msg)
        self._ov_lbl.pack(side=tk.LEFT, padx=10)

        # ── Events log ───────────────────────────────────────────────────────
        ev_frame = ttk.LabelFrame(parent, text="Events", padding=(4, 2))
        ev_frame.pack(fill=tk.X, padx=6, pady=(0, 4))

        self._events = scrolledtext.ScrolledText(
            ev_frame, state=tk.DISABLED, font=("Courier", 8),
            height=4, wrap=tk.WORD, relief=tk.FLAT,
        )
        self._events.pack(fill=tk.X)

    # -- transfer function tab ------------------------------------------------

    def _build_cal_tab(self, parent):
        if not MPL_OK:
            ttk.Label(parent, text="matplotlib + numpy not installed",
                      foreground="gray").pack(pady=20)
            self._cal_canvas = None
            return

        info = ttk.Frame(parent, padding=(8, 4))
        info.pack(fill=tk.X)
        ttk.Label(info,
                  text=f"Piecewise linear calibration — two segments through "
                       f"{CAL_REF_SPEEDS[0]}, {CAL_REF_SPEEDS[1]}, {CAL_REF_SPEEDS[2]} m/s reference points",
                  foreground="#555").pack(side=tk.LEFT)

        self._cal_fig = Figure(figsize=(7, 4.5), dpi=96, tight_layout=True)
        self._cal_ax  = self._cal_fig.add_subplot(111)

        self._cal_canvas = FigureCanvasTkAgg(self._cal_fig, master=parent)
        self._cal_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        self._redraw_cal()

    # ── Serial ────────────────────────────────────────────────────────────────

    def _refresh_ports(self):
        if not SERIAL_OK:
            self._port_cb["values"] = ["(install pyserial)"]
            return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self._port_cb["values"] = ports
        if ports and not self._port_var.get():
            self._port_var.set(ports[0])

    def _toggle(self):
        (self._disconnect if self._running else self._connect)()

    def _connect(self):
        if not SERIAL_OK:
            self._tlog("[GUI] pyserial not installed\n")
            return
        try:
            baud = int(self._baud_var.get())
        except ValueError:
            baud = 115200
        try:
            self._ser = serial.Serial(self._port_var.get(), baud, timeout=0.1)
        except Exception as ex:
            self._tlog(f"[ERROR] {ex}\n")
            return
        self._running = True
        self._t0 = time.monotonic()
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        self._conn_btn.config(text="Disconnect")
        self._status_var.set(f"Connected  {self._port_var.get()}  {baud}")
        self._status_lbl.config(foreground="#27ae60")
        self._tlog(f"[GUI] Connected — {self._port_var.get()} @ {baud}\n")
        self._log_event(f"Connected — {self._port_var.get()} @ {baud}")

    def _disconnect(self):
        self._running = False
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        self._conn_btn.config(text="Connect")
        self._status_var.set("Disconnected")
        self._status_lbl.config(foreground="#c0392b")
        self._tlog("[GUI] Disconnected\n")
        self._log_event("Disconnected")

    def _read_loop(self):
        buf = b""
        while self._running:
            try:
                chunk = self._ser.read(256)
            except Exception:
                self._rx_q.put("\x00DISC\x00")
                return
            if chunk:
                buf += chunk
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    self._rx_q.put(raw.decode("utf-8", errors="replace").rstrip())

    # ── Queue drain ───────────────────────────────────────────────────────────

    def _poll(self):
        try:
            while True:
                line = self._rx_q.get_nowait()
                if line == "\x00DISC\x00":
                    self._disconnect()
                else:
                    self._handle(line)
        except queue.Empty:
            pass
        self.root.after(50, self._poll)

    def _handle(self, line: str):
        self._tlog(line + "\n")

        # Telemetry
        m = TELEM_RE.search(line)
        if m:
            t      = time.monotonic() - self._t0
            rpm    = float(m.group(1))
            speed  = float(m.group(2))
            pulses = int(m.group(3))

            self._ts.append(t)
            self._rpm.append(rpm)
            self._speed.append(speed)
            self._pulses.append(pulses)

            self._ov["rpm"]["live"].set(f"{rpm:.2f}")
            self._ov["speed"]["live"].set(f"{speed:.3f}")
            self._ov["pulses"]["live"].set(str(pulses))

            cm = CAL_RE.search(line)
            if cm:
                cal_rpm0 = float(cm.group(1))
                cal_rpm1 = float(cm.group(2))
                cal_rpm2 = float(cm.group(3))
                cal_changed = (cal_rpm0 != self._cal_rpm0 or
                               cal_rpm1 != self._cal_rpm1 or
                               cal_rpm2 != self._cal_rpm2)
                self._cal_rpm0 = cal_rpm0
                self._cal_rpm1 = cal_rpm1
                self._cal_rpm2 = cal_rpm2
                self._ov["cal_rpm0"]["live"].set(f"{cal_rpm0:.2f}")
                self._ov["cal_rpm1"]["live"].set(f"{cal_rpm1:.2f}")
                self._ov["cal_rpm2"]["live"].set(f"{cal_rpm2:.2f}")
                if cal_changed:
                    self._redraw_cal()

            self._redraw()
            return

        # CPU stats
        sm = STATS_RE.search(line)
        if sm:
            self._stats_uptime.set(sm.group(1))
            self._stats_free.set(sm.group(2))
            self._stats_min.set(sm.group(3))
            self._stats_tasks.set(sm.group(4))
            self._stats_updated.set(f"(updated {time.strftime('%H:%M:%S')})")
            return

        # Per-task CPU stats
        tm = TASK_RE.search(line)
        if tm:
            name = tm.group(1)
            self._task_stats[name] = {"cpu": int(tm.group(2)), "hwm": int(tm.group(3))}
            non_idle = sorted(k for k in self._task_stats if not k.startswith("IDLE"))
            idle     = sorted(k for k in self._task_stats if k.startswith("IDLE"))
            parts = [f"{k}:{self._task_stats[k]['cpu']}%" for k in non_idle + idle]
            self._task_stats_var.set("  ".join(parts))
            return

        # Structured event log
        em = EVENT_RE.search(line)
        if em:
            self._handle_event(em.group(1), em.group(2).strip())

    def _handle_event(self, etype: str, detail: str):
        if etype == "STATE_CHANGE":
            parts = detail.split(" -> ", 1)
            self._set_sm(parts[1] if len(parts) == 2 else detail)

        elif etype == "STATE_INJECTED":
            self._set_sm(detail)

        elif etype == "GUST_DETECTED":
            m = re.search(r'peak=([\d.]+)', detail)
            peak = float(m.group(1)) if m else 0.0
            self._gust_led.set(True)
            self.root.after(GUST_LED_MS, lambda: self._gust_led.set(False))
            self._log_event(f"Gust detected — {detail}")

        elif etype == "WIND_ALERT":
            self._log_event(f"Wind alert — {detail}")

        elif etype == "WIND_CLEAR":
            self._log_event(f"Wind clear — {detail}")

        elif etype == "POST_COMPLETE":
            self._log_event("POST passed — system ready")

        elif etype == "INVALID_CMD":
            self._log_event(f"Invalid command: '{detail}'")

        elif etype in ("SYSTEM_INIT", "POST_STARTED", "CAL_LOADED",
                       "CAL_DEFAULTS", "CAL_UPDATED", "CAL_SAVED"):
            self._log_event(f"{etype}: {detail}")

    def _set_sm(self, name: str):
        prev = self._sm_lbl.cget("text")
        self._sm_lbl.config(text=name)
        self._state_live.set(name)

        is_alert = (name == "ALERT")
        self._alert_led.set(is_alert)

        if is_alert and not self._alert_active:
            self._log_event("ALERT — high winds detected")
        elif not is_alert and self._alert_active:
            self._log_event(f"ALERT cleared — returning to {name}")
        elif prev != name:
            self._log_event(f"State: {prev} → {name}")

        self._alert_active = is_alert

    # ── Live graph ────────────────────────────────────────────────────────────

    def _redraw(self):
        if not MPL_OK or not self._ts:
            return

        ts     = list(self._ts)
        rpms   = list(self._rpm)
        speeds = list(self._speed)

        try:
            win = float(self._win_var.get())
        except ValueError:
            win = 60.0

        self._l_rpm.set_visible(self._show_rpm.get())
        self._l_speed.set_visible(self._show_speed.get())
        self._l_rpm.set_data(ts, rpms)
        self._l_speed.set_data(ts, speeds)

        if self._track_var.get():
            t_end = ts[-1]
            self._ax.set_xlim(t_end - win, t_end)
            self._ax.relim()
            self._ax.autoscale_view(scalex=False, scaley=True)

        self._canvas.draw_idle()

    # ── Transfer function graph ───────────────────────────────────────────────

    def _redraw_cal(self):
        if not MPL_OK or self._cal_canvas is None:
            return

        r0, r1, r2 = self._cal_rpm0, self._cal_rpm1, self._cal_rpm2
        s0, s1, s2 = CAL_REF_SPEEDS
        ax = self._cal_ax
        ax.clear()

        ax.plot([r0, r1], [s0, s1], color="tab:blue", lw=2)
        ax.plot([r1, r2], [s1, s2], color="tab:blue", lw=2)

        for rpm, speed in [(r0, s0), (r1, s1), (r2, s2)]:
            ax.plot(rpm, speed, "o", color="tab:green", markersize=8, zorder=5)
            ax.annotate(f"{speed} m/s\n({rpm:.0f} RPM)",
                        xy=(rpm, speed),
                        xytext=(rpm + 8, speed - 1.5),
                        fontsize=8, color="tab:green",
                        arrowprops=dict(arrowstyle="-", color="tab:green", lw=0.8))

        ax.set_xlabel("RPM")
        ax.set_ylabel("Wind speed (m/s)")
        ax.set_title(f"Piecewise linear cal: "
                     f"{s0} m/s@{r0:.0f} RPM  ·  {s1} m/s@{r1:.0f} RPM  ·  {s2} m/s@{r2:.0f} RPM")
        ax.set_xlim(0, max(r2 * 1.15, 50))
        ax.set_ylim(0, max(s2 * 1.15, 30))
        ax.grid(True, alpha=0.3)

        self._cal_canvas.draw_idle()

    # ── Overrides ─────────────────────────────────────────────────────────────

    def _send_overrides(self):
        sent, errors = [], []

        for key, meta in self._ov.items():
            raw = meta["entry"].get().strip()
            if not raw:
                continue
            typ = meta["type"]
            try:
                if typ == "float+":
                    v = float(raw)
                    if v < 0:
                        raise ValueError
                    sent.append((key, str(v)))
                elif typ == "float":
                    v = float(raw)
                    sent.append((key, str(v)))
                elif typ == "int+":
                    v = int(raw)
                    if v < 0:
                        raise ValueError
                    sent.append((key, str(v)))
                meta["entry"].set("")
            except ValueError:
                label  = "number" if "float" in typ else "integer"
                suffix = " >= 0" if "+" in typ else ""
                errors.append(f"{key}: expected {label}{suffix}")

        raw_state = self._state_entry.get().strip().lower()
        if raw_state:
            if raw_state in STATE_NAMES:
                sent.append(("state", raw_state))
                self._state_entry.set("")
            else:
                errors.append(f"state: must be one of {STATE_NAMES}")

        for field, val in sent:
            msg = f"{field}:{val}"
            self._write(msg + "\n")
            self._tlog(f"[TX] {msg}\n")

        if errors:
            self._ov_msg.set("Error: " + "  |  ".join(errors))
            self._ov_lbl.config(foreground="#c0392b")
        elif sent:
            self._ov_msg.set(f"Sent {len(sent)} field(s)")
            self._ov_lbl.config(foreground="#27ae60")
        else:
            self._ov_msg.set("All fields empty — nothing sent")
            self._ov_lbl.config(foreground="#7f8c8d")

        self.root.after(3000, lambda: self._ov_msg.set(""))

    # ── Write ─────────────────────────────────────────────────────────────────

    def _write(self, data: str):
        if self._ser and self._ser.is_open:
            try:
                self._ser.write(data.encode())
            except Exception as ex:
                self._tlog(f"[ERROR] write failed: {ex}\n")
        else:
            self._tlog("[ERROR] not connected\n")

    def _send_raw(self):
        msg = self._send_var.get().strip()
        if not msg:
            return
        self._write(msg + "\n")
        self._tlog(f"[TX] {msg}\n")
        self._send_var.set("")

    # ── Terminal & events log ─────────────────────────────────────────────────

    def _tlog(self, text: str):
        self._term.config(state=tk.NORMAL)
        self._term.insert(tk.END, text)
        if self._autoscroll.get():
            self._term.see(tk.END)
        self._term.config(state=tk.DISABLED)

    def _clear_term(self):
        self._term.config(state=tk.NORMAL)
        self._term.delete("1.0", tk.END)
        self._term.config(state=tk.DISABLED)

    def _log_event(self, text: str):
        ts = time.strftime("%H:%M:%S")
        self._events.config(state=tk.NORMAL)
        self._events.insert(tk.END, f"[{ts}]  {text}\n")
        self._events.see(tk.END)
        self._events.config(state=tk.DISABLED)

    # ── Cleanup ───────────────────────────────────────────────────────────────

    def on_close(self):
        self._disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    app = App(root)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
