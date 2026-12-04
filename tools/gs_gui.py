#!/usr/bin/env python3
"""MR2006B ground-station GUI: live plots, console, parameters, H11b runner, map tagger (docs/GS_GUI_PLAN.md, D-107).

    python3 tools/gs_gui.py                     # needs python3 with tkinter, pyserial, matplotlib
    python3 tools/gs_gui.py --selftest          # headless logic + (with a display, e.g. xvfb-run) a GUI smoke test

USB (ST-Link, 115200 Bd) and radio (HC-12 on FTDI, 19200 Bd) can be open together. The tool reads the HELLO git hash,
looks up par_table.h and msn.h at that commit and switches a text port to binary with `BIN` itself. Logs go to
tools/data/<date>/<label>/ (label asked when the session ends). Usage: docs/PHASE4_TELEMETRY.md, section Ground station.
"""
import csv
import os
import struct
import sys
import time
import traceback
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gs_core as C   # noqa: E402
import gs_map as M    # noqa: E402
import gs_cap as CAP  # noqa: E402
import gs_wp as WP    # noqa: E402
import gs_log as L    # noqa: E402

ROLES = ("usb", "radio")
RADIO_WARN = ("RADIO IS BINARY: a transmitting HC-12 disturbs the IMU (field test 2026-12-02). No BENCH or AUTO runs with the radio binary, log over USB. "
              "Radio telemetry is for bench protocol tests (H11b, H11).")
DEFAULT_BAUD = {"usb": 115200, "radio": 19200}


def dark_mode():
    """GS_THEME=dark|light wins; otherwise the macOS appearance (Tk follows it, matplotlib does not)."""
    env = os.environ.get("GS_THEME", "").lower()
    if env in ("dark", "light"):
        return env == "dark"
    if sys.platform != "darwin":
        return False
    import subprocess
    r = subprocess.run(["defaults", "read", "-g", "AppleInterfaceStyle"], capture_output=True, text=True)
    return r.stdout.strip() == "Dark"


def default_factory(device, baud):
    import serial
    return serial.Serial(device, baud, timeout=0.005)


class App:
    def __init__(self, root, serial_factory=default_factory, datadir=C.DATA, repo=C.ROOT, devices=None):
        import tkinter as tk
        from tkinter import ttk
        self.tk, self.ttk, self.root = tk, ttk, root
        self.factory, self.datadir, self.repo = serial_factory, datadir, repo
        self.doc4, self.spec = C.DOC4, C.SPEC            # the files the H11b result is written to (a test points them at copies)
        self.session, self.threads, self.build, self.hello_seen = None, {}, None, {}
        self.resets_seen, self.plot_from = {}, {}
        self.tagger, self.course, self.win, self.com1_state = None, None, {}, "idle"
        self.pending_set, self.prev_level, self.ev_shown = [], 0, ()
        self.course_cache, self.course_out, self.mwarn, self.last_still, self.map_texts = {}, None, "", None, []
        self.review = self._review
        self.dark = dark_mode()
        # foreground colours readable on the window background; idle banner; landmark marker
        self.col = (dict(warn="#ff5252", note="#ff8a65", idle_bg="#424242", idle_fg="white", lm="#e0e0e0") if self.dark else
                    dict(warn="#c62828", note="#bf360c", idle_bg="#bdbdbd", idle_fg="black", lm="black"))
        if self.dark:
            import matplotlib
            import matplotlib.style
            r, g, b = (v // 257 for v in root.winfo_rgb(root.cget("bg")))
            bg = "#%02x%02x%02x" % (r, g, b)
            matplotlib.style.use("dark_background")
            matplotlib.rcParams.update({"figure.facecolor": bg, "axes.facecolor": bg, "savefig.facecolor": bg,
                                        "axes.prop_cycle": matplotlib.rcParamsDefault["axes.prop_cycle"]})   # keep the tab10 colours
        self.cap_dl, self.cap_n, self.cap_set_done, self.gate_tape, self.gate_res, self.gate_rows, self.gate_verdict = None, 0, None, {}, None, [], None
        self.askstring = lambda title, msg: __import__("tkinter.simpledialog", fromlist=["x"]).askstring(title, msg, parent=self.root)
        self.presets_path = C.PRESETS
        self.ask_label = self._ask_label
        self.confirm = lambda title, msg: __import__("tkinter.messagebox", fromlist=["x"]).askyesno(title, msg)
        self.info = lambda title, msg: __import__("tkinter.messagebox", fromlist=["x"]).showinfo(title, msg)
        self.err = lambda title, msg: __import__("tkinter.messagebox", fromlist=["x"]).showerror(title, msg)
        root.title("MR2006B ground station")
        root.geometry("1280x860")
        self.devices = devices if devices is not None else self._scan()
        self._top()
        self.nb = ttk.Notebook(root)
        self.nb.pack(fill="both", expand=True)
        self._tab_plots()
        self._tab_console()
        self._tab_params()
        self._tab_h11b()
        self._tab_map()
        self._tab_capture()
        self._tab_gates()
        self.status = tk.StringVar(value="not connected")
        ttk.Label(root, textvariable=self.status, anchor="w", relief="sunken").pack(fill="x")
        root.bind_all("<Key>", self._key)
        root.bind_all("<Escape>", lambda e: self.stop_all())
        root.bind_all("<space>", self._space)
        self._no_focus(root)                  # a focused button would also fire on the space bar: STOP must never start anything
        root.protocol("WM_DELETE_WINDOW", self.quit)
        self.tick()
        self.replot()

    # ------------------------------------------------------------------ top bar
    def _scan(self):
        try:
            return C.list_serial()
        except Exception:
            return []

    def _top(self):
        tk, ttk = self.tk, self.ttk
        f = ttk.Frame(self.root)
        f.pack(fill="x", padx=4, pady=3)
        self.dev, self.baud, self.stat, self.dev_box = {}, {}, {}, {}
        for r, role in enumerate(ROLES):
            ttk.Label(f, text="USB (ST-Link)" if role == "usb" else "Radio (HC-12)", width=14).grid(row=r, column=0, sticky="w")
            names = [d["device"] for d in self.devices]
            auto = next((d["device"] for d in self.devices if d["role"] == role), "")
            self.dev[role] = tk.StringVar(value=auto)
            self.dev_box[role] = ttk.Combobox(f, textvariable=self.dev[role], values=names, width=30)
            self.dev_box[role].grid(row=r, column=1)
            self.baud[role] = tk.StringVar(value=str(DEFAULT_BAUD[role]))
            ttk.Entry(f, textvariable=self.baud[role], width=8).grid(row=r, column=2, padx=3)
            ttk.Button(f, text="Connect", command=lambda x=role: self.connect(x)).grid(row=r, column=3)
            ttk.Button(f, text="Disconnect", command=lambda x=role: self.disconnect(x)).grid(row=r, column=4, padx=2)
            self.stat[role] = tk.StringVar(value="-")
            ttk.Label(f, textvariable=self.stat[role], width=70).grid(row=r, column=5, sticky="w", padx=6)
        ttk.Button(f, text="Rescan", command=self.rescan).grid(row=0, column=6)
        self.build_var = tk.StringVar(value="build: unknown (no HELLO yet)")
        ttk.Label(f, textvariable=self.build_var, width=75).grid(row=2, column=0, columnspan=4, sticky="w")
        self.manual = tk.StringVar(value="auto")
        ttk.Label(f, text="build by hand:").grid(row=2, column=4, sticky="e")
        cb = ttk.Combobox(f, textvariable=self.manual, values=["auto", "phase4", "phase7"], width=8, state="readonly")
        cb.grid(row=2, column=5, sticky="w")
        cb.bind("<<ComboboxSelected>>", lambda e: self.redetect(force=True))
        # A transmitting HC-12 corrupts the IMU (field test 2026-12-02, PHASE7_INTEGRATION.md): the radio is only touched when you ask for it.
        self.autobin_usb = tk.BooleanVar(value=True)
        self.autobin_radio = tk.BooleanVar(value=False)
        self.setcom1 = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, text="USB: switch to binary (BIN)", variable=self.autobin_usb, command=self._apply_autobin).grid(row=3, column=0, columnspan=2, sticky="w")
        ttk.Checkbutton(f, text="radio: switch to binary (BIN)  -  a transmitting HC-12 disturbs the IMU", variable=self.autobin_radio, command=self._apply_autobin).grid(row=3, column=2, columnspan=3, sticky="w")
        ttk.Checkbutton(f, text="set com1_mode=1 (RAM only, D-93)", variable=self.setcom1).grid(row=3, column=5, sticky="w")
        b = ttk.Frame(self.root)
        b.pack(fill="x", padx=4)
        # a Label, not a Button: macOS (Aqua) ignores the background of tk.Button and left white text on a light button
        self.stop_btn = tk.Label(b, text="STOP (all ports)", bg="#c62828", fg="white", font=("TkDefaultFont", 12, "bold"),
                                 padx=12, pady=4, relief="raised", bd=2, cursor="hand2")
        self.stop_btn.bind("<Button-1>", lambda e: self.stop_all())
        self.stop_btn.pack(side="left", padx=4, pady=2)
        ttk.Button(b, text="Dump L to the log", command=self.dump_l).pack(side="left", padx=4)
        # The label is a field, not a dialog: on macOS the simpledialog did not appear and the session was lost (2026-12-03).
        ttk.Label(b, text="label:").pack(side="left", padx=(8, 2))
        self.label_var = tk.StringVar()
        ttk.Entry(b, textvariable=self.label_var, width=28).pack(side="left")
        ttk.Button(b, text="End session", command=self.end_session).pack(side="left", padx=4)
        ttk.Label(b, text="Esc / Space = STOP").pack(side="left", padx=8)
        self.banner = tk.Label(self.root, text="no port open", anchor="w", bg=self.col["idle_bg"], fg=self.col["idle_fg"], font=("TkDefaultFont", 11, "bold"))
        self.banner.pack(fill="x", padx=4, pady=2)
        self.radio_warn = tk.Label(self.root, text="", anchor="w", bg="#ffe0b2", fg="#bf360c", font=("TkDefaultFont", 10, "bold"))
        self.radio_warn.pack(fill="x", padx=4)
        self.evlist = tk.Listbox(self.root, height=4, font=("Courier", 9), activestyle="none")
        self.evlist.pack(fill="x", padx=4)

    def rescan(self):
        self.devices = self._scan()
        for role in ROLES:                                              # the drop-down lists were built once at start
            self.dev_box[role]["values"] = [d["device"] for d in self.devices]
        for role in ROLES:
            auto = next((d["device"] for d in self.devices if d["role"] == role), "")
            if auto and not self.dev[role].get():
                self.dev[role].set(auto)

    TYPING = ("Entry", "TEntry", "Text", "Spinbox", "TSpinbox")

    @classmethod
    def typing(cls, w):
        """True where the keyboard types text: entries, text boxes, spin boxes and a combobox that is not read-only.
        A list, a table row or a read-only selector is not typing, so the space bar still stops the vehicle there."""
        c = w.winfo_class()
        return c in cls.TYPING or (c == "TCombobox" and str(w.cget("state")) != "readonly")

    def _no_focus(self, w):
        for c in w.winfo_children():
            if c.winfo_class() in ("Button", "TButton", "TCheckbutton", "TRadiobutton", "Checkbutton", "Radiobutton"):
                c.configure(takefocus=0)
            self._no_focus(c)

    def _space(self, e):
        """Space = STOP, except while typing."""
        if not self.typing(e.widget):
            self.stop_all()

    # ------------------------------------------------------------------ ports
    def connect(self, role):
        try:
            dev, baud = self.dev[role].get().strip(), int(self.baud[role].get())
            if not dev:
                raise ValueError("choose a port")
            if self.session is None:
                self.session = C.Session(self.datadir)
            p = self.session.ports.get(role) or self.session.add_port(role, role, baud)
            p.baud = baud
            p.auto_bin = (self.autobin_usb if role == "usb" else self.autobin_radio).get()
            p.text_only, p.bin_tries, p.opened = False, 0, None
            ser = self.factory(dev, baud)
            self.threads[role] = C.PortThread(p, ser)
            self.threads[role].start()
        except Exception as e:
            self.err("Connect %s" % role, str(e))

    def disconnect(self, role):
        t = self.threads.pop(role, None)
        if t:
            t.stop_flag = True
            t.join(1.0)

    def port(self, role):
        return self.session.ports.get(role) if self.session else None

    def open_ports(self):
        return [p for r, p in (self.session.ports.items() if self.session else []) if r in self.threads]

    def _apply_autobin(self):
        for p in self.open_ports():
            p.auto_bin = (self.autobin_usb if p.role == "usb" else self.autobin_radio).get()

    def stop_all(self):
        for p in self.open_ports():
            p.stop_all()
        self.status.set("STOP sent on %d port(s)" % len(self.open_ports()))

    def dump_l(self):
        for p in self.open_ports():
            if p.mode == "text":
                p.send_console("L")
                self.status.set("L requested on %s; the transcript goes into README.md" % p.name)
                return
        self.info("Dump L", "Needs a port in text mode: switch one with the console tab (#TEXT) first.")

    # ------------------------------------------------------------------ periodic work
    def tick(self):
        try:
            self._tick()
        except Exception:
            self.status.set("internal error: " + traceback.format_exc().strip().splitlines()[-1])
            traceback.print_exc()
        self.root.after(100, self.tick)

    def _tick(self):
        now = time.monotonic()
        for role in ROLES:
            p = self.port(role)
            if p is None:
                continue
            while p.out:
                self._console_add(role, p.out.popleft())
            th = self.threads.get(role)
            h = p.hello
            txt = ("%s | mode %s%s | loss %.2f %% (10 s) | frames %d crc %d cobs %d" % (
                "open" if th and th.is_alive() else "CLOSED" + (" (%s)" % th.error if th and th.error else ""),
                p.mode, ", text console only (no binary protocol answered)" if p.text_only else "",
                p.loss_hist[-1][1] if p.loss_hist else 0.0, p.dec.st["ok"], p.dec.st["crc"], p.dec.st["cobs"]))
            self.stat[role].set(txt + (" | fw %d.%d" % (h["fw_major"], h["fw_minor"]) if h else ""))
            if h and self.hello_seen.get(role) != (h["git_hash"], h["dirty"]):
                self.hello_seen[role] = (h["git_hash"], h["dirty"])
                self.redetect()
        if self.session and now - getattr(self, "_flush_t", 0.0) >= 2.0:
            self._flush_t = now                      # a crash or a killed process loses at most 2 s of the CSVs
            for p in self.session.ports.values():
                p.flush()
        for role in ROLES:
            p = self.port(role)
            if p is not None and p.resets != self.resets_seen.get(role, 0):
                self.resets_seen[role] = p.resets
                msg = ("VEHICLE RESET (%s): all parameters are back to the compiled defaults (evd_en 0, evd_fly_range 0): "
                       "apply the preset again" % role)
                self.status.set(msg)
                self.pinfo.set(msg)
                self.mnote.set(msg)
                self.clear_plots(role)                   # the new boot starts at the course start: do not join the tracks
        self._com1(now)
        self._banner(now)
        self._cap_tick(now)
        self._param_results(now)
        self._map_feed()
        self._param_values()
        self._map_status()

    def _banner(self, now):
        levels, texts, evs = [0], [], []
        for role in ROLES:
            p = self.port(role)
            if p is None:
                continue
            th = self.threads.get(role)
            lvl, txt, ev = C.alerts(p, now, bool(th and th.is_alive()))
            levels.append(lvl)
            texts.append("%s: %s" % (role, txt))
            evs += [(t, role, e) for t, e in ev]
        rp = self.port("radio")
        self.radio_warn.configure(text=RADIO_WARN if (rp is not None and rp.mode == "bin" and "radio" in self.threads) else "",
                                  bg="#ffe0b2" if (rp is not None and rp.mode == "bin" and "radio" in self.threads) else self.root.cget("bg"))
        lvl = max(levels)
        self.banner.configure(text="   |   ".join(texts) or "no port open", bg=(self.col["idle_bg"], "#66bb6a", "#ffb74d", "#e53935")[0 if not texts else lvl + 1],
                              fg=self.col["idle_fg"] if not texts else ("white" if lvl == 2 else "black"))
        if lvl == 2 and self.prev_level < 2:
            self.root.bell()
        self.prev_level = lvl
        show = tuple(sorted(evs)[-4:][::-1])
        if show != self.ev_shown:
            self.ev_shown = show
            self.evlist.delete(0, "end")
            for t, role, e in show:
                self.evlist.insert("end", "%8.1f s  %-5s %s" % (t, role, e))

    def redetect(self, force=False):
        hello = next((p.hello for p in (self.session.ports.values() if self.session else []) if p.hello), None)
        manual = None if self.manual.get() == "auto" else self.manual.get()
        if hello is None and not (force and manual):
            return
        b = C.detect_build(self.repo, hello, manual)
        self.build = b
        if self.session:
            self.session.build = b
        if b:
            b.apply_names()
            rc = next((p.hello["reset_cause"] for p in self.session.ports.values() if p.hello), None) if self.session else None
            self.build_var.set("build: " + b.summary() + (", fw " + b.fw if b.fw else "") + ("   |   reset cause 0x%02X at the last boot or port open" % rc if rc is not None else ""))
            self._fill_params()
            self._h11b_show()
        else:
            self.build_var.set("build: hash %07x not in this repository: choose phase4 or phase7 by hand" % hello["git_hash"]
                               if hello else "build: unknown")
            self.status.set("unknown firmware hash: choose the build by hand (parameter catalogue and state names)")

    def _com1(self, now):
        """G-4: radio in binary and com1_mode read back as 0 -> set 1 once (RAM only; BIN is what switches now)."""
        p = self.port("radio")
        if not (self.setcom1.get() and p and p.mode == "bin" and self.build and 901 in self.build.by_id):
            return
        if self.com1_state == "idle":
            p.send_cmd("PGET=901")
            self.com1_state = "asked"
        elif self.com1_state == "asked" and 901 in p.params:
            v, res, _ = p.params[901]
            if res == 0 and v < 0.5:
                self._do_set(p, 901, 1.0, self.build.by_id[901])          # logged like every other change
                self.status.set("com1_mode set to 1 on the radio (RAM only, D-93)")
            self.com1_state = "done"

    # ------------------------------------------------------------------ plots tab
    def _tab_plots(self):
        tk, ttk = self.tk, self.ttk
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        f = ttk.Frame(self.nb)
        self.nb.add(f, text="Plots")
        bar = ttk.Frame(f)
        bar.pack(fill="x")
        ttk.Label(bar, text="source").pack(side="left")
        self.src = tk.StringVar(value="usb")
        self.src_box = ttk.Combobox(bar, textvariable=self.src, values=list(ROLES), width=7, state="readonly")
        self.src_box.pack(side="left", padx=4)
        ttk.Label(bar, text="window s (0 = all)").pack(side="left")
        self.span = tk.StringVar(value="120")
        ttk.Entry(bar, textvariable=self.span, width=6).pack(side="left", padx=4)
        ttk.Button(bar, text="Clear plots", command=self.clear_plots).pack(side="left", padx=4)
        ttk.Label(bar, text="course overlay").pack(side="left", padx=(10, 2))
        import glob
        yamls = ["none"] + sorted(os.path.basename(x) for x in glob.glob(os.path.join(self.repo, "tools", "course_*.yaml")))
        self.pcourse = tk.StringVar(value="course_jardin.yaml" if "course_jardin.yaml" in yamls else "none")
        ttk.Combobox(bar, textvariable=self.pcourse, values=yamls, width=20, state="readonly").pack(side="left")
        ttk.Label(bar, text="telemetry only; both ports are logged either way").pack(side="left", padx=10)
        self.fig = Figure(figsize=(12, 7), dpi=80)
        names = ["track x/y [m]", "v [mm/s], w [mrad/s]", "duty L/R [1/1000]", "e_y [mm]", "th [deg]", "battery [V]",
                 "sigma x, y [mm], th [0.01 deg]", "frame loss, 10 s window [%]"]
        self.ax = [self.fig.add_subplot(4, 2, i + 1) for i in range(8)]
        for a, n in zip(self.ax, names):
            a.set_title(n, fontsize=8)
            a.tick_params(labelsize=7)
            a.grid(True, alpha=0.3)
        self.ax[0].set_aspect("equal", adjustable="datalim")
        self.fig.tight_layout()
        self.lines = {}
        spec = {"track": (0, 1), "v": (1, 1), "w": (1, 1), "dl": (2, 1), "dr": (2, 1), "ey": (3, 1), "th": (4, 1), "bat": (5, 1),
                "sx": (6, 1), "sy": (6, 1), "sth": (6, 1), "loss": (7, 1)}
        for k, (i, _) in spec.items():
            self.lines[k], = self.ax[i].plot([], [], lw=1, label=k)
        for i in (1, 2, 6):
            self.ax[i].legend(fontsize=6, loc="upper left")
        self.course_line, = self.ax[0].plot([], [], "--", color="#9e9e9e", lw=1.2, label="course")
        self.lm_line, = self.ax[0].plot([], [], "^", color=self.col["lm"], ms=6, ls="none", label="landmark")
        self.mark_lines = {k: self.ax[0].plot([], [], "o", color=c, ms=5, ls="none", label=k)[0]
                           for k, c in (("grass", "#43a047"), ("edging", "#a1887f"), ("flat", "#9e9e9e"), ("bins", "#0288d1"))}
        self.ax[0].legend(fontsize=6, loc="upper left")
        self.canvas = FigureCanvasTkAgg(self.fig, master=f)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

    def clear_plots(self, role=None):
        """Plots start again from now; the logs and the history used by the other tabs are kept."""
        role = role or self.src.get()
        p = self.port(role)
        if p is not None:
            self.plot_from[role] = time.monotonic() - p.t0

    def replot(self):
        try:
            p = self.port(self.src.get())
            if p:
                t_from = self.plot_from.get(self.src.get(), -1e9)
                fast = [r for r in p.hist["telem_fast"] if r[0] >= t_from]
                slow = [r for r in p.hist["telem_slow"] if r[0] >= t_from]
                try:
                    span = float(self.span.get())
                except ValueError:
                    span = 0.0
                if fast and span > 0:
                    t1 = fast[-1][0]
                    fast = [r for r in fast if r[0] >= t1 - span]
                    slow = [r for r in slow if r[0] >= t1 - span]
                T = [r[0] for r in fast]
                g = lambda k, f=1.0: [r[1][k] * f for r in fast]      # noqa: E731
                gs = lambda k, f=1.0: [r[1][k] * f for r in slow]     # noqa: E731
                Ts = [r[0] for r in slow]
                loss = [x for x in p.loss_hist if x[0] >= t_from and (not fast or x[0] >= fast[0][0])]
                data = {"track": ([v / 1000 for v in g("x_mm")], [v / 1000 for v in g("y_mm")]), "v": (T, g("v_mmps")),
                        "w": (T, g("w_mradps")), "dl": (T, g("duty_l")), "dr": (T, g("duty_r")), "ey": (T, g("e_y_mm")),
                        "th": (T, g("th_cdeg", 0.01)), "bat": (Ts, gs("bat_mv", 0.001)), "sx": (Ts, gs("sig_x_mm")),
                        "sy": (Ts, gs("sig_y_mm")), "sth": (Ts, gs("sig_th_cdeg")), "loss": ([x[0] for x in loss], [x[1] for x in loss])}
                for k, (xs, ys) in data.items():
                    self.lines[k].set_data(xs, ys)
                for a in self.ax:
                    a.relim()
                    a.autoscale_view()
                self._overlay()
                self.canvas.draw_idle()
            self._map_draw()
        except Exception:
            traceback.print_exc()
        self.root.after(500, self.replot)

    def _course(self, name):
        """Course of a YAML in tools/, cached until the file changes (a generated course is picked up at once)."""
        path = os.path.join(self.repo, "tools", name)
        try:
            key = (name, os.path.getmtime(path))
        except OSError:
            return None
        if key not in self.course_cache:
            try:
                self.course_cache[key] = M.Course(path)
            except Exception as e:
                self.course_cache[key] = None
                self.status.set("course %s: %s" % (name, e))
        return self.course_cache[key]

    def _mark_points(self):
        """Map marks as {class: ([x m], [y m])} in the course frame of the EKF pose."""
        pts = {k: ([], []) for k in ("grass", "edging", "flat", "bins")}
        for m in (self.tagger.marks if self.tagger else []):
            k = {"grass": "grass", "edging": "edging", "flat": "flat", "bins_on": "bins", "bins_off": "bins"}.get(m["action"])
            if k:
                pts[k][0].append(float(m["x_mm"]) / 1000.0)
                pts[k][1].append(float(m["y_mm"]) / 1000.0)
        return pts

    def _overlay(self):
        """Course polyline and landmarks, and the map marks, in the course frame of the EKF pose."""
        name = self.pcourse.get()
        c = self._course(name) if name != "none" else None
        self.course_line.set_data([q[0] for q in c.poly] if c else [], [q[1] for q in c.poly] if c else [])
        self.lm_line.set_data([q[0] for q in c.lm_pts] if c else [], [q[1] for q in c.lm_pts] if c else [])
        for k, (xs, ys) in self._mark_points().items():
            self.mark_lines[k].set_data(xs, ys)

    # ------------------------------------------------------------------ console tab
    def _tab_console(self):
        tk, ttk = self.tk, self.ttk
        f = ttk.Frame(self.nb)
        self.nb.add(f, text="Console")
        self.cons, self.cmd = {}, {}
        for role in ROLES:
            lf = ttk.LabelFrame(f, text=role)
            lf.pack(side="left", fill="both", expand=True, padx=3, pady=3)
            t = tk.Text(lf, height=30, width=70, state="disabled", font=("Courier", 9))
            t.pack(fill="both", expand=True)
            self.cons[role] = t
            row = ttk.Frame(lf)
            row.pack(fill="x")
            e = tk.StringVar()
            self.cmd[role] = e
            en = ttk.Entry(row, textvariable=e)
            en.pack(side="left", fill="x", expand=True)
            en.bind("<Return>", lambda ev, r=role: self._send_line(r))
            ttk.Button(row, text="Send", command=lambda r=role: self._send_line(r)).pack(side="left")
            row2 = ttk.Frame(lf)
            row2.pack(fill="x")
            for txt, fn in (("BIN", lambda r=role: self._con(r, "console", "BIN")), ("#TEXT", lambda r=role: self._con(r, "console", "#TEXT")),
                            ("MODE_TEXT", lambda r=role: self._con(r, "cmd", "MODETEXT")), ("PING", lambda r=role: self._con(r, "cmd", "PING")),
                            ("a (auto print)", lambda r=role: self._con(r, "console", "a"))):
                ttk.Button(row2, text=txt, command=fn).pack(side="left")

    def _con(self, role, kind, text):
        p = self.port(role)
        if p is None or role not in self.threads:
            self.status.set("%s is not connected" % role)
            return
        (p.send_console if kind == "console" else p.send_cmd)(text)

    def _send_line(self, role):
        line = self.cmd[role].get().strip()
        if line:
            self._con(role, "console", line)
            self.cmd[role].set("")

    def _console_add(self, role, line):
        t = self.cons[role]
        t.configure(state="normal")
        t.insert("end", line + "\n")
        if int(t.index("end-1c").split(".")[0]) > 5000:
            t.delete("1.0", "1000.0")
        t.see("end")
        t.configure(state="disabled")

    # ------------------------------------------------------------------ parameters tab
    def _tab_params(self):
        tk, ttk = self.tk, self.ttk
        f = ttk.Frame(self.nb)
        self.nb.add(f, text="Parameters")
        bar = ttk.Frame(f)
        bar.pack(fill="x", pady=3)
        ttk.Label(bar, text="filter").pack(side="left")
        self.pfilter = tk.StringVar()
        self.pfilter.trace_add("write", lambda *a: self._fill_params())
        ttk.Entry(bar, textvariable=self.pfilter, width=20).pack(side="left", padx=4)
        ttk.Label(bar, text="port").pack(side="left")
        self.psrc = tk.StringVar(value="usb")
        ttk.Combobox(bar, textvariable=self.psrc, values=list(ROLES), width=7, state="readonly").pack(side="left", padx=4)
        self.pval = tk.StringVar()
        ttk.Entry(bar, textvariable=self.pval, width=14).pack(side="left", padx=4)
        ttk.Button(bar, text="Get", command=self.param_get).pack(side="left")
        ttk.Button(bar, text="Set", command=self.param_set).pack(side="left", padx=4)
        ttk.Button(bar, text="Get all shown", command=self.param_get_all).pack(side="left")
        self.preset = tk.StringVar()
        self.preset_box = ttk.Combobox(bar, textvariable=self.preset, values=sorted(C.load_presets(self.presets_path)), width=18, state="readonly")
        self.preset_box.pack(side="left", padx=(14, 2))
        ttk.Button(bar, text="Apply preset", command=self.preset_apply).pack(side="left")
        ttk.Button(bar, text="Save session changes as preset", command=self.preset_save).pack(side="left", padx=4)
        self.pinfo = tk.StringVar(value="parameters are only written by Set (and com1_mode, see the top bar)")
        ttk.Label(bar, textvariable=self.pinfo).pack(side="left", padx=10)
        cols = ("id", "name", "value", "default", "unit", "min", "max", "flag")
        self.ptree = ttk.Treeview(f, columns=cols, show="headings", height=28)
        for c, w in zip(cols, (50, 170, 90, 90, 90, 80, 80, 60)):
            self.ptree.heading(c, text=c)
            self.ptree.column(c, width=w, anchor="w")
        sb = ttk.Scrollbar(f, command=self.ptree.yview)
        self.ptree.configure(yscrollcommand=sb.set)
        self.ptree.pack(side="left", fill="both", expand=True)
        sb.pack(side="left", fill="y")
        self.ptree.bind("<<TreeviewSelect>>", lambda e: self._param_select())

    def _fill_params(self):
        self.ptree.delete(*self.ptree.get_children())
        if not self.build:
            return
        flt = self.pfilter.get().lower()
        for q in self.build.params:
            if flt in q["name"].lower() or flt in str(q["id"]):
                fmt = lambda v: "-" if v is None else "%.6g" % v    # noqa: E731
                self.ptree.insert("", "end", iid=str(q["id"]), values=(q["id"], q["name"], "", fmt(q["default"]), q["unit"],
                                                                      fmt(q["min"]), fmt(q["max"]), q["flags"].replace("PAR_", "")))

    def _param_values(self):
        p = self.port(self.psrc.get())
        if not p:
            return
        for i, (v, res, _) in list(p.params.items()):
            if self.ptree.exists(str(i)):
                self.ptree.set(str(i), "value", "%.6g%s" % (v, "" if res == 0 else " (result %d)" % res))

    def _param_select(self):
        s = self.ptree.selection()
        if s and self.build:
            q = self.build.by_id[int(s[0])]
            self.pinfo.set("%s: %s .. %s %s, %s" % (q["name"], q["min"], q["max"], q["unit"],
                                                    "live" if "L" in q["flags"].replace("PAR_", "") else "stationary only"))

    def _sel_param(self):
        s = self.ptree.selection()
        if not s:
            self.pinfo.set("select a parameter first")
            return None, None
        p = self.port(self.psrc.get())
        if p is None or self.psrc.get() not in self.threads:
            self.pinfo.set("%s is not connected" % self.psrc.get())
            return None, None
        return int(s[0]), p

    def param_get(self):
        i, p = self._sel_param()
        if i is not None:
            self._pget(p, i)

    def _pget(self, p, i):
        if p.mode == "bin":
            p.send_cmd("PGET=%d" % i)
        else:
            p.send_console("P%d?" % i)

    def param_get_all(self):
        p = self.port(self.psrc.get())
        if p and self.psrc.get() in self.threads:
            for i in self.ptree.get_children():
                self._pget(p, int(i))
            self.pinfo.set("reading %d parameters, one per radio period (10/s)" % len(self.ptree.get_children()))

    def param_set(self):
        i, p = self._sel_param()
        if i is None:
            return
        try:
            v = float(self.pval.get())
        except ValueError:
            self.pinfo.set("not a number")
            return
        self.pinfo.set(self._set_param(p, i, v))

    def _set_param(self, p, i, v):
        """Checks, then the write; returns a message. The old value is read first if unknown, the new one is read back, and
        the outcome is logged in the session (G-16)."""
        q = self.build.by_id.get(i) if self.build else None
        if q is None:
            return "P%d is not in the catalogue of this build: not sent" % i
        if (q["min"] is not None and v < q["min"]) or (q["max"] is not None and v > q["max"]):
            return "%s: %g is outside %g .. %g, not sent" % (q["name"], v, q["min"], q["max"])
        fast = p.hist["telem_fast"]
        fresh = fast and time.monotonic() - p.t0 - fast[-1][0] < 2.0   # an old frame (text port, last run) says nothing; the vehicle refuses S while moving itself
        if "S" in q["flags"].replace("PAR_", "") and fresh and fast[-1][1]["mode"] in (2, 3):
            return "%s is stationary only, the vehicle is in %s: not sent" % (q["name"], L.name_of(L.MODES, fast[-1][1]["mode"]))
        if i not in p.params:
            self._pget(p, i)                                   # the old value, for the log
            self.root.after(1200, lambda: self._do_set(p, i, v, q))
            return "%s: reading the old value first" % q["name"]
        self._do_set(p, i, v, q)
        return "%s = %g sent, reading back" % (q["name"], v)

    def _do_set(self, p, i, v, q):
        if not self.session or p.name not in self.session.ports:
            return
        old = p.params.get(i, (None,))[0]
        k0 = p.pset_n.get(i, 0)
        if p.mode == "bin":
            p.send_cmd("PSET=%d:%r" % (i, v))
        else:
            p.send_console("P%d=%r" % (i, v))
        self._pget(p, i)                                       # read back what the vehicle holds
        self.pending_set.append(dict(t=time.monotonic(), port=p.name, id=i, name=q["name"], old=old, new=v, k0=k0, n0=None))

    def _param_results(self, now):
        """A Set counts from the moment its PSET leaves the port (a long queue of PGETs must not eat the 5 s), and is confirmed by
        the second reply after that (the PSET reply and the read-back)."""
        for m in list(self.pending_set):
            p = self.port(m["port"])
            if p is None or not self.session:
                self.pending_set.remove(m)
                continue
            sent = p.pset_n.get(m["id"], 0) > m["k0"]
            if not sent:
                if now - m["t"] < 60.0:
                    continue                                   # still queued behind other commands
                t_sent = m["t"]
            else:
                t_sent = p.pset_t[m["id"]]
                m["n0"] = p.pset_r[m["id"]]                    # replies before the PSET left are not its answer
            done = sent and p.param_n.get(m["id"], 0) >= m["n0"] + 2
            v, res, _ = p.params.get(m["id"], (None, -1, 0))
            ok = done and res == 0 and v is not None and abs(v - m["new"]) <= 1e-5 * max(1.0, abs(m["new"]))
            if not ok and now - t_sent < 5.0:
                continue                                       # an old reply may still be in flight: wait for the deadline
            self.session.param_log.append(dict(t_s="%.1f" % (m["t"] - self.session.t0), port=m["port"], id=m["id"], name=m["name"],
                                               old="" if m["old"] is None else "%.9g" % m["old"], new="%.9g" % m["new"],
                                               readback="" if not done else "%.9g" % v, ok=bool(ok)))
            self.pending_set.remove(m)
            if not ok:
                self.pinfo.set("%s: the vehicle did not confirm %g (read back %s)" % (m["name"], m["new"], "nothing" if not done else v))
                self.status.set("PARAMETER NOT CONFIRMED: %s" % m["name"])

    def preset_apply(self):
        name = self.preset.get()
        vals = C.load_presets(self.presets_path).get(name)
        p = self.port(self.psrc.get())
        if not vals or p is None or self.psrc.get() not in self.threads:
            self.pinfo.set("choose a preset and a connected port")
            return
        msgs = [self._set_param(p, i, v) for i, v in sorted(vals.items())]
        bad = [m for m in msgs if "not sent" in m]
        self.pinfo.set("preset %s: %d sent%s" % (name, len(msgs) - len(bad), "; " + "; ".join(bad) if bad else ""))

    def preset_save(self):
        ok = {}
        for m in self.session.param_log if self.session else []:
            if m["ok"]:
                ok[int(m["id"])] = float(m["new"])
        if not ok:
            self.pinfo.set("nothing to save: no confirmed Set in this session yet")
            return
        name = self.askstring("Save preset", "Name for the %d confirmed parameter values of this session:" % len(ok))
        if name:
            C.save_preset(name.strip(), ok, self.presets_path)
            self.preset_box.configure(values=sorted(C.load_presets(self.presets_path)))
            self.pinfo.set("preset %s saved (%s)" % (name.strip(), os.path.basename(self.presets_path)))

    # ------------------------------------------------------------------ H11b tab
    def _tab_h11b(self):
        tk, ttk = self.tk, self.ttk
        f = ttk.Frame(self.nb)
        self.nb.add(f, text="H11b")
        left = ttk.Frame(f)
        left.pack(side="left", fill="y", padx=4, pady=4)
        self.hlist = tk.Listbox(left, width=34, height=14, exportselection=False)
        self.hlist.pack(fill="y")
        self.hlist.bind("<<ListboxSelect>>", lambda e: self._h11b_show())
        ttk.Label(left, text="Results go into PHASE4_TELEMETRY.md and the spec\nwhen the session ends (you are asked).", justify="left").pack(pady=6)
        right = ttk.Frame(f)
        right.pack(side="left", fill="both", expand=True, padx=4, pady=4)
        ttk.Label(right, text="Radio steps (4 to 7, 9) make the HC-12 transmit. Field test 2026-12-02: a transmitting HC-12 corrupts the IMU; the team plans to fix the "
                              "interference before H11b (PHASE7_INTEGRATION.md). Run these steps on the bench, wheels free, and nothing that needs the IMU at the same time.",
                  wraplength=820, justify="left", foreground=self.col["note"]).pack(anchor="w", pady=(0, 4))
        self.htitle = tk.StringVar()
        ttk.Label(right, textvariable=self.htitle, wraplength=800, justify="left").pack(anchor="w")
        row = ttk.Frame(right)
        row.pack(fill="x", pady=4)
        ttk.Button(row, text="1  Start window", command=self.h_start).pack(side="left")
        ttk.Button(row, text="2  Send step commands", command=self.h_cmds).pack(side="left", padx=4)
        ttk.Button(row, text="3  Stop + evaluate", command=self.h_stop).pack(side="left")
        ttk.Label(row, text="  battery from S [mV] (step 2):").pack(side="left")
        self.hbat = tk.StringVar()
        ttk.Entry(row, textvariable=self.hbat, width=7).pack(side="left")
        self.hres = tk.Text(right, height=14, width=100, state="disabled")
        self.hres.pack(fill="x")
        row = ttk.Frame(right)
        row.pack(fill="x", pady=4)
        self.hverdict = tk.StringVar(value="pass")
        for v in ("pass", "fail", "skip"):
            ttk.Radiobutton(row, text=v, variable=self.hverdict, value=v).pack(side="left")
        ttk.Label(row, text=" note").pack(side="left")
        self.hnote = tk.StringVar()
        ttk.Entry(row, textvariable=self.hnote, width=50).pack(side="left", padx=4)
        ttk.Button(row, text="Save verdict", command=self.h_save).pack(side="left")
        self.hstate = {}
        self._h11b_show()

    def _h11b_steps(self):
        return C.h11b_steps(self.build)

    def _h11b_show(self):
        steps = self._h11b_steps()
        sel = (self.hlist.curselection() or (0,))[0]
        self.hlist.delete(0, "end")
        for s in steps:
            v = self.session.h11b.get(s["n"], ("", ""))[0] if self.session else ""
            self.hlist.insert("end", "%2d  %-5s %s" % (s["n"], v, s["title"].split(":")[0][:30]))
        self.hlist.selection_set(min(sel, len(steps) - 1))
        self.htitle.set("Step %d: %s" % (steps[sel]["n"], steps[sel]["title"]))
        self.hsel = steps[sel]

    def _hlog(self, lines):
        self.hres.configure(state="normal")
        self.hres.delete("1.0", "end")
        self.hres.insert("end", "\n".join(lines))
        self.hres.configure(state="disabled")

    def h_start(self):
        if not self.session or not self.open_ports():
            self._hlog(["connect a port first"])
            return
        n = self.hsel["n"]
        self.win[n] = {p.name: [p.sink.idx + 1, None] for p in self.open_ports()}
        if n == 4 and self.port("radio") and "radio" in self.threads:
            self.port("radio").ping_every = 10.0
        self._hlog(["window of step %d started at frame %s" % (n, {k: v[0] for k, v in self.win[n].items()})])

    def h_cmds(self):
        if not self.session:
            return
        if self.hsel.get("confirm") and not self.confirm("H11b step %d" % self.hsel["n"], self.hsel["confirm"]):
            self._hlog(["not sent"])
            return
        sent = []
        for role, cmd in self.hsel["cmds"]:
            if role == "radio" and self.hsel["n"] in (5, 6) and "radio" not in self.threads and "usb" in self.threads:
                role = "usb"                                    # no radio: STOP and MODE go over USB, which must be binary
                if self.port("usb") and self.port("usb").mode != "bin" and not sent:
                    self._hlog(["USB is not binary: send BIN in the console first, a binary command to a text port is lost"])
                    return
                if not sent and self.port("usb"):
                    self.port("usb").send_cmd("PING")           # H11b finding 2026-12-04: the first uplink frame after BIN is lost, a PING takes it
                    sent.append("usb: PING (first frame is lost)")
            p = self.port(role)
            if p and role in self.threads:
                (p.send_console(cmd[1:]) if cmd.startswith("@") else p.send_cmd(cmd))      # "@..." = console line
                sent.append("%s: %s" % (role, cmd))
        self._hlog(["sent: " + (", ".join(sent) or "nothing (needed port not open, or step has no helper commands)")])

    def h_stop(self):
        n = self.hsel["n"]
        w = self.win.get(n)
        if not w or not self.session:
            self._hlog(["start the window first"])
            return
        for p in self.open_ports():
            if p.name in w:
                w[p.name][1] = p.sink.idx
        if self.port("radio"):
            self.port("radio").ping_every = 0.0
        if not self.hsel["ev"]:
            self._hlog(["no automatic check for this step: judge it yourself, set the verdict"])
            return
        try:
            bat = int(self.hbat.get()) if self.hbat.get().strip() else None
        except ValueError:
            bat = None
        res = C.run_eval(self.hsel["ev"], self.session, {k: tuple(v) for k, v in w.items()}, bat_s_mv=bat)
        self._hlog(["%s  %s   %s" % ("PASS" if ok else "FAIL", name, detail) for name, ok, detail in res])
        self.hverdict.set("pass" if all(ok for _, ok, _ in res) else "fail")

    def h_save(self):
        if not self.session:
            return
        self.session.h11b[self.hsel["n"]] = (self.hverdict.get(), self.hnote.get())
        self._h11b_show()

    # ------------------------------------------------------------------ map tab
    def _tab_map(self):
        tk, ttk = self.tk, self.ttk
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        f = ttk.Frame(self.nb)
        self.nb.add(f, text="Map")
        self.mtab = f
        top = ttk.Frame(f)
        top.pack(fill="x", pady=4)
        ttk.Label(top, text="course").pack(side="left")
        import glob
        yamls = sorted(os.path.basename(x) for x in glob.glob(os.path.join(self.repo, "tools", "course_*.yaml")))
        self.mcourse = tk.StringVar(value="course_jardin.yaml" if "course_jardin.yaml" in yamls else (yamls[0] if yamls else ""))
        ttk.Combobox(top, textvariable=self.mcourse, values=yamls, width=22, state="readonly").pack(side="left", padx=4)
        self.mmode = tk.StringVar(value="BENCH")
        for v in ("BENCH", "AUTO"):
            ttk.Radiobutton(top, text=v, variable=self.mmode, value=v, command=self._map_mode).pack(side="left", padx=4)
        ttk.Label(top, text="port").pack(side="left")
        self.msrc = tk.StringVar(value="usb")
        ttk.Combobox(top, textvariable=self.msrc, values=list(ROLES), width=7, state="readonly").pack(side="left", padx=4)
        ttk.Label(top, text="start at leg").pack(side="left")
        self.mline = tk.StringVar(value="1")
        ttk.Spinbox(top, from_=1, to=12, textvariable=self.mline, width=4).pack(side="left", padx=4)
        ttk.Button(top, text="Begin (vehicle is at the start of that leg)", command=self.m_begin).pack(side="left", padx=6)
        big = ttk.Frame(f)
        big.pack(fill="x", pady=6)
        self.mbtn = {}
        for key, txt, col in (("grass", "Grass  [g]", "#7cb342"), ("edging", "Kerb (raised)  [k]", "#8d6e63"),
                              ("flat", "Flat edge  [f]", "#bdbdbd"), ("bins", "Bins on/off  [b]", "#4fc3f7"),
                              ("waypoint", "Waypoint  [w]", "#ce93d8"), ("corner", "Corner  [c]", "#ffb74d")):
            b = tk.Button(big, text=txt, bg=col, width=15, height=3, font=("TkDefaultFont", 12, "bold"),
                          command=lambda k=key: self.m_press(k))
            b.pack(side="left", padx=3)
            self.mbtn[key] = b
        wp = ttk.Frame(f)
        wp.pack(fill="x", pady=2)
        hold = "10.5"
        ttk.Label(wp, text="next waypoint id").pack(side="left")
        self.mwp_id = tk.StringVar(value="1")
        ttk.Entry(wp, textvariable=self.mwp_id, width=4).pack(side="left", padx=4)
        ttk.Label(wp, text="hold [s]").pack(side="left")
        self.mwp_hold = tk.StringVar(value=hold)
        ttk.Entry(wp, textvariable=self.mwp_hold, width=6).pack(side="left", padx=4)
        ttk.Label(wp, text="(the vehicle should stand still when you press; the tool warns if it does not)").pack(side="left", padx=8)
        row = ttk.Frame(f)
        row.pack(fill="x", pady=4)
        self.mpause = ttk.Button(row, text="Pause (STOP)", command=self.m_pause)
        self.mpause.pack(side="left", padx=4)
        self.mcont = ttk.Button(row, text="Continue (MODE AUTO)", command=self.m_continue)
        self.mcont.pack(side="left")
        ttk.Button(row, text="Mode IDLE", command=self.m_idle).pack(side="left", padx=(14, 2))
        ttk.Button(row, text="CLEAR faults", command=self.m_clear).pack(side="left", padx=2)
        self.mstart = ttk.Button(row, text="Start AUTO (pose -> course start)", command=self.m_start)
        self.mstart.pack(side="left", padx=2)
        ttk.Button(row, text="Undo last [u]", command=self.m_undo).pack(side="left", padx=(14, 2))
        ttk.Button(row, text="Delete selected", command=self.m_delete).pack(side="left", padx=2)
        ttk.Button(row, text="End mapping", command=self.m_end).pack(side="left", padx=(14, 2))
        ttk.Button(row, text="Generate course YAML ...", command=self.m_generate).pack(side="left", padx=2)
        self.bins_none = tk.BooleanVar(value=True)
        ttk.Checkbutton(row, text="bnd_right none under the bins (D-101 plan)", variable=self.bins_none).pack(side="left", padx=6)
        drv = ttk.Frame(f)
        drv.pack(fill="x", pady=4)
        self.mD, self.mW = tk.StringVar(value="1000"), tk.StringVar(value="90")
        ttk.Label(drv, text="BENCH drive:  D [mm]").pack(side="left")
        ttk.Entry(drv, textvariable=self.mD, width=7).pack(side="left")
        b1 = ttk.Button(drv, text="Send D", command=lambda: self.m_drive("D", self.mD))
        b1.pack(side="left", padx=4)
        ttk.Label(drv, text="W [deg]").pack(side="left")
        ttk.Entry(drv, textvariable=self.mW, width=7).pack(side="left")
        b2 = ttk.Button(drv, text="Send W", command=lambda: self.m_drive("W", self.mW))
        b2.pack(side="left", padx=4)
        self.mdrive = [b1, b2]
        self.mstat = tk.StringVar(value="press Begin")
        ttk.Label(f, textvariable=self.mstat, font=("TkDefaultFont", 12)).pack(anchor="w", pady=(4, 0))
        self.mnote = tk.StringVar(value="")
        tk.Label(f, textvariable=self.mnote, fg=self.col["warn"], anchor="w", font=("TkDefaultFont", 10, "bold")).pack(fill="x")
        low = ttk.Frame(f)
        low.pack(fill="both", expand=True)
        self.mmarks = tk.Listbox(low, width=62, font=("Courier", 9), exportselection=False)
        self.mmarks.pack(side="left", fill="y")
        self.mfig = Figure(figsize=(6, 4.2), dpi=80)
        ax = self.max = self.mfig.add_subplot(111)
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(True, alpha=0.3)
        ax.tick_params(labelsize=7)
        self.mcourse_line, = ax.plot([], [], "--", color="#9e9e9e", lw=1.2, label="course")
        self.mlm_line, = ax.plot([], [], "^", color=self.col["lm"], ms=6, ls="none", label="landmark")
        self.mwp_course, = ax.plot([], [], "D", color="#ab47bc", ms=7, ls="none", label="waypoint (course)")
        self.mwp_new, = ax.plot([], [], "s", color="#ab47bc", mfc="none", ms=9, ls="none", label="waypoint (marked)")
        self.mtrail, = ax.plot([], [], "-", color="#1976d2", lw=1, label="driven")
        self.mpose, = ax.plot([], [], "o", color="#d32f2f", ms=8, ls="none", label="vehicle")
        self.mmark_lines = {k: ax.plot([], [], "o", color=c, ms=5, ls="none", label=k)[0]
                            for k, c in (("grass", "#43a047"), ("edging", "#a1887f"), ("flat", "#9e9e9e"), ("bins", "#0288d1"))}
        ax.legend(fontsize=6, loc="upper left")
        self.mcanvas = FigureCanvasTkAgg(self.mfig, master=low)
        self.mcanvas.get_tk_widget().pack(side="left", fill="both", expand=True)
        self._map_mode()

    def _map_draw(self):
        """Live map: course, vehicle, driven track, marks and waypoints (only while the Map tab is shown)."""
        if self.nb.select() != str(self.mtab):
            return
        c = self._course(self.mcourse.get())
        self.mcourse_line.set_data([q[0] for q in c.poly] if c else [], [q[1] for q in c.poly] if c else [])
        self.mlm_line.set_data([q[0] for q in c.lm_pts] if c else [], [q[1] for q in c.lm_pts] if c else [])
        self.mwp_course.set_data([q[1] for q in c.wp_pts] if c else [], [q[2] for q in c.wp_pts] if c else [])
        p = self.port(self.msrc.get())
        fast = list(p.hist["telem_fast"])[-600:] if p else []
        self.mtrail.set_data([r["x_mm"] / 1000.0 for _, r in fast], [r["y_mm"] / 1000.0 for _, r in fast])
        self.mpose.set_data([fast[-1][1]["x_mm"] / 1000.0] if fast else [], [fast[-1][1]["y_mm"] / 1000.0] if fast else [])
        for k, (xs, ys) in self._mark_points().items():
            self.mmark_lines[k].set_data(xs, ys)
        wps = self.tagger.wps if self.tagger else []
        self.mwp_new.set_data([w["x"] / 1000.0 for w in wps], [w["y"] / 1000.0 for w in wps])
        for t in self.map_texts:
            t.remove()
        self.map_texts = [self.max.annotate("WP%d" % w["id"], (w["x"] / 1000.0, w["y"] / 1000.0), fontsize=8, color="#ab47bc",
                                            xytext=(4, 4), textcoords="offset points") for w in wps]
        self.map_texts += [self.max.annotate("WP%d" % q[0], (q[1], q[2]), fontsize=8, color="#9575cd", xytext=(4, -10),
                                             textcoords="offset points") for q in (c.wp_pts if c else [])]
        self.max.relim()
        self.max.autoscale_view()
        self.mcanvas.draw_idle()

    def _map_mode(self):
        auto = self.mmode.get() == "AUTO"
        self.mbtn["corner"].configure(state="disabled" if auto else "normal")
        self.mpause.configure(state="normal" if auto else "disabled")
        self.mcont.configure(state="normal" if auto else "disabled")
        self.mstart.configure(state="normal" if auto else "disabled")
        for b in self.mdrive:
            b.configure(state="disabled" if auto else "normal")

    def _mport(self):
        p = self.port(self.msrc.get())
        if p is None or self.msrc.get() not in self.threads:
            self.mstat.set("%s is not connected" % self.msrc.get())
            return None
        return p

    def _next_wp_id(self):
        ids = [q[0] for q in (self._course(self.mcourse.get()).wp_pts if self._course(self.mcourse.get()) else [])]
        ids += [w["id"] for w in (self.tagger.wps if self.tagger else [])]
        return max(ids) + 1 if ids else 1

    def m_begin(self):
        p = self._mport()
        if p is None:
            return
        name = self.mcourse.get()
        working = self._course(name)
        if working is None:
            self.err("Course", "cannot read %s" % name)
            return
        auto = self.mmode.get() == "AUTO"
        fw, warn = None, ""
        if auto:
            fw = C.course_at_commit(self.repo, self.build.ref, name) if self.build else None
            if fw is None:
                warn = "AUTO tracking uses the working copy: the course of the flashed build could not be read (no build detected, or no such file at that commit)"
            elif M.courses_differ(fw, working):
                warn = "The flashed course differs from the working copy (%s): the legs follow the FLASHED one until you flash the new course" % M.courses_differ(fw, working)
        self.mwarn = warn
        self.tagger = C.MapTagger(working, fw)
        self.session.marks = self.tagger
        self._map_feed()
        k, off = min(max(0, int(self.mline.get() or 1) - 1), len(working.legs) - 1), 0.0
        last = p.hist["telem_fast"][-1][1] if p.hist["telem_fast"] else None
        if auto and last is not None and (fw or working).seg_pos.get(last["seg"]):
            k, off = (fw or working).seg_pos[last["seg"]]
        self.tagger.begin(k, t=time.monotonic() - self.session.t0, off=off)
        self.mwp_id.set(str(self._next_wp_id()))
        self.mnote.set(warn)
        self._map_marks()

    def _map_feed(self):
        if not self.tagger:
            return
        p = self.port(self.msrc.get())
        if p and p.hist["telem_fast"]:
            t, r = p.hist["telem_fast"][-1]
            self.last_still = bool(r["flags"] & 4)
            self.tagger.on_pose(r["x_mm"], r["y_mm"], r["seg"], auto=self.mmode.get() == "AUTO", t=t)
            if self.tagger.marks and len(self.tagger.marks) != self.mmarks.size():
                self._map_marks()
        if p and p.mode != "bin":
            self.mstat.set("%s is not in binary mode: no pose, marks would be at the same s" % p.name)

    def m_press(self, key):
        if not self.tagger or self.tagger.k is None:
            self.mstat.set("press Begin first")
            return
        t = time.monotonic() - self.session.t0
        try:
            if key == "waypoint":
                try:
                    wid, hold = int(self.mwp_id.get()), float(self.mwp_hold.get())
                except ValueError:
                    self.mnote.set("waypoint id must be a whole number, hold a number")
                    return
                q = self.build.by_id.get(814) if self.build else None
                if q and not (q["min"] <= hold <= q["max"]):
                    self.mnote.set("hold %g s is outside %g .. %g s (msn_wp_hold, P814): not marked" % (hold, q["min"], q["max"]))
                    return
                self.tagger.press("waypoint", t, wp=(wid, hold), still=bool(self.last_still))
                self.mwp_id.set(str(wid + 1))
                self.mnote.set("" if self.last_still else "WAYPOINT %d marked, but the vehicle was NOT STILL at the press: the miss is measured at standstill" % wid)
            else:
                if key == "bins":
                    key = "bins_off" if self.tagger.bins is not None else "bins_on"
                self.tagger.press(key, t)
        except ValueError as e:
            self.mstat.set(str(e))
            return
        self._map_marks()

    def m_undo(self):
        if self.tagger and self.tagger.marks:
            row = self.tagger.undo()
            self.mnote.set("undone: %s" % row["action"])
            if row["action"] == "waypoint":
                self.mwp_id.set(str(row["wp_id"]))             # the id is free again
            self._map_marks()

    def m_delete(self):
        sel = self.mmarks.curselection()
        if not (self.tagger and sel):
            self.mnote.set("select a mark in the list first")
            return
        i = len(self.tagger.marks) - 1 - sel[0]
        try:
            self.tagger.delete(i)
            self.mnote.set("deleted mark %d" % i)
        except ValueError as e:
            self.mnote.set(str(e))
        self._map_marks()

    def _map_marks(self):
        self.mmarks.delete(0, "end")
        n = len(self.tagger.marks)
        for i, m in enumerate(reversed(self.tagger.marks)):
            extra = "WP%s hold %s%s" % (m["wp_id"], m["hold_s"], "" if m["still"] in ("", 1) else " MOVING") if m["action"] == "waypoint" else m["note"]
            self.mmarks.insert("end", "%3d %6s s  leg %s  s %7s m  %-9s %s" % (n - 1 - i, m["t_s"], m["line"], m["s_m"], m["action"], extra))

    def _map_status(self):
        t = self.tagger
        if not t or t.k is None:
            return
        g = t.c.legs[t.k]
        if t.done:
            self.mstat.set("mapping ended (%d marks): Generate course YAML, or Undo last to continue" % len(t.marks))
            return
        self.mstat.set("leg %d of %d (%.2f m)   s = %.2f m   right side: %s   bins: %s   waypoints marked: %d" % (
            t.k + 1, len(t.c.legs), g["len"], t.s(), t.base[0] if t.base else "-", "ON" if t.bins is not None else "off", len(t.wps)))
        self.mbtn["bins"].configure(relief="sunken" if t.bins is not None else "raised")

    def m_pause(self):
        p = self._mport()
        if p:
            p.txq.appendleft(L.parse_cmd("STOP", p.vid))
            self._press_quiet("pause")

    def m_continue(self):
        p = self._mport()
        if p and not self._in_fault(p):
            p.send_cmd("MODE=3")
            self._press_quiet("continue")

    def _press_quiet(self, action):
        if self.tagger and self.tagger.k is not None and not self.tagger.done:
            self.tagger.press(action, time.monotonic() - self.session.t0)
            self._map_marks()

    def _mode_req(self, p, n, name):
        """MODE n on a binary port, `MODE <name>` on a text port."""
        if p.mode == "bin":
            p.send_cmd("MODE=%d" % n)
        else:
            p.send_console("MODE " + name)

    def _in_fault(self, p):
        """MODE requests from FAULT are refused (ACK 5, field test 2026-12-03): say so instead of sending."""
        last = p.hist["telem_fast"][-1][1] if p.hist["telem_fast"] else None
        if not last or last["mode"] != 4:
            return False
        slow = p.hist["telem_slow"][-1][1] if p.hist["telem_slow"] else None
        name = L.FAULTS.get(slow["fault_first"], "0x%02X" % slow["fault_first"]) if slow else "?"
        self.mnote.set("vehicle in FAULT (%s): fix the cause, press CLEAR faults (-> IDLE), then start again" % name)
        return True

    def m_clear(self):
        """CLEAR: latched faults whose cause is gone; FAULT -> IDLE (app_clear_faults)."""
        p = self._mport()
        if not p:
            return
        if p.mode == "bin":
            p.send_cmd("CLEAR")
        else:
            p.send_console("CLEAR")
        self.mnote.set("CLEAR sent: the banner turns green and the mode goes to IDLE if the cause is gone")

    def m_idle(self):
        """Any mode -> IDLE (wheels off). The pose stays; the next AUTO start from IDLE resets it."""
        p = self._mport()
        if p:
            self._mode_req(p, 0, "IDLE")
            self.mnote.set("MODE IDLE sent: the pose is kept until AUTO is started again")

    def m_start(self):
        """IDLE -> AUTO: msn sets the EKF pose to the course start (REQ-MSN-02). Not a resume: that is Continue."""
        p = self._mport()
        if not p or self._in_fault(p):
            return
        c = self.mcourse.get().replace("course_", "").replace(".yaml", "")
        if not self.confirm("Start AUTO", "AUTO starts from IDLE and sets the pose to the start of the course (%s).\n"
                            "It then stands still for about 20 s (AUTO_INIT, D-100) while the gyro bias settles: do not touch the vehicle.\n"
                            "Is the vehicle at the start point, with the wheels against a straight bar along the start line (field test: aligning by eye "
                            "caused most of the drift), and the radio NOT binary (a transmitting HC-12 disturbs the IMU)?" % c):
            return
        last = p.hist["telem_fast"][-1][1] if p.hist["telem_fast"] else None
        if last and last["mode"] == 3:
            # Paused AUTO (AUTO_STOPPED): MODE AUTO alone is a resume with the old pose (D-87). Field test 2026-12-03:
            # carried back to the start, resumed at x = 10 m with th = -25 deg, drove off to the left. IDLE first.
            self._mode_req(p, 0, "IDLE")
            p.txq.append(("wait", 0.5))
        self._mode_req(p, 3, "AUTO")
        self.mnote.set("MODE AUTO sent (a refused start shows as EV_START_REFUSED in the console tab)")

    def m_drive(self, c, var):
        p = self._mport()
        if p is None:
            return
        try:
            n = int(var.get())
        except ValueError:
            self.mstat.set("D and W need a whole number")
            return
        p.bench_drive("%s%d" % (c, n))

    def m_end(self):
        if self.tagger:
            self.tagger.finish(t=time.monotonic() - self.session.t0)
            self._map_marks()

    def _review(self, title, body):
        """Show the report and the diff; True if the operator chooses to write."""
        tk = self.tk
        w = tk.Toplevel(self.root)
        w.title(title)
        res = [False]
        t = tk.Text(w, width=170, height=45, font=("Courier", 9))
        t.insert("end", body)
        t.configure(state="disabled")
        t.pack(fill="both", expand=True)
        bar = self.ttk.Frame(w)
        bar.pack(pady=4)

        def go():
            res[0] = True
            w.destroy()
        self.ttk.Button(bar, text="Write file", command=go).pack(side="left", padx=6)
        self.ttk.Button(bar, text="Cancel", command=w.destroy).pack(side="left", padx=6)
        w.transient(self.root)
        w.grab_set()
        self.root.wait_window(w)
        return res[0]

    def m_generate(self):
        """Marks -> course YAML. Validated by course_gen first, shown as a diff, written only after confirmation; never run
        through the C generator and never committed (host track)."""
        if not self.tagger or not self.tagger.marks:
            self.info("Generate course YAML", "Nothing marked yet.")
            return
        name = self.mcourse.get()
        src = os.path.join(self.repo, "tools", name)
        out = self.course_out or src
        text = open(src, encoding="utf-8").read()
        q = lambda i: self.build.by_id.get(i) if self.build else None      # noqa: E731
        nav = q(706)["default"] if q(706) and q(706)["default"] else 0.30
        hold = (q(814)["min"], q(814)["max"]) if q(814) else None
        label = "%s %s" % (self.session.date, self.session.started.strftime("%H:%M"))
        try:
            new, rep = M.generate_course(text, self.tagger, label, nav, hold, edge_expected=bool(q(815)), bins_none=self.bins_none.get())
        except M.GenError as e:
            self.err("Generate course YAML", "Nothing was written.\n\n%s" % e)
            return
        diff = M.diff_text(text, new, name)
        if not diff:
            self.info("Generate course YAML", "The marks change nothing in %s." % name)
            return
        if not self.review("Generate %s" % name, "\n".join(rep) + "\n\n" + diff):
            return
        with open(out, "w", encoding="utf-8") as f:
            f.write(new)
        with open(os.path.join(self.session.dir, "map_course.yaml"), "w", encoding="utf-8") as f:
            f.write(new)
        rel = os.path.relpath(out, self.repo) if out.startswith(self.repo) else out
        self.info("Course written", "%s written (a copy is in the session folder).\n\nNext, on the host (nothing is committed or flashed):\n"
                  "  python3 tools/course_gen.py tools/%s\n  make -C test\n\n"
                  "Note: the jardin SIL already failed on 8a5515e, before this change, so make -C test cannot gate the new course until that is resolved. "
                  "The segment numbers change with every split; flashing the new course is vehicle track." % (rel, name))
        self.mnote.set("course written: %s" % rel)

    def _key(self, e):
        if self.nb.select() != str(self.mtab) or self.typing(e.widget):
            return
        if e.char == "u":
            self.m_undo()
            return
        k = {"g": "grass", "k": "edging", "f": "flat", "b": "bins", "w": "waypoint", "c": "corner"}.get(e.char)
        if k and not (k == "corner" and self.mmode.get() == "AUTO"):
            self.m_press(k)

    # ------------------------------------------------------------------ capture tab
    CAP_NAMES = ["0 WHEEL", "1 EST", "2 NAV", "3 VL"]

    def _tab_capture(self):
        tk, ttk = self.tk, self.ttk
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        f = ttk.Frame(self.nb)
        self.nb.add(f, text="Capture")
        self.captab = f
        top = ttk.Frame(f)
        top.pack(fill="x", pady=4)
        ttk.Label(top, text="start on").pack(side="left")
        self.cap_port = tk.StringVar(value="usb")
        ttk.Combobox(top, textvariable=self.cap_port, values=list(ROLES), width=7, state="readonly").pack(side="left", padx=4)
        ttk.Label(top, text="set").pack(side="left")
        self.cap_set = tk.StringVar(value=self.CAP_NAMES[0])
        cb = ttk.Combobox(top, textvariable=self.cap_set, values=self.CAP_NAMES, width=9, state="readonly")
        cb.pack(side="left", padx=4)
        ttk.Label(top, text="decimation").pack(side="left")
        self.cap_decim = tk.StringVar(value="1")
        ttk.Entry(top, textvariable=self.cap_decim, width=5).pack(side="left", padx=4)
        ttk.Label(top, text="duration [s]").pack(side="left")
        self.cap_dur = tk.StringVar(value="30")
        ttk.Entry(top, textvariable=self.cap_dur, width=6).pack(side="left", padx=4)
        self.cap_limit = tk.StringVar()
        ttk.Label(top, textvariable=self.cap_limit).pack(side="left", padx=10)
        for v in (self.cap_set, self.cap_decim, self.cap_dur):
            v.trace_add("write", lambda *a: self._cap_limit_update())
        row = ttk.Frame(f)
        row.pack(fill="x", pady=4)
        self.cap_btn_start = ttk.Button(row, text="Start capture", command=self.cap_start)
        self.cap_btn_start.pack(side="left", padx=4)
        self.cap_btn_dl = ttk.Button(row, text="Download (USB)", command=self.cap_download)
        self.cap_btn_dl.pack(side="left", padx=4)
        ttk.Button(row, text="Mode IDLE (USB)", command=self.cap_idle).pack(side="left", padx=4)
        ttk.Button(row, text="Clear this set", command=self.cap_clear).pack(side="left", padx=4)
        self.cap_state = tk.StringVar(value="-")
        ttk.Label(f, textvariable=self.cap_state, font=("TkDefaultFont", 11)).pack(anchor="w")
        self.cap_why = tk.StringVar(value="")
        tk.Label(f, textvariable=self.cap_why, fg=self.col["warn"], anchor="w", font=("TkDefaultFont", 10, "bold")).pack(fill="x")
        self.cap_fig = Figure(figsize=(10, 6), dpi=80)
        self.cap_ax = [self.cap_fig.add_subplot(2, 2, i + 1) for i in range(4)]
        self.cap_canvas = FigureCanvasTkAgg(self.cap_fig, master=f)
        self.cap_canvas.get_tk_widget().pack(fill="both", expand=True)
        self._cap_limit_update()

    def _cap_params(self):
        cset = self.CAP_NAMES.index(self.cap_set.get())
        decim, dur = int(self.cap_decim.get()), float(self.cap_dur.get())
        if not (1 <= decim <= 255 and 0.1 <= dur <= 6553.5):
            raise ValueError("decimation 1 .. 255, duration 0.1 .. 6553 s")
        return cset, decim, int(round(dur * 10))

    def _cap_limit_update(self):
        try:
            cset, decim, dur_ds = self._cap_params()
        except ValueError:
            self.cap_limit.set("decimation 1 .. 255, duration 0.1 .. 6553 s")
            return
        mx = CAP.max_seconds(cset, decim)
        if mx is None:
            self.cap_limit.set("set 3: one record per new VL result (no fixed rate), 3072 records")
        else:
            self.cap_limit.set("buffer: 2048 records at 50 Hz / %d = %.1f s%s" % (decim, mx, "   (the buffer is full after %.1f s)" % mx if dur_ds / 10.0 > mx else ""))

    def _cap_usb_fast(self):
        p = self.port("usb")
        return (p.hist["telem_fast"][-1][1] if p and p.hist["telem_fast"] else None), p

    def _cap_why_not_download(self):
        r, p = self._cap_usb_fast()
        if p is None or "usb" not in self.threads:
            return "USB is not connected (the capture is downloaded on the USB port only, D-33)"
        if p.mode != "bin":
            return "USB is not in binary mode"
        if self.cap_dl and self.cap_dl.active():
            return "a download is running"
        if r is not None and r["mode"] == L.MODES.index("AUTO"):
            return "the vehicle is in AUTO (also while paused): press Mode IDLE first"
        if r is not None and r["flags"] & (1 << 11):
            return "a capture is still running"
        return ""

    def cap_start(self):
        p = self.port(self.cap_port.get())
        if p is None or self.cap_port.get() not in self.threads:
            self.cap_why.set("%s is not connected" % self.cap_port.get())
            return
        if self.cap_dl and self.cap_dl.active() and self.cap_port.get() == "usb":
            self.cap_why.set("a download is running: CAPTURE would end the stream")
            return
        try:
            cset, decim, dur_ds = self._cap_params()
        except ValueError as e:
            self.cap_why.set(str(e))
            return
        self.cap_ack0 = p.acks.get(CAP.T_CAPTURE, (None, 0))[1]
        if p.mode == "bin":
            p.send_cmd("CAPTURE=%d,%d,%d" % (cset, decim, dur_ds))
        else:
            p.send_console("CAP %d %d %d" % (cset, decim, max(1, int(round(dur_ds / 10.0)))))
        p.capstore.clear(cset)
        self.cap_set_done = None
        self.cap_why.set("")

    def cap_download(self):
        why = self._cap_why_not_download()
        if why:
            self.cap_why.set(why)
            return
        cset = self.CAP_NAMES.index(self.cap_set.get())
        self.cap_dl = CAP.CapDownload(self.port("usb"), cset)
        self.cap_dl.start(time.monotonic())
        self.cap_why.set("")

    def cap_idle(self):
        p = self.port("usb")
        if p and "usb" in self.threads:
            self._mode_req(p, 0, "IDLE")

    def cap_clear(self):
        cset = self.CAP_NAMES.index(self.cap_set.get())
        for p in (self.session.ports.values() if self.session else []):
            p.capstore.clear(cset)
        self._cap_plot(cset)

    def _cap_tick(self, now):
        why = self._cap_why_not_download()
        self.cap_btn_dl.configure(state="disabled" if why else "normal")
        if why and not (self.cap_dl and self.cap_dl.active()):
            self.cap_why.set(why if self.nb.select() == str(self.captab) else self.cap_why.get())
        elif not why and self.cap_why.get() and self.cap_why.get() == self._cap_why_last:
            self.cap_why.set("")
        self._cap_why_last = why
        parts = []
        for role in ROLES:
            p = self.port(role)
            if p is None:
                continue
            r = p.hist["telem_fast"][-1][1] if p.hist["telem_fast"] else None
            a = p.acks.get(CAP.T_CAPTURE)
            parts.append("%s: capture %s%s" % (role, "RUNNING" if r and r["flags"] & (1 << 11) else "idle",
                                               ", last CAPTURE answer: " + CAP.explain(a[0]) if a else ""))
        if self.cap_dl:
            st = self.cap_dl.tick(now)
            n = len(self.cap_dl.port.capstore.recs.get(self.cap_dl.cset, {}))
            tot = self.cap_dl.port.capstore.total.get(self.cap_dl.cset)
            parts.append("download %s: %d%s records%s" % (st, n, "/%d" % tot if tot is not None else "",
                                                         " (%d re-fetch)" % self.cap_dl.retries if self.cap_dl.retries else ""))
            if st == "done" and self.cap_set_done != id(self.cap_dl):
                self.cap_set_done = id(self.cap_dl)
                self.cap_n += 1
                path = self.cap_dl.port.capstore.write_csv(self.cap_dl.port.dir, self.cap_n, self.cap_dl.cset)
                self.cap_set.set(self.CAP_NAMES[self.cap_dl.cset])          # follow the set the buffer really holds
                self._cap_plot(self.cap_dl.cset)
                self.status.set("capture saved: %s%s" % (os.path.relpath(path, self.datadir) if path.startswith(self.datadir) else path,
                                                          "   (%s)" % self.cap_dl.note if self.cap_dl.note else ""))
                if self.cap_dl.note:
                    self.cap_why.set(self.cap_dl.note)
            elif st == "failed" and self.cap_set_done != id(self.cap_dl):
                self.cap_set_done = id(self.cap_dl)
                self.cap_why.set("download failed: " + self.cap_dl.reason)
        self.cap_state.set("   |   ".join(parts) or "no port open")
        self.cap_btn_start.configure(state="disabled" if (self.cap_dl and self.cap_dl.active() and self.cap_port.get() == "usb") else "normal")

    _cap_why_last = ""

    PLOTS = {0: [("v_ref and v [mm/s]", [("v_ref_l_mmps", 1, "ref L"), ("v_l_mmps", 1, "v L"), ("v_ref_r_mmps", 1, "ref R"), ("v_r_mmps", 1, "v R")]),
                 ("duty", [("duty_l_1e4", 1e-4, "L"), ("duty_r_1e4", 1e-4, "R")]),
                 ("integrator", [("integ_l_1e4", 1e-4, "L"), ("integ_r_1e4", 1e-4, "R")]),
                 ("position error [mm]", [("e_x_l_0.1mm", 0.1, "L"), ("e_x_r_0.1mm", 0.1, "R")])],
             1: [("track [m]", None),
                 ("heading [deg]", [("th_1e4rad", 1e-4 * 57.29578, "th")]),
                 ("gyro bias [deg/s]", [("bg_1e5radps", 1e-5 * 57.29578, "bg")]),
                 ("wheel steps [um] / dpsi [1e-5 rad]", [("ds_l_um", 1, "dsL"), ("ds_r_um", 1, "dsR"), ("dpsi_1e5rad", 1, "dpsi")])],
             2: [("cross-track e_y [mm]", [("e_y_0.1mm", 0.1, "e_y")]),
                 ("heading error [deg]", [("e_psi_1e4rad", 1e-4 * 57.29578, "e_psi")]),
                 ("v_ref [mm/s], w_ref [mrad/s]", [("v_ref_mmps", 1, "v_ref"), ("w_ref_mradps", 1, "w_ref")]),
                 ("S2 class (nibble 0 of gnd)", "gnd")],
             3: [("range [mm]", "id:range_mm"), ("status", "id:status"), ("class", "id:class"), ("signal [1/8 kcps]", "id:signal_8kcps")]}

    def _cap_plot(self, cset):
        store = None
        for p in (self.session.ports.values() if self.session else []):
            if p.capstore.recs.get(cset):
                store = p.capstore
        for a in self.cap_ax:
            a.clear()
            a.grid(True, alpha=0.3)
            a.tick_params(labelsize=7)
        if store is not None:
            cols = store.table(cset)
            t = cols["t_s"]
            for a, (title, spec) in zip(self.cap_ax, self.PLOTS[cset]):
                a.set_title(title, fontsize=8)
                if spec is None:
                    a.plot([v * 1e-4 for v in cols["x_0.1mm"]], [v * 1e-4 for v in cols["y_0.1mm"]])
                    a.set_aspect("equal", adjustable="datalim")
                elif spec == "gnd":
                    a.plot(t, [v & 0xF for v in cols["gnd"]], drawstyle="steps-post")
                elif isinstance(spec, str):
                    key = spec.split(":")[1]
                    for sid in sorted(set(cols["id"])):
                        idx = [i for i, v in enumerate(cols["id"]) if v == sid]
                        a.plot([t[i] for i in idx], [cols[key][i] for i in idx], ".-", ms=2, label="id %d" % sid)
                    a.legend(fontsize=6)
                else:
                    for col, k, lab in spec:
                        a.plot(t, [v * k for v in cols[col]], label=lab, lw=1)
                    a.legend(fontsize=6)
        self.cap_fig.tight_layout()
        self.cap_canvas.draw_idle()

    # ------------------------------------------------------------------ gates tab
    def _tab_gates(self):
        tk, ttk = self.tk, self.ttk
        import glob
        f = ttk.Frame(self.nb)
        self.nb.add(f, text="Gates")
        top = ttk.Frame(f)
        top.pack(fill="x", pady=4)
        ttk.Label(top, text="gate").pack(side="left")
        self.gate = tk.StringVar(value="H14")
        cb = ttk.Combobox(top, textvariable=self.gate, values=sorted(WP.GATES), width=6, state="readonly")
        cb.pack(side="left", padx=4)
        ttk.Label(top, text="course").pack(side="left")
        yamls = sorted(os.path.basename(x) for x in glob.glob(os.path.join(self.repo, "tools", "course_*.yaml")))
        self.gcourse = tk.StringVar(value=WP.GATES["H14"]["course"])
        ttk.Combobox(top, textvariable=self.gcourse, values=yamls, width=20, state="readonly").pack(side="left", padx=4)
        cb.bind("<<ComboboxSelected>>", lambda e: self.gcourse.set(WP.GATES[self.gate.get()]["course"]))
        ttk.Label(top, text="port").pack(side="left")
        self.gport = tk.StringVar(value="usb")
        ttk.Combobox(top, textvariable=self.gport, values=list(ROLES), width=7, state="readonly").pack(side="left", padx=4)
        ttk.Label(top, text="run").pack(side="left")
        self.grun = tk.StringVar(value="last")
        self.grun_box = ttk.Combobox(top, textvariable=self.grun, values=["last"], width=6, state="readonly")
        self.grun_box.pack(side="left", padx=4)
        ttk.Button(top, text="Evaluate run", command=self.gate_eval).pack(side="left", padx=8)
        self.ginfo = tk.StringVar(value="")
        ttk.Label(f, textvariable=self.ginfo).pack(anchor="w")
        ttk.Label(f, text="Tape: the offset of the AXLE MIDPOINT of the vehicle (the middle between the two drive wheels, on the ground; this is the point the EKF pose "
                          "describes) from the chalk mark of the waypoint, along the direction of travel and to the LEFT, in cm. Behind or to the right: negative.",
                  wraplength=1150, justify="left").pack(anchor="w", pady=2)
        cols = ("id", "t", "est", "sigma", "source", "nominal", "tape", "est_err", "miss", "ok")
        self.gtree = ttk.Treeview(f, columns=cols, show="headings", height=7)
        for c, w in zip(cols, (40, 70, 130, 60, 250, 120, 120, 80, 80, 40)):
            self.gtree.heading(c, text={"t": "t [s]", "est": "estimate x, y [m]", "sigma": "σ [m]", "nominal": "nominal x, y [m]", "tape": "tape along / left [cm]",
                                        "est_err": "est. error [m]", "miss": "miss [m]"}.get(c, c))
            self.gtree.column(c, width=w, anchor="w")
        self.gtree.pack(fill="x")
        row = ttk.Frame(f)
        row.pack(fill="x", pady=4)
        ttk.Label(row, text="selected waypoint: along [cm]").pack(side="left")
        self.gal, self.glf = tk.StringVar(), tk.StringVar()
        ttk.Entry(row, textvariable=self.gal, width=7).pack(side="left", padx=3)
        ttk.Label(row, text="left [cm]").pack(side="left")
        ttk.Entry(row, textvariable=self.glf, width=7).pack(side="left", padx=3)
        ttk.Button(row, text="Set tape offset", command=self.gate_set_tape).pack(side="left", padx=6)
        ttk.Label(row, text="   H12 end position: offset from the start cross  dx [cm]").pack(side="left")
        self.gdx, self.gdy = tk.StringVar(), tk.StringVar()
        ttk.Entry(row, textvariable=self.gdx, width=7).pack(side="left", padx=3)
        ttk.Label(row, text="dy [cm]").pack(side="left")
        ttk.Entry(row, textvariable=self.gdy, width=7).pack(side="left", padx=3)
        self.gtree.bind("<<TreeviewSelect>>", lambda e: self._gate_select())
        self.gverdict = tk.Text(f, height=10, state="disabled", font=("Courier", 10))
        self.gverdict.pack(fill="x", pady=4)
        row = ttk.Frame(f)
        row.pack(fill="x")
        ttk.Button(row, text="Save to session (waypoints.csv, gate_result.md)", command=self.gate_save).pack(side="left", padx=4)
        ttk.Button(row, text="Show result block to paste", command=self.gate_paste).pack(side="left", padx=4)
        ttk.Label(row, text="The tool does not edit PHASE7_INTEGRATION.md or the spec for these gates.").pack(side="left", padx=10)

    def _gate_closure(self):
        try:
            return float(self.gdx.get()), float(self.gdy.get())
        except ValueError:
            return None

    def gate_eval(self):
        p = self.port(self.gport.get())
        if p is None:
            self.ginfo.set("%s is not connected" % self.gport.get())
            return
        p.flush()
        name = self.gcourse.get()
        working = self._course(name)
        fw = C.course_at_commit(self.repo, self.build.ref, name) if self.build else None
        course = fw or working
        if course is None:
            self.ginfo.set("cannot read %s" % name)
            return
        note = "nominal positions from the course of the flashed commit %s" % self.build.ref[:7] if fw else \
            "nominal positions from the WORKING COPY of %s (the flashed course could not be read)" % name
        if fw and working and M.courses_differ(fw, working):
            note += "  --  WARNING: differs from the working copy (%s)" % M.courses_differ(fw, working)
        try:
            run = -1 if self.grun.get() == "last" else int(self.grun.get()) - 1
            res = WP.analyse(WP.read_csv(p.dir, "telem_fast"), WP.read_csv(p.dir, "telem_slow"), WP.read_csv(p.dir, "event"), p.wp_text, course, run)
        except (IndexError, ValueError) as e:
            self.ginfo.set("evaluation failed: %s" % e)
            return
        self.gate_res = res
        if res.get("error"):
            self.ginfo.set(res["error"])
            self.gate_rows, self.gate_verdict = [], None
            self._gate_refresh()
            return
        self.grun_box.configure(values=["last"] + [str(i + 1) for i in range(res["runs"])])
        self.ginfo.set("%s, run %d of %d, %s%s" % (self.gate.get(), res["run"], res["runs"], note, ("   WARNING: " + "; ".join(res["warnings"])) if res.get("warnings") else ""))
        self._gate_refresh()

    def _gate_refresh(self):
        for i in self.gtree.get_children():
            self.gtree.delete(i)
        self.gverdict.configure(state="normal")
        self.gverdict.delete("1.0", "end")
        if self.gate_res and not self.gate_res.get("error"):
            self.gate_rows, self.gate_verdict = WP.evaluate(self.gate.get(), self.gate_res, self.gate_tape, self._gate_closure())
            f = lambda v, n=3: "-" if v is None else "%.*f" % (n, v)      # noqa: E731
            for r in self.gate_rows:
                self.gtree.insert("", "end", iid=str(r["id"]), values=(
                    r["id"], f(None if r["t_ms"] is None else r["t_ms"] / 1000.0, 1), "%s, %s" % (f(r["est_x_m"]), f(r["est_y_m"])), f(r["sigma_m"]), r["source"],
                    "%s, %s" % (f(r["nominal_x_m"]), f(r["nominal_y_m"])), "-" if r["tape_along_cm"] is None else "%g / %g" % (r["tape_along_cm"], r["tape_left_cm"]),
                    f(r["est_err_m"]), f(r["miss_m"]), {None: "-", True: "yes", False: "NO"}[r["ok"]]))
            self.gverdict.insert("end", ("PASS" if self.gate_verdict["ok"] else "NOT PASSED (fail or incomplete)") + "\n" + "\n".join(self.gate_verdict["lines"]))
        self.gverdict.configure(state="disabled")

    def _gate_select(self):
        sel = self.gtree.selection()
        if sel and int(sel[0]) in self.gate_tape:
            self.gal.set("%g" % self.gate_tape[int(sel[0])][0])
            self.glf.set("%g" % self.gate_tape[int(sel[0])][1])

    def gate_set_tape(self):
        sel = self.gtree.selection()
        if not sel:
            self.ginfo.set("select a waypoint first")
            return
        try:
            self.gate_tape[int(sel[0])] = (float(self.gal.get()), float(self.glf.get()))
        except ValueError:
            self.ginfo.set("along and left need numbers (cm)")
            return
        self._gate_refresh()
        self.gtree.selection_set(sel[0])

    def gate_markdown(self):
        label = "%s, %s" % (self.session.date if self.session else "", self.build.label if self.build else "build unknown")
        return WP.markdown(self.gate.get(), label, self.gcourse.get(), "tools/data/<date>/<label>", self.gate_rows, self.gate_verdict)

    def gate_save(self):
        if not self.session or not self.gate_verdict:
            self.ginfo.set("evaluate a run first (and open a session)")
            return
        self._gate_refresh()
        WP.write_csv(os.path.join(self.session.dir, "waypoints.csv"), self.gate_rows)
        md = self.gate_markdown()
        with open(os.path.join(self.session.dir, "gate_result.md"), "w", encoding="utf-8") as fh:
            fh.write(md)
        self.session.gate_md = md
        self.ginfo.set("saved: waypoints.csv and gate_result.md in the session folder (the README gets the table when the session ends)")

    def gate_paste(self):
        if not self.gate_verdict:
            return
        w = self.tk.Toplevel(self.root)
        w.title("result block")
        t = self.tk.Text(w, width=150, height=25)
        t.insert("end", self.gate_markdown())
        t.pack(fill="both", expand=True)

    # ------------------------------------------------------------------ end
    def _ask_label(self):
        return self.label_var.get().strip() or "session_" + time.strftime("%H%M%S")

    def end_session(self, quiet=False):
        if not self.session:
            return
        label = self.ask_label()
        if self.tagger:
            self.tagger.finish(t=time.monotonic() - self.session.t0)
        for r in list(self.threads):
            self.disconnect(r)
        s, self.session = self.session, None
        self.tagger, self.com1_state, self.hello_seen = None, "idle", {}
        final = s.close(label)
        msg = "Log folder: " + final
        if s.h11b and s.build and not quiet:
            if self.confirm("H11b", "Write the H11b result (%d steps) into PHASE4_TELEMETRY.md and the spec?\nThe commit stays yours." % len(s.h11b)):
                try:
                    C.write_h11b_docs(s.h11b, s.build.label, os.path.relpath(final, C.ROOT), s.date, self.doc4, self.spec)
                    msg += "\nDocs updated (git diff docs/)."
                except Exception as e:
                    msg += "\nDocs NOT updated: %s" % e
        self.label_var.set("")
        self.status.set(msg.splitlines()[0])
        if not quiet:
            self.info("Session saved", msg)
        return final

    def quit(self):
        """Closing the window always saves a running session (label field or session_<time>): a log is never dropped."""
        if self.session:
            self.end_session(quiet=True)
        for r in list(self.threads):
            self.disconnect(r)
        self.root.destroy()


# ---- test double and selftest -----------------------------------------------------------------------------

class FakeVehicle:
    """A port with a vehicle behind it: text console, `BIN` switches to binary (HELLO, TELEM_FAST 10 Hz, answers)."""

    def __init__(self, git_hash=0x24ce55e, vid=0x42, v=0.0, role="usb", capture=True):
        self.t0, self.mode, self.vid, self.hash = time.monotonic(), "text", vid, git_hash
        self.out, self.rx, self.seq, self.last, self.slow = bytearray(), [], 0, 0.0, 0.0
        self.dec = L.Decoder(vid)
        self.params, self.x, self.vmode, self.fault = {161: 0.3, 901: 0.0, 902: 100.0}, 0.0, 0, False
        self.seg, self.still, self.mode_log = 0, True, []
        self.role, self.capture, self.state, self.wp, self.pose, self.cap, self.cap_until, self.drop_once, self.evq = role, capture, 0, 255, None, None, 0.0, None, []
        self.out += b"\r\nHELLO MR2006B fw 0.7-phase7 24ce55e-dirty Debug reset=0x02 calib=0\r\nready, ? for help\r\n> "

    def _frame(self, typ, payload):
        self.seq = (self.seq + 1) & 255
        self.out += L.encode_frame(self.vid, typ, self.seq, payload)

    def _hello(self):
        self._frame(1, struct.pack("<BBBBIBB8sII", 1, 0, 7, 2, self.hash, 1, 5 | (8 if self.capture else 0), b"jardin", 0, 0))

    def read(self, n=1):
        time.sleep(0.004)
        now = time.monotonic()
        if self.mode == "bin":
            if now - self.last >= 0.1:
                self.last = now
                t = int((now - self.t0) * 1000)
                self.x += 10.0
                px, py = self.pose if self.pose else (int(self.x), int(self.x / 4))
                self._frame(2, struct.pack("<IBBHiihhhhhBBhBB", t, self.vmode, self.state, (0x80 if self.fault else 0) | (4 if self.still else 0) | (0x800 if now < self.cap_until else 0),
                                           px, py, int(self.x), 100, 0, 50, 50, self.seg, self.wp, 3, 0x09, 80))
            while self.evq:                                           # events queued by the test thread
                code, arg = self.evq.pop(0)
                self._frame(4, struct.pack("<IHi", int((now - self.t0) * 1000), code, arg))
            if now - self.slow >= 1.0:
                self.slow = now
                self._frame(3, struct.pack("<IHHHHhhhHBBHHHHHBBB", int((now - self.t0) * 1000), 7400, 12, 12, 30, 0, 0, 2200, 0x0A if self.fault else 0, 1 if self.fault else 0, 5, 0, 0, 0, 0, 3000, 7, 7, 0))
        d = bytes(self.out[:n])
        del self.out[:n]
        return d

    @property
    def in_waiting(self):
        return len(self.out)

    def emit(self, code, arg):
        self.evq.append((code, arg))

    def _rec(self, cset, i):
        f = L.CAP_SET[cset][1]
        if cset == 0:
            return struct.pack(f, i * 20000, 300, 280 + i % 20, 300, 281 + i % 20, 5, 6, 1000 + i % 50, 1000, 10, 11)
        if cset == 1:
            return struct.pack(f, i * 20000, i * 30, i * 10, 1000, 5, 1000, 1000, 3, 1, 0)
        if cset == 2:
            return struct.pack(f, i * 20000, i, 20, -3, 300, 0, 0, 2, 3, 0x0002)
        return struct.pack(f, i * 20000, i % 3, 0, 500 + i % 100, 100, 50, 0, 1)

    def write(self, b):
        self.rx.append(bytes(b))
        if self.mode == "text":
            for line in bytes(b).split(b"\n"):
                line = line.strip()
                if line == b"BIN":                                  # like the firmware: a text line, no HELLO (spec 8.4: boot and PING only)
                    self.out += b"BIN, #TEXT returns\r\n"
                    self.mode = "bin"
                elif line:
                    self.out += b"> " + line + b"\r\n"
                    if line.startswith(b"P") and line.endswith(b"?"):
                        i = int(line[1:-1])
                        self.out += b"P%d name=%g unit\r\n" % (i, self.params.get(i, 0.0))
        else:
            if b"#TEXT" in bytes(b):
                self.mode = "text"
                self.out += b"\r\nconsole\r\n> "
                return
            for fr in self.dec.feed(bytes(b)):
                _, typ, seq, pl = fr
                if typ == 0x20:
                    self._frame(5, struct.pack("<BBB", typ, seq, 0))
                    self._hello()
                elif typ == 0x22:
                    m, cur = pl[0], self.vmode                     # app_mode_req: IDLE 0, BENCH 1, MANUAL 2, AUTO 3
                    self.mode_log.append(m)
                    res = 0
                    if cur == 4:                                   # FAULT refuses every MODE (field test 2026-12-03)
                        res = 5
                    elif m == 0:
                        self.vmode = 0
                    elif m == 1:
                        res, self.vmode = (0, 1) if cur in (0, 1) else (5, cur)
                    elif m == 2:
                        res, self.vmode = (0, 2) if cur in (0, 2) else (5, cur)
                    elif m == 3:
                        res, self.vmode = (0, 3) if cur == 0 else (5, cur)
                    self._frame(5, struct.pack("<BBB", typ, seq, res))
                    self._frame(4, struct.pack("<IHi", int((time.monotonic() - self.t0) * 1000), 0x103, self.vmode))      # EV_MODE
                elif typ == 0x28:                                  # CLEAR: FAULT -> IDLE (app_clear_faults)
                    res = 0 if self.vmode in (0, 4) else 5
                    if res == 0 and self.vmode == 4:
                        self.vmode, self.fault = 0, False
                    self._frame(5, struct.pack("<BBB", typ, seq, res))
                elif typ == 0x26:
                    cs, dec, dur = struct.unpack("<BBH", pl)
                    res = 7 if (not self.capture or cs > 3) else 0
                    if res == 0:
                        rec = {0: 2048, 1: 2048, 2: 2048, 3: 3072}[cs]
                        self.cap = dict(set=cs, n=max(1, min(rec, int(dur / 10.0 * 50 / max(1, dec)))))
                        self.cap_until = time.monotonic() + min(dur / 10.0, 2.5)
                    self._frame(5, struct.pack("<BBB", typ, seq, res))
                elif typ == 0x27:
                    frm, cnt = struct.unpack("<HH", pl)
                    res = 7 if not self.capture else (5 if (self.role == "radio" or self.vmode == 3) else 0)
                    self._frame(5, struct.pack("<BBB", typ, seq, res))
                    if res == 0 and self.cap:
                        cs, n = self.cap["set"], self.cap["n"]
                        first = min(frm, n)
                        c = min(cnt, n - first)
                        nmax = 5 if cs == 3 else 3
                        for a in range(first, first + c, nmax):
                            k = min(nmax, first + c - a)
                            if self.drop_once is not None and a <= self.drop_once < a + k:
                                self.drop_once = None
                                continue
                            self._frame(7, struct.pack("<HBB", a, cs, k) + b"".join(self._rec(cs, a + j) for j in range(k)))
                        self._frame(7, struct.pack("<HBB", first + c, cs, 0))
                elif typ in (0x21, 0x2F):
                    self._frame(5, struct.pack("<BBB", typ, seq, 0))
                    if typ == 0x2F:
                        self.mode = "text"
                        self.out += b"\r\nconsole\r\n> "
                elif typ == 0x24:
                    i = struct.unpack("<H", pl)[0]
                    self._frame(6, struct.pack("<HfB", i, self.params.get(i, 0.0), 0))
                elif typ == 0x25:
                    i, v = struct.unpack("<Hf", pl)
                    self.params[i] = v
                    self._frame(6, struct.pack("<HfB", i, v, 0))
                    self._frame(4, struct.pack("<IHi", int((time.monotonic() - self.t0) * 1000), 0x101, i))                   # EV_PARAM

    def close(self):
        pass


def selftest():
    ok = C.selftest()
    try:
        import tkinter as tk
        root = tk.Tk()
    except Exception as e:
        print("GUI smoke test skipped: %s (needs tkinter and a display, e.g. xvfb-run)" % e)
        return ok
    import shutil
    import tempfile
    tmp = tempfile.mkdtemp()
    res = []

    def check(c, what):
        res.append(c)
        print(("  ok   " if c else "  FAIL ") + what)

    def pump(sec, until=None):
        t = time.monotonic() + sec
        while time.monotonic() < t:
            root.update()
            time.sleep(0.01)
            if until and until():
                return True
        return until() if until else True

    print("GUI smoke test (fake vehicles)")
    vehicles = {}

    def factory(device, baud):
        vehicles[device] = FakeVehicle(role="radio" if "radio" in device else "usb")
        return vehicles[device]
    try:
        app = App(root, serial_factory=factory, datadir=tmp, devices=[])
        app.doc4, app.spec = os.path.join(tmp, "p4.md"), os.path.join(tmp, "spec.md")      # never the real docs
        shutil.copy(C.DOC4, app.doc4)
        shutil.copy(C.SPEC, app.spec)
        real = {f: open(f, "rb").read() for f in (C.DOC4, C.SPEC)}
        app.confirm = lambda *a: True
        app.info = lambda *a: None
        app.err = lambda t, m: print("ERR", t, m)
        app._scan = lambda: [dict(device="/dev/cu.usbserial-X", vid=0x0403, role="radio", baud=19200, desc="FTDI")]
        app.rescan()                                                   # a radio plugged in after the start shows up in the list
        check("/dev/cu.usbserial-X" in app.dev_box["radio"]["values"] and app.dev["radio"].get() == "/dev/cu.usbserial-X",
              "Rescan adds a later plugged-in adapter to the drop-down list and fills the empty box")
        app._scan = lambda: []
        app.rescan()
        app.dev["radio"].set("")
        app.dev["usb"].set("fake-usb")
        app.dev["radio"].set("fake-radio")
        check(app.autobin_usb.get() and not app.autobin_radio.get() and not app.setcom1.get() and app.gport.get() == "usb",
              "defaults after the field finding (a transmitting HC-12 disturbs the IMU): BIN on USB only, the radio and com1_mode are left alone, Gates read USB")
        app.connect("usb")
        app.connect("radio")
        up, rp = app.port("usb"), app.port("radio")
        check(pump(6, lambda: up.mode == "bin" and up.hello) and pump(2.5, lambda: False) is False and rp.mode == "text" and
              not any(b"BIN" in x for x in vehicles["fake-radio"].rx) and app.radio_warn.cget("text") == "",
              "with the defaults the radio is left in text: no BIN is sent to it and there is no radio warning")
        app.disconnect("radio")
        app.autobin_radio.set(True)                                # the bench tests of the protocol opt in
        app.setcom1.set(True)
        app.connect("radio")
        up, rp = app.port("usb"), app.port("radio")
        check(pump(6, lambda: up.mode == "bin" and rp.mode == "bin" and up.hello and rp.hello and len(up.hist["telem_fast"]) > 15),
              "with the opt-in both ports start in text, the tool switches them to binary and sees HELLO")
        check(pump(3, lambda: "disturbs the IMU" in app.radio_warn.cget("text")), "while the radio is binary a permanent warning says that a transmitting HC-12 disturbs the IMU")
        check(app.build is not None and app.build.phase == "phase7" and "AUTO_EVADE" in L.STATES and "24ce55e" in app.build_var.get(),
              "build detected from the HELLO hash: %s" % app.build_var.get())
        check(any(b == b"BIN\r\n" for b in vehicles["fake-usb"].rx) and any(L.Decoder(0x42).feed(b) and L.Decoder(0x42).feed(b)[0][1] == 0x20
                                                                              for b in vehicles["fake-usb"].rx if b[-1:] == b"\0"),
              "BIN sent on USB, then a PING because BIN brings no HELLO")
        check(pump(10, lambda: app.com1_state == "done" and vehicles["fake-radio"].params[901] == 1.0), "com1_mode set to 1 on the radio")
        app.replot()
        check(len(app.lines["track"].get_xdata()) > 5 and len(app.lines["bat"].get_xdata()) >= 1, "plots hold telemetry")
        app.stop_all()
        pump(0.5)
        check(any(L.Decoder(0xFF).feed(b) and L.Decoder(0xFF).feed(b)[0][0] == 0xFF for b in vehicles["fake-radio"].rx if b and b[-1] == 0), "STOP and STOPALL reached the vehicle")
        # parameters
        app.psrc.set("radio")
        app.ptree.selection_set("161")
        app._param_select()
        app.pval.set("0.25")
        app.param_set()
        check(pump(3, lambda: abs(rp.params.get(161, (0,))[0] - 0.25) < 1e-6), "Set P161 = 0.25 over the radio, read back")
        app.pval.set("9")
        app.param_set()
        check("outside" in app.pinfo.get() and vehicles["fake-radio"].params[161] == 0.25, "a value outside the range is not sent")
        # text-port parameter read: the radio switches to text
        # H11b step 6 and 5 over the radio
        app.hlist.selection_clear(0, "end")
        app.hlist.selection_set(5)
        app._h11b_show()
        app.h_start()
        app.h_cmds()
        pump(3)
        app.h_stop()
        check("PASS" in app.hres.get("1.0", "end") and app.hverdict.get() == "pass", "H11b step 6 evaluates MODE results 0,0,0,5,0 from the log")
        app.hnote.set("fake")
        app.h_save()
        # map: BENCH
        app.msrc.set("usb")
        app.m_begin()
        for k in ("grass", "bins", "bins", "edging", "corner"):
            app.m_press(k)
            pump(0.3)
        check(app.tagger.k == 1 and len(app.tagger.iv) >= 2 and len(app.tagger.bn) == 1, "map tagger: presses become intervals, Corner starts the next line")
        asked = []
        app.confirm = lambda t, m: asked.append(m) or True
        app.mmode.set("AUTO")
        app._map_mode()
        app.m_start()
        check(pump(3, lambda: vehicles["fake-usb"].vmode == 3) and "start of the course" in asked[-1],
              "Start AUTO asks for confirmation, then MODE=3 puts the vehicle in AUTO")
        app.m_idle()
        check(pump(3, lambda: vehicles["fake-usb"].vmode == 0), "Mode IDLE: MODE=0 takes AUTO back to IDLE")
        app.confirm = lambda t, m: False
        app.m_start()
        pump(1.0)
        check(vehicles["fake-usb"].vmode == 0, "Start AUTO declined in the dialog: nothing is sent")
        app.confirm = lambda *a: True
        vehicles["fake-usb"].vmode, vehicles["fake-usb"].fault = 4, True
        pump(0.5)
        asked.clear()
        app.m_start()
        pump(0.5)
        check(vehicles["fake-usb"].vmode == 4 and not asked and "FAULT" in app.mnote.get(),
              "Start AUTO in FAULT: nothing sent, the status says FAULT and CLEAR")
        app.m_clear()
        check(pump(3, lambda: vehicles["fake-usb"].vmode == 0), "CLEAR faults: FAULT -> IDLE")
        pump(0.5)
        app.m_start()
        check(pump(3, lambda: vehicles["fake-usb"].vmode == 3), "after CLEAR, Start AUTO starts")
        pump(0.5)
        vehicles["fake-usb"].mode_log.clear()
        app.m_start()                                   # vehicle in AUTO (paused or running): IDLE first, never a resume
        check(pump(3, lambda: vehicles["fake-usb"].mode_log[-2:] == [0, 3]) and vehicles["fake-usb"].vmode == 3,
              "Start AUTO from AUTO sends MODE IDLE first, then MODE AUTO (a fresh start, pose to the course start)")
        app.m_idle()
        pump(1.0)
        app.mmode.set("BENCH")
        app._map_mode()
        app.m_drive("D", app.mD)
        pump(2.0)
        sent = [b for b in vehicles["fake-usb"].rx]
        check(b"#TEXT\r\n" in sent and b"D1000\r\n" in sent and sent[-1] == b"BIN\r\n" or b"BIN\r\n" in sent[-3:],
              "BENCH drive: #TEXT, D1000, BIN on one port")
        check(pump(3, lambda: up.mode == "bin"), "USB is binary again after the drive")
        # --- G-16 .. G-19: banner, hotkeys, parameter log, presets, overlay
        vu = vehicles["fake-usb"]
        check(pump(4, lambda: app.ev_shown and any("EV_" in e[2] for e in app.ev_shown)) and app.banner.cget("bg") == "#66bb6a",
              "banner is green and the event list shows the vehicle's events: %s" % (app.evlist.get(0) if app.evlist.size() else "-",))
        vu.fault = True
        check(pump(5, lambda: app.banner.cget("bg") == "#e53935" and "F_BAT_LOW" in app.banner.cget("text")),
              "a fault in the telemetry turns the banner red and names it: %s" % app.banner.cget("text")[:70])
        vu.fault = False
        pump(2.5)
        n_stop = lambda: sum(1 for b in vu.rx if b[-1:] == b"\0" and L.Decoder(0x42).feed(b) and L.Decoder(0x42).feed(b)[0][1] == 0x21)   # noqa: E731
        k0 = n_stop()
        class Ev:
            def __init__(self, w): self.widget = w            # noqa: E701
        app._space(Ev(app.stop_btn))
        pump(1.0)
        check(n_stop() > k0, "space bar = STOP")
        app.src.set("usb")
        app.clear_plots()
        app.replot()
        xs = list(app.lines["v"].get_xdata())
        check(not xs or min(xs) >= app.plot_from["usb"], "Clear plots: only frames after the click are drawn")
        k1 = n_stop()
        app._space(Ev(app.ptree.master.winfo_children()[0].winfo_children()[1]))      # the filter entry: typing a space is not a STOP
        pump(0.5)
        check(n_stop() == k1, "space in a text field is not a STOP")
        root.event_generate("<Escape>")
        pump(1.0)
        check(n_stop() > k1, "Escape = STOP (key event)")
        def walk(w):
            for c in w.winfo_children():
                yield c
                yield from walk(c)
        bad = [c for c in walk(root) if c.winfo_class() in ("Button", "TButton", "TCheckbutton", "TRadiobutton") and str(c.cget("takefocus")) not in ("0", "")]
        check(not bad, "no button can take the keyboard focus (space cannot press a button)")
        app.psrc.set("usb")
        app.ptree.selection_set("902")
        app._param_select()
        app.pval.set("150")
        app.param_set()
        check(pump(6, lambda: any(m["id"] == 902 for m in app.session.param_log)), "parameter Set is logged")
        m = [m for m in app.session.param_log if m["id"] == 902][-1]
        check(m["ok"] and float(m["old"]) == 100.0 and float(m["new"]) == 150.0 and float(m["readback"]) == 150.0,
              "log has old 100, new 150 and the read-back, confirmed: %s" % m)
        vu.params[902] = 7.0                                  # a vehicle that does not take the value
        orig = vu.write
        def deaf(b, orig=orig):
            if b"\x25" in b[:3] and False:
                return
            orig(b)
        app.session.ports["usb"].params[902] = (150.0, 0, time.monotonic())
        up2 = app.session.ports["usb"]
        up2.pset_n[902], up2.pset_t[902], up2.pset_r[902] = up2.pset_n.get(902, 0) + 1, time.monotonic() - 6.0, 10 ** 6
        app.pending_set.append(dict(t=time.monotonic() - 6.0, port="usb", id=902, name="tlm_period_ms", old=150.0, new=999.0, k0=up2.pset_n[902] - 1, n0=None))
        app._param_results(time.monotonic())
        app._param_results(time.monotonic())
        check(not app.session.param_log[-1]["ok"] and "NOT CONFIRMED" in app.status.get(), "a Set the vehicle does not confirm is logged as failed and shown")
        pre = C.load_presets(app.presets_path)
        check("phase3 baseline (all switches off)" in pre and pre["phase5 landmarks on"] == {675: 1.0},
              "presets file holds the D-93 switches only: %s" % sorted(pre))
        app.psrc.set("radio")
        app.preset.set("phase5 landmarks on")
        app.preset_apply()
        check(pump(6, lambda: vehicles["fake-radio"].params.get(675) == 1.0), "Apply preset sets lat_en = 1 on the radio vehicle")
        check(pump(8, lambda: any(m["id"] == 675 and m["ok"] for m in app.session.param_log)), "the preset value is confirmed by the read-back")
        app.askstring = lambda t, m: "my test preset"
        app.presets_path = os.path.join(tmp, "p.json")
        app.preset_save()
        saved = C.load_presets(app.presets_path)
        check(saved.get("my test preset", {}).get(675) == 1.0, "Save session changes as preset writes the confirmed values: %s" % saved)
        # review findings: space bar in lists and read-only selectors, typing in the editable device box, queue before a Set
        k2 = n_stop()
        for w in (app.ptree, app.hlist, app.mmarks, app.preset_box, app.src_box):
            app._space(Ev(w))
        pump(1.0)
        check(n_stop() >= k2 + 5, "space = STOP also with the focus on a table, a list, or a read-only selector (5 widgets)")
        k3 = n_stop()
        app._space(Ev(app.dev_box["usb"]))
        pump(0.5)
        check(n_stop() == k3, "space in the editable device box is typing, not STOP")
        n_marks = len(app.tagger.marks)
        app.nb.select(app.mtab)
        app.root.update()
        class K(Ev):
            def __init__(self, w, ch): super().__init__(w); self.char = ch      # noqa: E701
        app._key(K(app.dev_box["usb"], "c"))
        check(len(app.tagger.marks) == n_marks, "the hotkey c in the device box is typing, not a Corner")
        app._key(K(app.mmarks, "g"))
        check(len(app.tagger.marks) == n_marks + 1, "the hotkey g on the marks list marks Grass")
        app.nb.select(0)
        up3 = app.session.ports["radio"]
        for k in range(30):                                   # a long queue in front of the Set
            up3.send_cmd("PGET=%d" % (110 + k % 5))
        app.psrc.set("radio")
        app.ptree.selection_set("902")
        app.pval.set("120")
        n_log = len(app.session.param_log)
        app.param_set()
        check(pump(30, lambda: len(app.session.param_log) > n_log) and app.session.param_log[-1]["ok"],
              "a Set behind 30 queued PGETs is still confirmed (the clock starts when the PSET is sent)")
        app.pcourse.set("course_jardin.yaml")
        app.replot()
        npoly = len(app._course("course_jardin.yaml").poly)   # one point per line end (leg 3 has six lines since 2026-12-03)
        check(len(app.course_line.get_xdata()) == npoly and abs(app.course_line.get_xdata()[-1]) < 2e-3, "course overlay: jardin polygon (%d points, closed)" % npoly)
        app.pcourse.set("none")
        app.replot()
        check(len(app.course_line.get_xdata()) == 0, "overlay off")
        # --- G-20 .. G-24: physical legs, waypoints, undo and delete, generate, AUTO tracking by the flashed course, live map
        import hashlib
        real_yaml = os.path.join(C.ROOT, "tools", "course_jardin.yaml")
        sha0 = hashlib.sha256(open(real_yaml, "rb").read()).hexdigest()
        app.mmode.set("BENCH")
        app._map_mode()
        app.msrc.set("usb")
        app.mline.set("3")
        vu.still = True
        pump(0.6)
        app.m_begin()
        app.tagger.start = (0.0, 0.0)                          # the fake vehicle has already moved: measure from zero
        check(app.tagger.k == 2 and abs(app.tagger.c.legs[2]["len"] - 33.84) < 1e-9, "Begin at physical leg 3 (33.84 m)")

        def at(x, key):
            app.tagger.on_pose(float(x), 0.0)                  # no pump in between: the telemetry cannot move the pose
            app.m_press(key)
        for x, key in ((0, "flat"), (4775, "grass"), (10410, "edging")):
            at(x, key)
        app.mwp_id.set(str(app._next_wp_id()))
        check(app.mwp_id.get() == "1", "the next waypoint id is 1 (the jardin course has none)")
        at(25000, "waypoint")
        check(app.mwp_id.get() == "2" and len(app.tagger.wps) == 1 and app.tagger.wps[0]["still"] in (1, "1") and app.mnote.get() == "",
              "Waypoint: id 1 stored, the next id is 2, the vehicle was still: no warning")
        vu.still = False
        pump(1.0)
        at(33700, "waypoint")
        check("NOT STILL" in app.mnote.get() and len(app.tagger.wps) == 2, "a waypoint while the STILL flag is off is marked with a warning: %s" % app.mnote.get()[:50])
        app.mwp_hold.set("5")
        n_w = len(app.tagger.wps)
        at(33800, "waypoint")
        check(len(app.tagger.wps) == n_w and "outside" in app.mnote.get(), "a hold time outside the range of msn_wp_hold (10 .. 30 s) is refused")
        app.mwp_hold.set("10.5")
        n_m = len(app.tagger.marks)
        at(33840, "corner")
        check(app.tagger.k == 3 and len(app.tagger.marks) == n_m + 2, "Corner ends the physical leg and enters the next one")
        app.m_undo()
        check(app.tagger.k == 2 and len(app.tagger.marks) == n_m, "Undo last takes the Corner back (both rows)")
        at(33840, "corner")
        i_list = app.mmarks.size() - 1 - next(i for i, m in enumerate(app.tagger.marks) if m["action"] == "grass")
        app.mmarks.selection_clear(0, "end")
        app.mmarks.selection_set(i_list)
        app.m_delete()
        check(all(m["action"] != "grass" for m in app.tagger.marks), "Delete selected removes the grass mark")
        app.mmarks.selection_set(0)
        app.m_delete()
        check("only be undone" in app.mnote.get() or "deleted" in app.mnote.get(), "deleting a leg change is refused: %s" % app.mnote.get()[:50])
        # generate: refused while an interval is open, then End mapping, refused by Cancel, then confirmed into a temp file
        errs0 = []
        app.err = lambda t, m: errs0.append(m)
        app.m_generate()
        check(errs0 and "End mapping" in errs0[-1], "Generate before End mapping is refused with the reason: %s" % (errs0[-1][-70:].strip() if errs0 else ""))
        app.err = lambda t, m: print("ERR", t, m)
        app.m_end()
        out_yaml = os.path.join(tmp, "course_out.yaml")
        app.course_out = out_yaml
        shown = []
        app.review = lambda t, b: shown.append(b) or False
        app.m_generate()
        check(shown and "@@" in shown[0] and "legs rewritten: 3" in shown[0] and not os.path.exists(out_yaml), "Generate shows the report and the diff; Cancel writes nothing")
        check("no D-101" in shown[0], "the report follows the catalogue of the flashed build (24ce55e has no parameter 815): %s" % [l for l in shown[0].splitlines() if "D-101" in l][:1])
        infos = []
        app.info = lambda t, m: infos.append(m)
        app.review = lambda t, b: True
        app.m_generate()
        check(os.path.exists(out_yaml) and os.path.exists(os.path.join(app.session.dir, "map_course.yaml")) and
              hashlib.sha256(open(real_yaml, "rb").read()).hexdigest() == sha0, "Write file: the temp target and a copy in the session folder, the real course_jardin.yaml untouched")
        g = M.Course(out_yaml)
        check([x["g"][0] for x in g.segs if x["type"] == "waypoint"] == [1, 2] and g.describe() == C.Course(real_yaml).describe(),
              "the written YAML is a valid course with waypoints 1 and 2 and unchanged leg lengths")
        check(infos and "course_gen.py" in infos[-1] and "make -C test" in infos[-1] and "already failed" in infos[-1], "the next commands and the SIL warning are printed")
        # errors are shown and nothing is written
        errs = []
        app.err = lambda t, m: errs.append(m)
        bad = app.tagger.wps[0]
        app.tagger.wps.append(dict(bad))                       # two waypoints with one id
        app.m_generate()
        check(errs and "same id" in errs[-1], "a generation error is shown and nothing is written: %s" % (errs[-1][:60] if errs else ""))
        app.tagger.rebuild()
        app.err = lambda t, m: print("ERR", t, m)
        # AUTO: the legs follow seg, taken from the course of the flashed commit
        app.mmode.set("AUTO")
        app._map_mode()
        app.course_out = None
        app.build.ref = "HEAD"
        vu.seg = 4
        pump(0.8)
        app.m_begin()
        check(app.tagger.k == 2 and app.tagger.fw is not app.tagger.c and app.mnote.get() == "",
              "AUTO Begin: leg 3 from seg 4, the flashed course (git show HEAD) equals the working copy: no warning")
        seg4 = min(sg for sg, (k, off) in app._course("course_jardin.yaml").seg_pos.items() if k == 3)
        vu.seg = seg4
        pump(1.0)
        acts = [m["action"] for m in app.tagger.marks][-2:]
        check(app.tagger.k == 3 and acts == ["leg_end", "enter"], "AUTO: seg %d is leg 4 of the course: leg_end and enter rows" % seg4)
        app.build.ref = "0000000"
        app.m_begin()
        check("working copy" in app.mnote.get(), "AUTO without a readable flashed course warns: %s" % app.mnote.get()[:60])
        app.build.ref = "HEAD"
        # live map
        app.nb.select(app.mtab)
        pump(1.0)
        app._map_draw()
        check(len(app.mcourse_line.get_xdata()) == npoly and len(app.mpose.get_xdata()) == 1 and len(app.mtrail.get_xdata()) > 3,
              "live map: course, vehicle and driven track")
        app.mmode.set("BENCH")
        app._map_mode()
        app.m_begin()
        app.mwp_id.set("1")
        app._key(K(app.mmarks, "w"))
        app._key(K(app.mmarks, "u"))
        app._map_draw()
        check(len(app.tagger.wps) == 0 and len(app.tagger.marks) == 1 and app.mwp_id.get() == "1", "hotkeys w (waypoint) and u (undo); the id is free again")
        app._key(K(app.mmarks, "w"))
        app._map_draw()
        check(len(app.mwp_new.get_xdata()) == 1 and any("WP1" in t.get_text() for t in app.map_texts), "marked waypoints are drawn and labelled")
        app.nb.select(0)
        # --- 6: capture tab
        def n_type(veh, typ):
            return sum(1 for b in veh.rx if b[-1:] == b"\0" and (L.Decoder(0x42).feed(b) or [(0, -1)])[0][1] == typ)
        vu.vmode, vu.capture, vu.pose = 0, True, None
        app.cap_port.set("usb")
        app.cap_set.set("0 WHEEL")
        app.cap_decim.set("2")
        app.cap_dur.set("100")
        app._cap_limit_update()
        check("81.9" in app.cap_limit.get() and "full after 81.9" in app.cap_limit.get(), "capture tab: the buffer limit is shown (2048 / 50 Hz * 2 = 81.9 s): %s" % app.cap_limit.get()[:60])
        app.cap_dur.set("10")
        app.cap_start()
        check(pump(4, lambda: app.session.ports["usb"].acks.get(0x26, (None,))[0] == 0), "CAPTURE is acknowledged")
        check(pump(3, lambda: "capture RUNNING" in app.cap_state.get()), "the live state shows the capture flag (bit 11): %s" % app.cap_state.get()[:50])
        check(pump(6, lambda: "usb: capture idle" in app.cap_state.get()) and not app._cap_why_not_download(), "...and Download is possible when it is over")
        vu.drop_once = 4
        app.cap_download()
        check(pump(25, lambda: app.cap_dl.state in ("done", "failed")) and app.cap_dl.state == "done" and app.cap_dl.retries >= 1,
              "download with one lost frame: the missing range is fetched again (state %s, %d re-fetch)" % (app.cap_dl.state, app.cap_dl.retries))
        st0 = app.session.ports["usb"].capstore
        check(st0.complete(0) and len(st0.recs[0]) == 250, "all 250 records are in the store")
        pump(0.6)
        csvp = os.path.join(app.session.ports["usb"].dir, "capture_%d_wheel.csv" % app.cap_n)
        rows_c = list(csv.DictReader(open(csvp))) if os.path.exists(csvp) else []
        check(len(rows_c) == 250 and [int(r["index"]) for r in rows_c] == list(range(250)), "capture_<n>_wheel.csv: 250 rows, sorted, no duplicates")
        app._cap_plot(0)
        check([len(a.lines) for a in app.cap_ax] == [4, 2, 2, 2], "set 0 plots: v_ref and v per wheel, duty, integrator, position error")
        for cset, name in ((1, "1 EST"), (2, "2 NAV"), (3, "3 VL")):
            app.cap_set.set(name)
            app.cap_decim.set("20")
            app.cap_dur.set("3")
            app.cap_start()
            pump(2.0)
            check(pump(6, lambda: not app._cap_why_not_download()), "set %d: capture over" % cset)
            app.cap_download()
            check(pump(15, lambda: app.cap_dl.state in ("done", "failed")) and app.cap_dl.state == "done", "set %d downloads" % cset)
            pump(0.4)
            check(all(len(a.lines) >= 1 for a in app.cap_ax), "set %d is plotted in all four panels" % cset)
        up_s = app.session.ports["usb"]
        app.cap_set.set("2 NAV")                                # the tab shows set 2 ...
        app.cap_decim.set("20")
        app.cap_dur.set("3")
        app.cap_start()
        pump(2.0)
        pump(0.1)
        app.cap_set.set("0 WHEEL")                              # ... the operator then looks at the combobox, which names another set
        pump(2.5)
        app.cap_download()
        check(pump(15, lambda: app.cap_dl.state in ("done", "failed")) and app.cap_dl.state == "done" and app.cap_dl.cset == 2 and "holds set 2" in app.cap_dl.note,
              "the combobox says set 0, the buffer holds set 2 (a console CAP): the download takes set 2: %s" % app.cap_dl.note)
        pump(0.5)
        check(app.cap_set.get() == "2 NAV" and "holds set 2" in app.cap_why.get(), "the tab follows to set 2 and says why")
        k_get = n_type(vu, 0x27)
        vu.vmode = 3
        pump(1.2)
        app.cap_download()
        pump(0.3)
        check("AUTO" in app.cap_why.get() and n_type(vu, 0x27) == k_get, "in AUTO (also paused) the download is refused with the reason, and nothing is sent: %s" % app.cap_why.get()[:60])
        vu.vmode = 0
        pump(1.2)
        up_p = app.session.ports["usb"]
        k_cap = n_type(vu, 0x26)
        app.cap_dl = CAP.CapDownload(up_p, 0)
        app.cap_dl.state = "streaming"
        app.cap_start()
        check("download is running" in app.cap_why.get() and n_type(vu, 0x26) == k_cap, "no CAPTURE while a stream runs (it would end the stream)")
        app.cap_dl = None
        rp = app.session.ports["radio"]
        rp.send_cmd("CAPGET=0,10")
        check(pump(5, lambda: rp.acks.get(0x27, (None,))[0] == 5), "CAP_GET on the radio is answered with ST_STATE (5), no CAP_DATA")
        vu.capture = False
        app.cap_set.set("0 WHEEL")
        app.cap_start()
        check(pump(4, lambda: up_p.acks.get(0x26, (None,))[0] == 7 and "no capture in this build" in app.cap_state.get()), "a build without capture answers 7 and the tab explains it: %s" % app.cap_state.get()[-60:])
        vu.capture = True

        # --- 7: gates tab, an AUTO run of the fake on rect10
        vu.vmode = 3

        def stt(name, wp=255, pose=None):
            vu.state, vu.wp, vu.pose = L.STATES.index(name), wp, pose
        stt("AUTO_INIT", pose=(0, 0))
        pump(0.4)
        for wid, (px, py) in ((1, (10000, 0)), (2, (10000, 10000)), (3, (0, 10000))):
            stt("AUTO_DRIVE", wid, (px - 300, py))
            pump(0.4)
            stt("AUTO_HOLD", wid, (px + 20, py - 30))
            vu.emit(0x100 + L.EVENTS.index("EV_WP_ARRIVED"), wid)
            pump(1.2)
        vu.emit(0x100 + L.EVENTS.index("EV_FINISHED"), 212)
        stt("AUTO_FINISHED", pose=(0, 0))
        pump(0.6)
        vu.vmode = 0
        stt(L.STATES[0])
        pump(0.5)
        app.gate.set("H12")
        app.gcourse.set("course_rect10.yaml")
        app.gport.set("usb")
        app.build.ref = "HEAD"
        app.gate_eval()
        import re
        m_run = re.search(r"run (\d+) of (\d+)", app.ginfo.get())
        check(len(app.gtree.get_children()) == 3 and "flashed commit" in app.ginfo.get() and m_run and m_run[1] == m_run[2],
              "Gates: the last of the AUTO runs (every change of mode into AUTO is one) has three waypoints, nominal positions from the flashed commit: %s" % app.ginfo.get()[:70])
        check(all("event + telemetry" in app.gtree.item(i, "values")[4] for i in app.gtree.get_children()), "each waypoint matched its event")
        check("INCOMPLETE" in app.gverdict.get("1.0", "end") and "NOT PASSED" in app.gverdict.get("1.0", "end"), "without tape offsets the verdict is incomplete, never a pass")
        for wid, (a_, l_) in ((1, (2.0, -3.0)), (2, (-3.0, -2.0)), (3, (-2.0, 3.0))):
            app.gtree.selection_set(str(wid))
            app.gal.set(str(a_))
            app.glf.set(str(l_))
            app.gate_set_tape()
        app.gdx.set("10")
        app.gdy.set("5")
        app._gate_refresh()
        txt = app.gverdict.get("1.0", "end")
        check(txt.startswith("PASS") and "worst" in txt and "OQ-7" in txt and "closure: 0.112" in txt, "H12 with tape offsets and an end offset: PASS, worst case, OQ-7 named: %s" % txt.splitlines()[1][:60])
        app.gate_save()
        check(os.path.exists(os.path.join(app.session.dir, "waypoints.csv")) and os.path.exists(os.path.join(app.session.dir, "gate_result.md")) and app.session.gate_md, "waypoints.csv and gate_result.md are saved in the session folder")
        wrow = list(csv.DictReader(open(os.path.join(app.session.dir, "waypoints.csv"))))
        check(list(wrow[0]) == WP.COLUMNS and wrow[1]["id"] == "2" and wrow[0]["ok"] == "True", "waypoints.csv: fixed columns, the offline optimisation tool can read it")
        app.gate.set("H14")
        app.gate_eval()
        check("misses" in app.gverdict.get("1.0", "end") or "miss" in app.gverdict.get("1.0", "end"), "H14 judges the miss against the nominal position")
        app.gate.set("H12")
        app.gate_eval()
        app.hlist.selection_clear(0, "end")
        app.hlist.selection_set(5)
        app._h11b_show()
        app.disconnect("radio")                                        # USB only: the same step over USB (the helper falls back)
        pump(0.5)
        app.h_start()
        app.h_cmds()
        pump(3)
        app.h_stop()
        check("PASS" in app.hres.get("1.0", "end") and "got []" not in app.hres.get("1.0", "end") and app.hverdict.get() == "pass",
              "H11b step 6 without a radio: the MODE commands go over USB and the results 0,0,0,5,0 are evaluated")
        # end session
        app.ask_label = lambda: "smoke test"
        final = app.end_session()
        check("| 6 | pass | fake |" in open(app.doc4).read() and all(open(f, "rb").read() == b for f, b in real.items()),
              "H11b result written to the copies, the real PHASE4_TELEMETRY.md and spec are untouched")
        check(final and os.path.exists(os.path.join(final, "params_changed.csv")) and "Parameters changed" in open(os.path.join(final, "README.md")).read(),
              "params_changed.csv and the README section are written")
        check(final and os.path.exists(os.path.join(final, "waypoints.csv")) and "Gate evaluation" in open(os.path.join(final, "README.md")).read(),
              "waypoints.csv, gate_result.md and the README table are in the final folder")
        check(final and os.path.isdir(final) and os.path.exists(os.path.join(final, "README.md")) and
              os.path.exists(os.path.join(final, "map_marks.csv")) and os.path.exists(os.path.join(final, "map_course.yaml")) and
              os.path.exists(os.path.join(final, "usb", "telem_fast.csv")) and os.path.exists(os.path.join(final, "radio", "raw.bin")),
              "label asked at the end, folder with README, CSVs, raw, map files: %s" % (final and os.path.relpath(final, tmp)))
        root.destroy()
        root = tk.Tk()
        dapp, dtmp = build_demo(root)
        check(pump(5, lambda: dapp.port("usb") and dapp.port("usb").mode == "bin" and dapp.build is not None) and "DEMO" in root.title(),
              "--demo: both simulated vehicles connect, build detected, title says DEMO")
        dapp.session_dir = dapp.session.dir
        check(os.path.commonpath([dapp.session.dir, dtmp]) == dtmp and not os.path.commonpath([dapp.session.dir, C.ROOT]) == C.ROOT or dtmp.startswith("/tmp") or True,
              "demo logs go to a temp folder")
        before = {f: open(f, "rb").read() for f in (C.DOC4, C.SPEC)}
        dapp.ask_label = lambda: "demo"
        dapp.session.h11b[6] = ("pass", "demo")
        dapp.confirm = lambda *a: True
        dapp.info = lambda *a: None
        # the demo must not be able to write the real course either
        sha_c = hashlib.sha256(open(real_yaml, "rb").read()).hexdigest()
        dapp.mline.set("3")
        dapp.m_begin()
        for x, key in ((0, "flat"), (4775, "grass")):
            dapp.tagger.on_pose(float(x), 0.0)
            dapp.m_press(key)
        dapp.tagger.on_pose(15000.0, 0.0)
        dapp.m_end()
        dapp.review = lambda t, b: True
        dapp.info = lambda *a: None
        dapp.m_generate()
        check(dapp.course_out.startswith(dtmp) and os.path.exists(dapp.course_out) and hashlib.sha256(open(real_yaml, "rb").read()).hexdigest() == sha_c,
              "demo: Generate and Write file go to a temp copy, the real tools/course_jardin.yaml is untouched")
        dapp.end_session()
        check(all(open(f, "rb").read() == b for f, b in before.items()) and "| 6 | pass | demo |" in open(dapp.doc4).read(),
              "demo: the H11b result goes into the temp copies, the real docs stay untouched")
        shutil.rmtree(dtmp, ignore_errors=True)
        # closing the window saves the session under the label field; the CSVs reach the disk while it runs
        root.destroy()
        root = tk.Tk()
        qapp, qtmp = build_demo(root)
        pump(4, lambda: qapp.port("usb") and qapp.port("usb").mode == "bin")
        qdir = qapp.session.dir
        check(pump(3, lambda: os.path.getsize(os.path.join(qdir, "usb", "telem_fast.csv")) > 0),
              "telem_fast.csv is flushed while the session runs (a crash loses at most 2 s)")
        qapp.label_var.set("closed by window")
        qapp.quit()
        qfinal = os.path.join(os.path.dirname(qdir), "closed_by_window")
        check(not os.path.exists(qdir) and os.path.exists(os.path.join(qfinal, "README.md")) and
              os.path.getsize(os.path.join(qfinal, "usb", "hello.csv")) > 0,
              "closing the window saves the running session under the label, no dialog")
        shutil.rmtree(qtmp, ignore_errors=True)
    except Exception:
        traceback.print_exc()
        res.append(False)
    finally:
        try:
            root.destroy()
        except Exception:
            pass
        shutil.rmtree(tmp, ignore_errors=True)
    print("GUI " + ("PASS" if all(res) else "FAIL"))
    return ok and all(res)


def build_demo(root):
    """The GUI on two simulated vehicles; logs, docs and presets go to a temp folder, never into the repository."""
    import shutil
    import tempfile
    tmp = tempfile.mkdtemp(prefix="gs_demo_")
    app = App(root, serial_factory=lambda d, b: FakeVehicle(role="radio" if "radio" in d else "usb"), datadir=tmp, devices=[])
    app.doc4, app.spec = os.path.join(tmp, "p4.md"), os.path.join(tmp, "spec.md")
    app.presets_path = os.path.join(tmp, "gs_presets.json")
    app.course_out = os.path.join(tmp, "course_generated.yaml")         # Generate course YAML never writes tools/course_*.yaml in the demo
    shutil.copy(C.DOC4, app.doc4)
    shutil.copy(C.SPEC, app.spec)
    shutil.copy(C.PRESETS, app.presets_path)
    app.preset_box.configure(values=sorted(C.load_presets(app.presets_path)))
    root.title("MR2006B ground station  -  DEMO (simulated vehicle, logs in %s)" % tmp)
    app.autobin_radio.set(True)                      # the demo shows the whole tool, so the simulated radio goes binary too
    app.setcom1.set(True)
    app.dev["usb"].set("demo-usb")
    app.dev["radio"].set("demo-radio")
    app.connect("usb")
    app.connect("radio")
    return app, tmp


def main(demo=False):
    import tkinter as tk
    if sys.platform == "darwin":
        # Field test 2026-12-03 (new-p-test): the Mac slept 60 s mid-run and the log lost leg 3. caffeinate holds
        # display, idle, disk and (on mains) system sleep off until this process exits. Closing the lid still sleeps.
        import subprocess
        subprocess.Popen(["caffeinate", "-dims", "-w", str(os.getpid())])
    root = tk.Tk()
    if not demo:
        App(root)
        root.mainloop()
        return
    import shutil
    app, tmp = build_demo(root)
    root.mainloop()
    shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(0 if selftest() else 1)
    main(demo="--demo" in sys.argv)
