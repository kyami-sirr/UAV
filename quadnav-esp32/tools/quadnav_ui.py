#!/usr/bin/env python3
"""QuadNav UI sederhana: tombol perintah + telemetri live lewat USB.

Jalankan:  python3 quadnav-esp32/tools/quadnav_ui.py
Butuh: python3-tk, pyserial. Tombol KILL (atau tombol Spasi) = motor mati segera.
"""
import glob
import queue
import sys
import threading
import tkinter as tk
from tkinter import messagebox, scrolledtext, ttk

MODES = ["ANGLE", "ALTHOLD", "POSHOLD", "AUTO"]
NAV = ["IDLE", "KE_WP", "TAHAN", "TAHAN_TERUS", "RTH", "MENDARAT", "MENDARAT_SELESAI"]
# kolom CSV 'tele' (lihat Cli::formatTeleHeader)
COLS = ("t_ms,armed,mode,nav,wp,roll,pitch,hdg,n,e,alt,vn,ve,vd,tgt_alt,m1,m2,m3,m4,thr,rc,ch5,ch6,"
        "sats,fix,vbat,dt_mean,dt_max,fs,dis").split(",")


def parse_tele(line):
    """Baris CSV telemetri -> dict, atau None kalau bukan telemetri."""
    parts = line.strip().split(",")
    if len(parts) != len(COLS) or not parts[0].isdigit():
        return None
    try:
        return {k: float(v) for k, v in zip(COLS, parts)}
    except ValueError:
        return None


class App:
    def __init__(self, root):
        self.root, self.ser, self.q, self.armed = root, None, queue.Queue(), False
        root.title("QuadNav")
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        top = ttk.Frame(root, padding=6); top.pack(fill="x")
        self.port = ttk.Combobox(top, width=16, values=self.ports()); self.port.pack(side="left")
        if self.port["values"]: self.port.current(0)
        self.conn_btn = ttk.Button(top, text="Hubungkan", command=self.toggle); self.conn_btn.pack(side="left", padx=4)
        self.conn_lbl = ttk.Label(top, text="belum terhubung"); self.conn_lbl.pack(side="left", padx=8)

        # status besar
        info = ttk.Frame(root, padding=6); info.pack(fill="x")
        self.arm_lbl = tk.Label(info, text="DISARM", font=("Sans", 20, "bold"), fg="white", bg="gray40", width=9)
        self.arm_lbl.grid(row=0, column=0, rowspan=2, padx=(0, 10))
        self.vals = {}
        fields = [("Mode", "mode"), ("Nav", "nav"), ("WP", "wp"), ("Tinggi", "alt"),
                  ("Roll", "roll"), ("Pitch", "pitch"), ("Arah", "hdg"), ("Posisi N/E", "pos"),
                  ("Motor", "motors"), ("Loop", "loop")]
        for i, (name, key) in enumerate(fields):
            r, c = divmod(i, 5)
            ttk.Label(info, text=name, foreground="gray40").grid(row=r * 2, column=c + 1, sticky="w", padx=6)
            v = ttk.Label(info, text="-", font=("Sans", 12, "bold")); v.grid(row=r * 2 + 1, column=c + 1, sticky="w", padx=6)
            self.vals[key] = v
        info.grid_rowconfigure(1, minsize=0)

        # tombol
        btns = ttk.Frame(root, padding=6); btns.pack(fill="x")
        rows = [[("Status", "status"), ("Muat misi", "mission load"), ("Daftar WP", "wp list"),
                 ("ARM", "arm"), ("Takeoff 3 m", "takeoff 3")],
                [("Mulai misi", "mission start"), ("Jeda", "mission pause"), ("Lanjut", "mission resume"),
                 ("Tahan (AltHold)", "mode althold"), ("Pulang (RTH)", "rth")],
                [("Mendarat", "land"), ("Disarm", "disarm")]]
        for r, row in enumerate(rows):
            for c, (text, cmd) in enumerate(row):
                ttk.Button(btns, text=text, command=lambda c=cmd: self.send(c)).grid(
                    row=r, column=c, sticky="ew", padx=2, pady=2)
        for c in range(5): btns.grid_columnconfigure(c, weight=1)
        tk.Button(root, text="KILL  (Spasi)", font=("Sans", 18, "bold"), fg="white", bg="#c62828",
                  activebackground="#e53935", command=self.kill).pack(fill="x", padx=8, pady=4)
        root.bind("<space>", lambda e: self.kill() if root.focus_get() is not self.entry else None)

        # perintah bebas
        cmd = ttk.Frame(root, padding=6); cmd.pack(fill="x")
        self.entry = ttk.Entry(cmd); self.entry.pack(side="left", fill="x", expand=True)
        self.entry.bind("<Return>", lambda e: self.send_entry())
        ttk.Button(cmd, text="Kirim", command=self.send_entry).pack(side="left", padx=4)

        self.log = scrolledtext.ScrolledText(root, height=14, font=("Monospace", 9), state="disabled")
        self.log.pack(fill="both", expand=True, padx=6, pady=(0, 6))
        root.after(50, self.poll)

    @staticmethod
    def ports():
        return sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))

    def write_log(self, text):
        self.log.configure(state="normal"); self.log.insert("end", text + "\n")
        self.log.see("end"); self.log.configure(state="disabled")

    def toggle(self):
        if self.ser: return self.disconnect()
        import serial
        try:
            s = serial.Serial(); s.port, s.baudrate, s.timeout = self.port.get(), 115200, 0.1
            s.dtr = s.rts = False  # RTS/DTR aktif menahan ESP32 dalam reset (sirkuit auto-reset)
            s.open(); self.ser = s
        except Exception as e:
            self.port["values"] = self.ports()
            return messagebox.showerror("QuadNav", f"Gagal membuka port:\n{e}")
        self.conn_btn.config(text="Putuskan")
        self.conn_lbl.config(text="terhubung, ESP32 restart, tunggu kalibrasi gyro (jangan sentuh drone)")
        threading.Thread(target=self.reader, args=(self.ser,), daemon=True).start()
        self.root.after(9000, lambda: self.ser and self.send("tele 5", echo=False))  # kalau ESP32 tidak restart

    def disconnect(self):
        s, self.ser = self.ser, None
        try: s.close()
        except Exception: pass
        self.conn_btn.config(text="Hubungkan"); self.conn_lbl.config(text="belum terhubung")
        self.set_armed(False)

    def reader(self, s):
        buf = b""
        while self.ser is s:
            try:
                buf += s.read(512)
            except Exception as e:
                self.q.put(("lost", str(e))); return
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.q.put(("line", line.decode(errors="replace").rstrip("\r")))

    def poll(self):
        try:
            while True:
                kind, data = self.q.get_nowait()
                if kind == "lost":
                    self.disconnect()
                    messagebox.showwarning("QuadNav", "Koneksi USB putus.\nKalau motor masih berputar: PUTUS DAYA power supply.")
                    continue
                t = parse_tele(data)
                if t: self.show(t); continue
                if data.startswith("t_ms,") or not data.strip(): continue
                self.write_log(data)
                if "KALIBRASI GYRO SELESAI" in data:
                    self.conn_lbl.config(text="siap")
                    self.send("tele 5", echo=False)
        except queue.Empty:
            pass
        self.root.after(50, self.poll)

    def set_armed(self, armed):
        self.armed = armed
        self.arm_lbl.config(text="ARMED" if armed else "DISARM", bg="#c62828" if armed else "gray40")

    def show(self, t):
        self.set_armed(t["armed"] == 1)
        v = self.vals
        v["mode"].config(text=MODES[int(t["mode"])] if int(t["mode"]) < len(MODES) else "?")
        v["nav"].config(text=NAV[int(t["nav"])] if int(t["nav"]) < len(NAV) else "?")
        v["wp"].config(text=str(int(t["wp"]) + 1))
        v["alt"].config(text=f'{t["alt"]:.1f} m (target {t["tgt_alt"]:.1f})')
        v["roll"].config(text=f'{t["roll"]:+.1f}°')
        v["pitch"].config(text=f'{t["pitch"]:+.1f}°')
        v["hdg"].config(text=f'{t["hdg"]:.0f}°')
        v["pos"].config(text=f'{t["n"]:.1f} / {t["e"]:.1f} m')
        v["motors"].config(text=" ".join(str(int(t[k])) for k in ("m1", "m2", "m3", "m4")))
        v["loop"].config(text=f'{t["dt_mean"]:.0f} µs')

    def send(self, cmd, echo=True):
        if not self.ser:
            return messagebox.showinfo("QuadNav", "Belum terhubung. Pilih port lalu klik Hubungkan.")
        if echo: self.write_log(f">>> {cmd}")
        try:
            self.ser.write((cmd + "\n").encode())
        except Exception as e:
            self.q.put(("lost", str(e)))

    def send_entry(self):
        cmd = self.entry.get().strip()
        if cmd: self.send(cmd); self.entry.delete(0, "end")

    def kill(self):
        if self.ser: self.send("kill")

    def on_close(self):
        if self.armed and not messagebox.askyesno(
                "QuadNav", "Drone masih ARMED. Menutup sekarang membuat laptop tidak bisa KILL.\nTetap tutup?"):
            return
        if self.ser: self.disconnect()
        self.root.destroy()


def selftest():
    row = "1200,1,3,1,0,1.5,-2.0,308.0,9.18,0.60,3.10,0.1,0.0,0.0,3.00,1400,1380,1390,1410,1395,1,1000,2000,0,0,0.00,1000,1290,0,0"
    t = parse_tele(row)
    assert t and t["armed"] == 1 and t["alt"] == 3.1 and t["m4"] == 1410, t
    assert parse_tele("t_ms,armed,mode") is None
    assert parse_tele("# ARM (RIG MODE)") is None
    assert parse_tele("1,2,3") is None
    print("selftest OK")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        selftest()
    else:
        root = tk.Tk(); App(root); root.mainloop()
