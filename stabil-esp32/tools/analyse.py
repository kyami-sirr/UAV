#!/usr/bin/env python3
"""Analisis blackbox Stabil (hasil `log dump`), ala PID Toolbox.

  python3 tools/analyse.py dump.txt      -> ringkasan + dump.txt.png
  python3 tools/analyse.py --selftest

Menampilkan: rms/maks roll-pitch, step response tiap sumbu (dekonvolusi Wiener setpoint -> gyro),
dan spektrum gyro mentah vs terfilter (puncak getaran dalam Hz dan dB di atas median).
"""
import base64
import struct
import sys

import numpy as np

REC = struct.Struct("<12h4HH2h")  # sb::LogRec, 38 bytes
FIELDS = ["gr", "gp", "gy", "fr", "fp", "fy", "spr", "spp", "spy", "pidr", "pidp", "pidy",
          "m1", "m2", "m3", "m4", "notch", "roll", "pitch"]


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


def decode(text):
    """Text containing one BBX1 block -> (dict of numpy arrays in real units, rate_hz)."""
    lines = [l.strip() for l in text.splitlines()]
    start = next(i for i, l in enumerate(lines) if l.startswith("BBX1 "))
    end = next(i for i in range(start, len(lines)) if lines[i].startswith("BBX END "))
    _, count, rate = lines[start].split()
    count, rate = int(count), int(rate)
    raw = base64.b64decode("".join(lines[start + 1:end]))
    if len(raw) != count * REC.size:
        raise ValueError(f"panjang data {len(raw)} != {count} x {REC.size}")
    if crc16(raw) != int(lines[end].split()[2], 16):
        raise ValueError("CRC tidak cocok: dump rusak")
    arr = np.array([REC.unpack_from(raw, i * REC.size) for i in range(count)], dtype=float)
    d = {k: arr[:, i] for i, k in enumerate(FIELDS)}
    for k in FIELDS[:12]:
        d[k] = d[k] / 10.0  # dps*10 -> dps
    d["roll"] /= 100.0
    d["pitch"] /= 100.0
    return d, rate


def step_response(sp, gyro, rate, win_s=1.0, resp_s=0.5):
    """Wiener deconvolution (PID Toolbox): average step response of gyro to setpoint, or None."""
    n = int(win_s * rate)
    if len(sp) < n:
        return None
    steps = []
    for s in range(0, len(sp) - n + 1, n // 2):
        x, y = sp[s:s + n], gyro[s:s + n]
        if np.max(np.abs(x)) < 20:  # not enough setpoint activity in this window
            continue
        w = np.hanning(n)
        X, Y = np.fft.fft(x * w), np.fft.fft(y * w)
        H = Y * np.conj(X) / (np.abs(X) ** 2 + 1e-3 * np.max(np.abs(X)) ** 2)
        steps.append(np.cumsum(np.real(np.fft.ifft(H)))[: int(resp_s * rate)])
    if not steps:
        return None
    return np.mean(steps, axis=0)


def rise_overshoot(step, rate):
    final = np.mean(step[len(step) // 2:])
    if abs(final) < 1e-6:
        return None, None
    s = step / final
    t10, t90 = np.argmax(s >= 0.1), np.argmax(s >= 0.9)
    return (t90 - t10) / rate, max(0.0, (np.max(s) - 1.0) * 100)


def spectrum_peak(x, rate, lo=20.0):
    x = x - np.mean(x)
    f = np.fft.rfftfreq(len(x), 1 / rate)
    m = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    band = f >= lo
    if not band.any():
        return 0.0, 0.0, f, m
    k = np.argmax(m[band])
    peak_hz = f[band][k]
    db = 20 * np.log10(m[band][k] / (np.median(m[band]) + 1e-9))
    return peak_hz, db, f, m


def analyse(d, rate, png=None):
    out = []
    for ax in ("roll", "pitch"):
        v = d[ax]
        out.append(f"{ax}: rms {np.sqrt(np.mean(v ** 2)):.2f} maks {np.max(np.abs(v)):.2f} derajat")
    steps = {}
    for name, sp, g in (("roll", "spr", "fr"), ("pitch", "spp", "fp"), ("yaw", "spy", "fy")):
        st = step_response(d[sp], d[g], rate)
        steps[name] = st
        if st is None:
            out.append(f"step {name}: setpoint terlalu diam (perlu autotune/gerakan untuk mengukur)")
        else:
            rise, ov = rise_overshoot(st, rate)
            out.append(f"step {name}: rise {rise * 1000:.0f} ms, overshoot {ov:.0f}%" if rise is not None
                       else f"step {name}: respons nol")
    peaks = {}
    for name, raw, filt in (("roll", "gr", "fr"), ("pitch", "gp", "fp")):
        hz_r, db_r, f, m_r = spectrum_peak(d[raw], rate)
        hz_f, db_f, _, m_f = spectrum_peak(d[filt], rate)
        peaks[name] = (f, m_r, m_f)
        out.append(f"getaran {name}: mentah {hz_r:.0f} Hz +{db_r:.0f} dB, terfilter {hz_f:.0f} Hz +{db_f:.0f} dB")
    out.append(f"notch rata-rata {np.mean(d['notch']):.0f} Hz; motor rata-rata "
               + " ".join(f"{np.mean(d[k]):.0f}" for k in ("m1", "m2", "m3", "m4")))
    if png:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        t = np.arange(len(d["roll"])) / rate
        fig, axs = plt.subplots(3, 1, figsize=(10, 11))
        axs[0].plot(t, d["roll"], label="roll")
        axs[0].plot(t, d["pitch"], label="pitch")
        axs[0].set(title="Sikap (derajat)", xlabel="detik")
        axs[0].legend()
        for name, st in steps.items():
            if st is not None:
                axs[1].plot(np.arange(len(st)) / rate * 1000, st / np.mean(st[len(st) // 2:]), label=name)
        axs[1].axhline(1, color="gray", lw=0.5)
        axs[1].set(title="Step response (dekonvolusi Wiener)", xlabel="ms")
        axs[1].legend()
        for name, (f, mr, mf) in peaks.items():
            axs[2].semilogy(f, mr + 1e-6, label=f"{name} mentah", alpha=0.6)
            axs[2].semilogy(f, mf + 1e-6, label=f"{name} terfilter")
        axs[2].set(title="Spektrum gyro", xlabel="Hz")
        axs[2].legend()
        fig.tight_layout()
        fig.savefig(png, dpi=90)
        out.append(f"grafik: {png}")
    return out


def selftest():
    rate, tau, n = 500, 0.030, 5000
    rng = np.random.default_rng(1)
    sp = np.repeat(rng.choice([-60.0, 0.0, 60.0], n // 100), 100)  # 0.2 s steps
    y = np.zeros(n)
    a = (1 / rate) / (tau + 1 / rate)
    for i in range(1, n):
        y[i] = y[i - 1] + a * (sp[i] - y[i - 1])
    tone = 8 * np.sin(2 * np.pi * 105 * np.arange(n) / rate)
    recs = b"".join(REC.pack(*[int(round(v * 10)) for v in (y[i] + tone[i], 0, 0, y[i], 0, 0, sp[i], 0, 0, 0, 0, 0)],
                             1200, 1200, 1200, 1200, 105, 0, 0) for i in range(n))
    b64 = base64.b64encode(recs).decode()
    text = "\n".join([f"BBX1 {n} {rate}"] + [b64[i:i + 76] for i in range(0, len(b64), 76)]
                     + [f"BBX END {crc16(recs):04X}"])
    d, r = decode(text)
    assert r == rate and len(d["fr"]) == n
    rise, _ = rise_overshoot(step_response(d["spr"], d["fr"], rate), rate)
    assert abs(rise - 2.2 * tau) < 0.2 * 2.2 * tau, rise
    hz, db, _, _ = spectrum_peak(d["gr"], rate)
    assert abs(hz - 105) < 3, hz
    bad = text.replace(text.splitlines()[3], "A" * 76)
    try:
        decode(bad)
        raise AssertionError("CRC tidak menangkap kerusakan")
    except ValueError:
        pass
    print("selftest OK")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--selftest":
        selftest()
    elif len(sys.argv) == 2:
        data, rate = decode(open(sys.argv[1]).read())
        print("\n".join(analyse(data, rate, sys.argv[1] + ".png")))
    else:
        print(__doc__)
