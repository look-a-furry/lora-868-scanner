"""
Live viewer for the SX1262 868 MHz scanner firmware.

Install:   pip install pyserial matplotlib numpy bleak

Usage (first argument is a COM port, or ble for Bluetooth; options are key=value, any order):
  python scanner_view.py COM5                         (USB cable)
  python scanner_view.py ble                          (Bluetooth, finds "LoRaScanner868")
  python scanner_view.py ble device=AA:BB:CC:DD:EE:FF (Bluetooth, a specific board)
  python scanner_view.py COM5 start=868000000 stop=868600000 step=5000 bw=7300
  python scanner_view.py COM5 zero=868100000          (watch one frequency over time)
  python scanner_view.py COM5 log=scan.csv            (save every sweep to CSV)
  python scanner_view.py COM5 baseline=floor.npy      (subtract a saved noise floor)
  python scanner_view.py COM5 savefloor=floor.npy     (record noise floor, antenna on 50 ohm load)

Keys while the window is open:
  r  reset max hold        p  print strongest signals to the console
"""

import sys
import threading
import queue
import time

import asyncio

import numpy as np
import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# EU 868 SRD sub bands (ERC Rec 70 03 Annex 1 / ETSI EN 300 220) and RFID channels
BANDS = [
    (863.0, 865.0, "863 to 865"),
    (865.0, 868.0, "865 to 868 (RFID)"),
    (868.0, 868.6, "g1 1% LoRaWAN"),
    (868.7, 869.2, "g2 0.1%"),
    (869.4, 869.65, "g3 10% 500 mW"),
    (869.7, 870.0, "g4"),
]
RFID_CH = [865.7, 866.3, 866.9, 867.5]          # EN 302 208 high power reader channels
LORAWAN_CH = [868.1, 868.3, 868.5]
SELF_SPURS = [864.0]                            # 27 x 32 MHz, the radio's own crystal harmonic

WATERFALL_ROWS = 150

BLE_NAME = "LoRaScanner868"
NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # Bluetooth serial: we write commands here
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # Bluetooth serial: the board sends lines here


def parse_args(argv):
    if len(argv) < 2:
        print(__doc__)
        sys.exit(1)
    opts = {"port": argv[1]}
    for a in argv[2:]:
        if "=" not in a:
            sys.exit(f"Bad option {a!r}, use key=value")
        k, v = a.split("=", 1)
        opts[k.lower()] = v
    return opts


def parse_line(line, q):
    """Turn one text line from the board (USB or Bluetooth) into a queue message."""
    if not line:
        return
    if line.startswith("#"):
        print(line)
        return
    parts = line.split(",")
    try:
        if parts[0] == "SWP":
            start, step, bw, n = (int(x) for x in parts[1:5])
            vals = np.array(parts[5:5 + 2 * n], dtype=float)
            if len(vals) == 2 * n:
                q.put(("SWP", start, step, bw, vals[:n], vals[n:]))
        elif parts[0] == "ZS":
            f, bw, dt, n = (int(x) for x in parts[1:5])
            vals = np.array(parts[5:5 + n], dtype=float)
            if len(vals) == n:
                q.put(("ZS", f, bw, dt, vals))
    except ValueError:
        pass                                   # damaged line, skip it


class SerialLink:
    """USB cable."""

    def __init__(self, port):
        self.ser = serial.Serial(port, 921600, timeout=1)
        time.sleep(0.5)
        self.ser.reset_input_buffer()

    def start(self, q):
        threading.Thread(target=self._read, args=(q,), daemon=True).start()

    def _read(self, q):
        while True:
            try:
                line = self.ser.readline().decode("ascii", "replace").strip()
            except serial.SerialException as e:
                q.put(("ERR", str(e)))
                return
            parse_line(line, q)

    def write(self, cmd):
        self.ser.write((cmd + "\n").encode())

    def close(self):
        self.ser.close()


class BleLink:
    """Bluetooth serial (Nordic UART Service). Runs bleak in its own thread."""

    def __init__(self, device):
        self.device = device or BLE_NAME
        self.loop = asyncio.new_event_loop()
        self.ready = threading.Event()
        self.err = None
        self.client = None
        self.stop = None

    def start(self, q):
        self.q = q
        threading.Thread(target=lambda: self.loop.run_until_complete(self._main()), daemon=True).start()
        if not self.ready.wait(40):
            sys.exit("Bluetooth: timed out connecting")
        if self.err:
            sys.exit(f"Bluetooth: {self.err}")

    async def _main(self):
        try:
            from bleak import BleakClient, BleakScanner
        except ImportError:
            self.err = "bleak is not installed, run: pip install bleak"
            self.ready.set()
            return
        self.stop = asyncio.Event()
        buf = bytearray()

        def on_data(_, data):
            buf.extend(data)
            while b"\n" in buf:
                i = buf.index(b"\n")
                line = bytes(buf[:i]).decode("ascii", "replace").strip()
                del buf[:i + 1]
                parse_line(line, self.q)

        try:
            if ":" in self.device or len(self.device) == 36:      # MAC address (Windows/Linux) or UUID (macOS)
                target = self.device
            else:
                print(f"Looking for Bluetooth device \"{self.device}\"...")
                target = await BleakScanner.find_device_by_name(self.device, timeout=15)
                if target is None:
                    raise RuntimeError(f"no device called \"{self.device}\" found. Is it powered and not connected to another phone or PC?")
            self.client = BleakClient(target, disconnected_callback=lambda c: self.q.put(("ERR", "Bluetooth disconnected")))
            await self.client.connect()
            await self.client.start_notify(NUS_TX, on_data)
            print(f"Connected over Bluetooth to {getattr(target, 'address', target)}")
        except Exception as e:
            self.err = e
            self.ready.set()
            return
        self.ready.set()
        await self.stop.wait()
        try:
            await self.client.disconnect()
        except Exception:
            pass

    def write(self, cmd):
        fut = asyncio.run_coroutine_threadsafe(
            self.client.write_gatt_char(NUS_RX, (cmd + "\n").encode(), response=True), self.loop)
        try:
            fut.result(5)
        except Exception as e:
            print("Bluetooth write failed:", e)

    def close(self):
        if self.stop:
            self.loop.call_soon_threadsafe(self.stop.set)
            time.sleep(0.5)


def send(link, cmd):
    link.write(cmd)
    time.sleep(0.15)


def find_peaks(freqs, trace, floor, min_above=10.0, guard_mhz=0.1, limit=8):
    """Simple peak picker: strongest points at least min_above dB over the floor,
    keeping them guard_mhz apart so one wide signal is reported once."""
    out = []
    order = np.argsort(trace)[::-1]
    for i in order:
        if trace[i] < floor + min_above or len(out) >= limit:
            break
        if all(abs(freqs[i] - f) > guard_mhz for f, _ in out):
            out.append((freqs[i], trace[i]))
    return out


def label_for(mhz):
    for lo, hi, name in BANDS:
        if lo <= mhz < hi:
            tag = name
            break
    else:
        tag = "between sub bands" if 863 <= mhz <= 870 else "outside 863 to 870"
    if any(abs(mhz - c) < 0.1 for c in RFID_CH):
        tag += ", RFID reader channel"
    if any(abs(mhz - c) < 0.06 for c in LORAWAN_CH):
        tag += ", LoRaWAN default channel"
    if any(abs(mhz - c) < 0.03 for c in SELF_SPURS):
        tag += ", possible own spur (check with 50 ohm load)"
    return tag


def run_sweep(link, q, opts):
    start = int(opts.get("start", 863000000))
    stop = int(opts.get("stop", 870000000))
    step = int(opts.get("step", 25000))
    send(link, f"BW {int(opts.get('bw', 29300))}")
    send(link, f"DWELL {int(opts.get('dwell', 1000))}")
    send(link, f"SWEEP {start} {stop} {step}")

    baseline = np.load(opts["baseline"]) if "baseline" in opts else None
    savefloor = opts.get("savefloor")
    logf = open(opts["log"], "a") if "log" in opts else None

    state = {"freqs": None, "maxhold": None, "avg_sum": None, "count": 0, "wf": None}

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13, 8), sharex=True,
                                   gridspec_kw={"height_ratios": [1, 1.2]})
    fig.canvas.manager.set_window_title("SX1262 868 MHz scanner")
    for lo, hi, name in BANDS:
        ax1.axvspan(lo, hi, alpha=0.06, color="C0" if BANDS.index((lo, hi, name)) % 2 else "C1")
        ax1.text((lo + hi) / 2, 1.01, name, transform=ax1.get_xaxis_transform(),
                 ha="center", va="bottom", fontsize=7)
    for c in RFID_CH:
        ax1.axvline(c, color="grey", lw=0.6, ls=":")
    (l_now,) = ax1.plot([], [], lw=0.8, color="C0", label="peak, this sweep")
    (l_avg,) = ax1.plot([], [], lw=1.0, color="C2", label="average, session")
    (l_max,) = ax1.plot([], [], lw=1.0, color="C3", label="max hold")
    ax1.set_ylabel("dBm (uncalibrated)")
    ax1.set_ylim(-135, -40)
    ax1.grid(alpha=0.3)
    ax1.legend(loc="upper right", fontsize=8)
    status = ax1.text(0.01, 0.97, "", transform=ax1.transAxes, va="top", fontsize=8,
                      family="monospace", bbox=dict(fc="white", alpha=0.8, lw=0))
    ax2.set_ylabel("sweeps ago")
    ax2.set_xlabel("MHz")
    img = None

    def on_key(ev):
        if ev.key == "r" and state["maxhold"] is not None:
            state["maxhold"][:] = -200
        if ev.key == "p" and state["maxhold"] is not None:
            report(state)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def report(st):
        avg = 10 * np.log10(st["avg_sum"] / st["count"])
        floor = np.median(avg)
        print(f"\nNoise floor (median of averages): {floor:.1f} dBm, sweeps: {st['count']}")
        for f, v in find_peaks(st["freqs"], st["maxhold"], floor):
            i = np.argmin(abs(st["freqs"] - f))
            print(f"  {f:9.4f} MHz  max {v:6.1f} dBm  avg {avg[i]:6.1f} dBm  {label_for(f)}")

    def update(_):
        nonlocal img
        got = False
        while not q.empty():
            msg = q.get()
            if msg[0] == "ERR":
                print("Serial error:", msg[1])
                plt.close(fig)
                return
            if msg[0] != "SWP":
                continue
            _, s0, st_, bw, peak, avg = msg
            freqs = (s0 + st_ * np.arange(len(peak))) / 1e6
            if baseline is not None and len(baseline) == len(peak):
                peak = peak - baseline + np.median(baseline)
                avg = avg - baseline + np.median(baseline)
            if state["freqs"] is None or len(state["freqs"]) != len(freqs):
                state.update(freqs=freqs, maxhold=peak.copy(), avg_sum=np.zeros(len(peak)),
                             count=0, wf=np.full((WATERFALL_ROWS, len(peak)), np.nan))
                ax1.set_xlim(freqs[0], freqs[-1])
                if img is not None:
                    img.remove()
                img = ax2.imshow(state["wf"], aspect="auto", origin="upper", cmap="viridis",
                                 vmin=-130, vmax=-70, interpolation="nearest",
                                 extent=(freqs[0], freqs[-1], WATERFALL_ROWS, 0))
            state["maxhold"] = np.maximum(state["maxhold"], peak)
            state["avg_sum"] += 10 ** (avg / 10)
            state["count"] += 1
            state["wf"] = np.roll(state["wf"], 1, axis=0)
            state["wf"][0] = peak
            if logf:
                logf.write(f"{time.time():.3f},{s0},{st_},{bw}," + ",".join(f"{x:.1f}" for x in peak) + "\n")
                logf.flush()
            l_now.set_data(freqs, peak)
            last_bw = bw
            got = True

        if not got or state["freqs"] is None:
            return
        freqs = state["freqs"]
        avg = 10 * np.log10(state["avg_sum"] / state["count"])
        l_avg.set_data(freqs, avg)
        l_max.set_data(freqs, state["maxhold"])
        img.set_data(state["wf"])
        floor = np.median(avg)
        top = find_peaks(freqs, state["maxhold"], floor, limit=4)
        lines = [f"sweeps {state['count']}  RBW {last_bw / 1000:.1f} kHz  floor {floor:.1f} dBm"]
        lines += [f"{f:8.3f} MHz {v:6.1f} dBm" for f, v in top]
        status.set_text("\n".join(lines))
        if savefloor and state["count"] == 20:
            np.save(savefloor, avg)
            print(f"Saved noise floor from 20 sweeps to {savefloor}")

    _anim = FuncAnimation(fig, update, interval=200, cache_frame_data=False)
    plt.tight_layout()
    plt.show()
    if state["count"]:
        report(state)
    if logf:
        logf.close()


def run_zero(link, q, opts):
    f = int(opts["zero"])
    thr = float(opts.get("threshold", -100))
    send(link, f"BW {int(opts.get('bw', 29300))}")
    send(link, f"ZERO {f}")
    span_s = 5.0
    buf = None
    dt = None

    fig, ax = plt.subplots(figsize=(12, 5))
    fig.canvas.manager.set_window_title(f"Zero span {f / 1e6:.4f} MHz")
    (line,) = ax.plot([], [], lw=0.6)
    ax.axhline(thr, color="C3", ls="--", lw=0.8)
    ax.set_xlim(-span_s, 0)
    ax.set_ylim(-135, -40)
    ax.set_xlabel("seconds")
    ax.set_ylabel("dBm (uncalibrated)")
    ax.grid(alpha=0.3)
    txt = ax.text(0.01, 0.97, "", transform=ax.transAxes, va="top", family="monospace", fontsize=9)

    def update(_):
        nonlocal buf, dt
        while not q.empty():
            msg = q.get()
            if msg[0] != "ZS":
                continue
            _, _, _, dt_us, vals = msg
            dt = dt_us / 1e6
            n = int(span_s / dt)
            if buf is None or len(buf) != n:
                buf = np.full(n, np.nan)
            buf = np.concatenate([buf[len(vals):], vals])
        if buf is None:
            return
        t = np.arange(-len(buf), 0) * dt
        line.set_data(t, buf)
        v = buf[~np.isnan(buf)]
        if len(v):
            busy = np.mean(v > thr) * 100
            txt.set_text(f"now {v[-1]:6.1f}  max {v.max():6.1f}  median {np.median(v):6.1f} dBm\n"
                         f"above {thr:.0f} dBm: {busy:5.1f}% of the time  ({label_for(f / 1e6)})")

    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    plt.tight_layout()
    plt.show()


def main():
    opts = parse_args(sys.argv)
    if opts["port"].lower() == "ble":
        link = BleLink(opts.get("device"))
    else:
        link = SerialLink(opts["port"])
    q = queue.Queue()
    link.start(q)
    send(link, "INFO")
    try:
        if "zero" in opts:
            run_zero(link, q, opts)
        else:
            run_sweep(link, q, opts)
    finally:
        send(link, "RUN")
        link.close()


if __name__ == "__main__":
    main()
