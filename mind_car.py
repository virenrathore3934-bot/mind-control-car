#!/usr/bin/env python3
"""
Mind-controlled car, Option A (one BioAmp EXG Pill on the forehead)

  Forward  : eyes open and concentrating (count down from 1000 by 7 in your head)
  Stop     : relax (or close your eyes)
  Left     : double blink (hard)
  Right    : triple blink (hard)
  Backward : clench your jaw and hold it

Install once:   pip install pyserial numpy scipy

Run:
  python mind_car.py --test                   drive the car from the keyboard (no sensor)
  python mind_car.py --port COM5 --calibrate  calibrate for the person wearing the sensor
  python mind_car.py --port COM5              mind control (Ctrl+C to stop)

Connect the laptop to the Wi-Fi network "MindCar" (password mindcar123) first.
SAFETY: the laptop must run on battery (charger unplugged) while electrodes are on.
"""
import argparse
import collections
import json
import socket
import sys
import time

import numpy as np
from scipy import signal

FS = 500                  # samples per second sent by the Arduino Nano
CAR_IP = "192.168.4.1"    # address of the car on its own "MindCar" Wi-Fi
CAR_PORT = 4210
CAL_FILE = "calibration.json"

TURN_TIME = 0.6           # seconds a turn lasts after a double / triple blink
BLINK_GAP = 0.7           # blinks closer together than this count as one group
CLENCH_HOLD = 0.5         # seconds of clenching before the car reverses
SEND_EVERY = 0.1          # seconds between commands sent to the car

NAMES = {"F": "FORWARD", "B": "BACKWARD", "L": "LEFT", "R": "RIGHT", "S": "STOP"}


# ---------------------------------------------------------------- filters

class Stream:
    """A filter that keeps its state between chunks, for real-time use."""

    def __init__(self, sos):
        self.sos = sos
        self.zi = None

    def __call__(self, x):
        if self.zi is None:
            self.zi = signal.sosfilt_zi(self.sos) * x[0]
        y, self.zi = signal.sosfilt(self.sos, x, zi=self.zi)
        return y


def make_filters():
    """Three views of the same signal: brain (EEG), blinks (EOG), jaw muscle (EMG)."""
    notch = np.vstack([signal.tf2sos(*signal.iirnotch(f, 30, FS)) for f in (50, 100)])
    band = lambda lo, hi, order: signal.butter(order, [lo, hi], "bandpass", fs=FS, output="sos")
    eeg = Stream(np.vstack([notch, np.asarray(band(1, 40, 4))]))
    eog = Stream(np.vstack([notch, np.asarray(band(0.5, 10, 2))]))
    emg = Stream(np.vstack([notch, np.asarray(band(70, 140, 4))]))
    return eeg, eog, emg


# ---------------------------------------------------------------- sensor

class Sensor:
    def __init__(self, port):
        import serial  # pyserial
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        time.sleep(2)  # the Nano restarts when the port opens
        self.flush(warmup=0)

    def flush(self, warmup=2.0):
        """Start fresh: drop old data, reset filters, let them settle."""
        self.ser.reset_input_buffer()
        self.buf = b""
        self.eeg, self.eog, self.emg = make_filters()
        self.n = 0
        self.last_data = time.time()
        self.bad_until = 0.0
        end = time.time() + warmup
        while time.time() < end:
            self.read()

    @property
    def bad_contact(self):
        return time.time() < self.bad_until

    def read(self):
        """Returns (time of first sample, eeg, eog, emg) or None."""
        data = self.ser.read(self.ser.in_waiting or 1)
        if not data:
            return None
        self.buf += data
        *lines, self.buf = self.buf.split(b"\n")
        vals = []
        for line in lines:
            try:
                vals.append(int(line))
            except ValueError:
                pass
        if not vals:
            return None
        x = np.asarray(vals, dtype=float)
        t0 = self.n / FS
        self.n += len(x)
        self.last_data = time.time()
        if x.min() < 5 or x.max() > 1018:  # signal stuck at the rail = loose electrode
            self.bad_until = time.time() + 1.0
        return t0, self.eeg(x), self.eog(x), self.emg(x)


# ---------------------------------------------------------------- detectors

class FocusMeter:
    """Concentration score = log10(beta power / alpha power) over the last 2 s."""

    def __init__(self):
        self.buf = collections.deque(maxlen=2 * FS)

    def add(self, x):
        self.buf.extend(x)

    def score(self):
        if len(self.buf) < 2 * FS:
            return None
        f, p = signal.welch(np.asarray(self.buf), FS, nperseg=FS)
        alpha = p[(f >= 8) & (f < 13)].sum()
        beta = p[(f >= 13) & (f < 30)].sum()
        return float(np.log10((beta + 1e-12) / (alpha + 1e-12)))


class Envelope:
    """Strength of the jaw-muscle signal over the last 0.1 s."""

    def __init__(self):
        self.buf = collections.deque(maxlen=FS // 10)

    def update(self, x):
        self.buf.extend(x)
        return float(np.sqrt(np.mean(np.square(self.buf))))


class BlinkCounter:
    def __init__(self, threshold, polarity):
        self.thr = threshold
        self.pol = polarity
        self.reset()

    def reset(self):
        self.count = 0
        self.last = -10.0
        self.high = False

    def update(self, v, t):
        """Feed one sample. Returns the number of blinks when a group ends, else 0."""
        v *= self.pol
        if not self.high and v > self.thr and t - self.last > 0.25:
            self.high = True
            self.count += 1
            self.last = t
        elif self.high and v < 0.5 * self.thr:
            self.high = False
        if self.count and t - self.last > BLINK_GAP:
            n, self.count = self.count, 0
            return n
        return 0


# ---------------------------------------------------------------- car

class Car:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, cmd):
        try:
            self.sock.sendto(cmd.encode(), (CAR_IP, CAR_PORT))
        except OSError:
            pass  # laptop not on the MindCar Wi-Fi yet


def test_car(car):
    print("Keyboard test. Type F, B, L, R or S and press Enter (Q quits).")
    print("Each command runs for 1 second.")
    while True:
        c = input("> ").strip().upper()[:1]
        if c == "Q":
            break
        if not c or c not in "FBLRS":
            continue
        end = time.time() + 1.0
        while time.time() < end:
            car.send(c)
            time.sleep(SEND_EVERY)
        car.send("S")


# ---------------------------------------------------------------- calibration

def run_for(sensor, seconds, on_chunk=None):
    end = time.time() + seconds
    while time.time() < end:
        r = sensor.read()
        if r and on_chunk:
            on_chunk(*r)


def spread(a):
    q75, q25 = np.percentile(a, [75, 25])
    return max((q75 - q25) / 1.35, 1e-6)


def separation(a, b):
    """How far apart two recordings are, in units of their spread (1+ is usable)."""
    return (np.median(a) - np.median(b)) / np.sqrt((spread(a) ** 2 + spread(b) ** 2) / 2)


def record_focus(sensor, title):
    input(f"\n{title}\nPress Enter and keep doing it for 30 seconds...")
    sensor.flush(warmup=1)
    fm, scores, nxt = FocusMeter(), [], [time.time()]

    def cb(t0, eeg, eog, emg):
        fm.add(eeg)
        if time.time() >= nxt[0]:
            s = fm.score()
            if s is not None:
                scores.append(s)
            nxt[0] = time.time() + 0.25

    run_for(sensor, 30, cb)
    print("\a   done.")
    return np.array(scores)


def calibrate(sensor):
    print("CALIBRATION. Sit comfortably; keep head and jaw still unless asked.")
    s_open = record_focus(sensor, "1/5  Eyes OPEN, relaxed. Look at one spot, don't think hard.")
    s_closed = record_focus(sensor, "2/5  Eyes CLOSED, relaxed. Open them at the beep.")
    s_focus = record_focus(sensor, "3/5  Eyes OPEN, concentrate: count down from 1000 in steps of 7.")

    d_focus = separation(s_focus, s_open)
    d_eyes = separation(s_open, s_closed)
    print(f"\n   Concentration separation: {d_focus:.2f}   Eyes open/closed separation: {d_eyes:.2f}")
    if d_focus >= 1.0:
        mode = "focus"
        a, b = np.median(s_focus), np.median(s_open)
        print("   Good: forward = concentrate, stop = relax.")
    elif d_eyes >= 1.0:
        mode = "eyes"
        a, b = np.median(s_open), np.median(s_closed)
        print("   Concentration not clear enough, eyes open/closed is.")
        print("   Forward = eyes open, stop = close your eyes for 2 seconds.")
    else:
        print("   Brain signal too weak or noisy. Clean the skin, use fresh gel electrodes,")
        print("   keep the cables still, and run the calibration again.")
        return
    thr, hyst = float((a + b) / 2), float(abs(a - b) * 0.15)

    # Blinks
    input("\n4/5  Blink HARD once each time you see BLINK. Press Enter to start...")
    sensor.flush(warmup=1)
    peaks = []
    for _ in range(10):
        print("   BLINK!", flush=True)
        seg_samples = []
        run_for(sensor, 1.5, lambda t0, eeg, eog, emg: seg_samples.extend(eog))
        if seg_samples:
            seg_array = np.asarray(seg_samples)
            peaks.append(seg_array[np.argmax(np.abs(seg_array))])
        print("   ...")
        run_for(sensor, 1.5)
    peaks = np.asarray(peaks)
    pol = 1.0 if np.median(peaks) >= 0 else -1.0
    amps = peaks * pol
    amps = amps[amps > 0]
    if len(amps) < 6:
        print("   Blinks were not clear. Check the forehead electrode and run again.")
        return
    blink_thr = float(0.6 * np.median(amps))

    # Jaw clench
    input("\n5/5  CLENCH your jaw when asked, relax when asked. Press Enter to start...")
    sensor.flush(warmup=1)
    clench, relax = [], []
    for _ in range(5):
        env = Envelope()
        print("   CLENCH (2 s)", flush=True)
        run_for(sensor, 2, lambda t0, eeg, eog, emg: clench.append(env.update(emg)))
        env = Envelope()
        print("   relax (3 s)", flush=True)
        run_for(sensor, 3, lambda t0, eeg, eog, emg: relax.append(env.update(emg)))
    c_med, r_hi = float(np.median(clench)), float(np.percentile(relax, 95))
    if c_med < 2 * r_hi:
        print("   Warning: the clench is only weakly visible. Clench harder, or move the")
        print("   reference electrode a little lower behind the ear.")
    clench_thr = (c_med + r_hi) / 2

    cal = {"mode": mode, "thr": thr, "hyst": hyst, "blink_thr": blink_thr,
           "blink_pol": pol, "clench_thr": clench_thr}
    with open(CAL_FILE, "w") as f:
        json.dump(cal, f, indent=2)
    print(f"\nSaved {CAL_FILE}. Now run without --calibrate to drive.")


# ---------------------------------------------------------------- driving

def drive(sensor, car):
    try:
        with open(CAL_FILE) as f:
            cal = json.load(f)
    except FileNotFoundError:
        sys.exit("No calibration yet. Run with --calibrate first.")

    blinks = BlinkCounter(cal["blink_thr"], cal["blink_pol"])
    fm, env = FocusMeter(), Envelope()
    thr, hyst = cal["thr"], cal["hyst"]
    go_word, stop_word = ("concentrating", "relaxed") if cal["mode"] == "focus" else ("eyes open", "eyes closed")

    forward, ema = False, None
    turn, turn_until = "S", 0.0
    clench_since = None
    quiet_until = 0.0  # ignore the focus score right after blinks / clenches
    next_score = next_send = 0.0

    print("Driving. Ctrl+C stops the car and the program.\n")
    sensor.flush()
    try:
        while True:
            r = sensor.read()
            now = time.time()
            if r:
                t0, eeg, eog, emg = r
                fm.add(eeg)
                if env.update(emg) > cal["clench_thr"]:
                    clench_since = clench_since or now
                    quiet_until = now + 1.0
                    blinks.reset()
                else:
                    clench_since = None
                    for i, v in enumerate(eog):
                        n = blinks.update(v, t0 + i / FS)
                        if blinks.count:
                            quiet_until = now + 1.0
                        if n == 2:
                            turn, turn_until = "L", now + TURN_TIME
                        elif n == 3:
                            turn, turn_until = "R", now + TURN_TIME

            if now >= next_score:
                next_score = now + 0.25
                s = fm.score()
                if s is not None and now >= quiet_until:
                    ema = s if ema is None else 0.7 * ema + 0.3 * s
                    if ema > thr + hyst:
                        forward = True
                    elif ema < thr - hyst:
                        forward = False

            if now - sensor.last_data > 0.5 or sensor.bad_contact:
                cmd, why = "S", "no signal / loose electrode"
            elif clench_since and now - clench_since >= CLENCH_HOLD:
                cmd, why = "B", "jaw clench"
            elif now < turn_until:
                cmd, why = turn, "double blink" if turn == "L" else "triple blink"
            else:
                cmd, why = ("F", go_word) if forward else ("S", stop_word)

            if now >= next_send:
                next_send = now + SEND_EVERY
                car.send(cmd)
                score = f"{ema:+.2f}" if ema is not None else "  -- "
                print(f"\r{NAMES[cmd]:<9} ({why:<27}) score {score}  threshold {thr:+.2f}   ",
                      end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            car.send("S")
            time.sleep(0.05)
        print("\nStopped.")


def main():
    ap = argparse.ArgumentParser(description="Mind-controlled car (one BioAmp EXG Pill)")
    ap.add_argument("--port", help="Arduino Nano port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--calibrate", action="store_true", help="calibrate for the current person")
    ap.add_argument("--test", action="store_true", help="drive the car from the keyboard")
    a = ap.parse_args()
    if a.test:
        return test_car(Car())
    if not a.port:
        ap.error("--port is needed (Arduino IDE > Tools > Port shows it)")
    sensor = Sensor(a.port)
    if a.calibrate:
        calibrate(sensor)
    else:
        drive(sensor, Car())


if __name__ == "__main__":
    main()
