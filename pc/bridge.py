# bridge.py — ST3215 servo ↔ PC ↔ RoboDK bridge with the live digital twin
#
# What it does:
#   1) Opens the Pico's USB serial port and reads the "D,..." measurement lines.
#   2) Moves the "ST3215" mechanism in RoboDK to the measured angle, and a semi-transparent copy
#      ("ST3215 twin") to the angle the twin predicts from the commands alone (twin_model.py).
#   3) Writes every measurement, with the PC time and the twin's prediction, to a CSV file, and every
#      command sent to the servo, with the moment it was sent, to a second CSV file.
#      RoboDK is updated in a separate thread: the loop that reads and time-stamps the measurement
#      lines never waits for the RoboDK screen (see RoboDKView).
#   4) Runs the two test scenarios of the paper:
#        S  : Session 1, random step test (identification of the model parameters)
#        SN : Session 2, sine sweep (independent validation of the model)
#
# Requirements:
#   - pip install -r ../requirements.txt
#   - Pico plugged into USB with pico/main.py running, servo powered with 12 V.
#   - RoboDK open. If the ST3215 mechanism is not open, ../robodk/ST3215_station.rdk is loaded.
#
# Keyboard commands (type and press Enter):
#   S                       start / stop the random step test (Session 1)
#   SN                      start / stop the sine sweep (Session 2)
#   G,<pos>[,<speed>,<acc>] go to a target position, 0–4095   (example: G,2048,1000,20)
#   T,1 / T,0               enable / disable torque
#   R,<hz>                  measurement rate of the Pico, 1–200
#   C                       read the servo settings again (written to the settings file)
#   Esc                     clear what you have typed;  Ctrl+C: quit
#
# Output files (in the "recordings" folder next to this script):
#   twin_<date_time>.csv               one row per measurement
#   twin_<date_time>_commands.csv      one row per command, plus marker lines (#SCENARIO_START, ...)
#   twin_<date_time>_servo_config.txt  servo settings read at startup

import csv
import math
import os
import random
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import serial                                     # pyserial package
from robodk.robolink import Robolink, ITEM_TYPE_ROBOT, VISIBLE_ROBOT_AXIS_1_3D
from twin_model import TwinMonitor
try:
    import msvcrt                                 # Windows: read keys without waiting
except ImportError:
    msvcrt = None                                 # no keyboard commands outside Windows

# ═══════════════════════════════ SETTINGS ═══════════════════════════════
PORT            = "COM5"                          # the Pico's port (python -m serial.tools.list_ports -v)
MECHANISM_NAME  = "ST3215"                        # name of the mechanism in RoboDK
STATION_FILE    = "../robodk/ST3215_station.rdk"  # station loaded if the mechanism is not found
TORQUE_AT_START = 0      # 1: enable torque at startup, 0: disable, None: leave as it is.
                         # The scenarios enable torque themselves; the twin syncs to the measurement then.

# RoboDK angle = DIRECTION × servo angle + ZERO_OFFSET_DEG  (servo angle 0° at position 3720)
DIRECTION        = -1
ZERO_OFFSET_DEG  = 0.0

# ── Session 1: random step test (S) ──
# Random targets in the range below, a different speed–acceleration pair for each move.
# When a move finishes (moving = 0 and target reached) the scenario waits STEP_WAIT_S and sends the next one.
STEP_MIN_DEG        = 0.0                          # range, servo raw angle (position = deg × 4096/360)
STEP_MAX_DEG        = 360.0
STEP_DURATION_S     = 60.0                         # no new move is sent after this time
STEP_SPEEDS         = [500, 1000, 1500, 2000, 2400]   # steps/s
STEP_ACCELS         = [10, 25, 50, 100]                # ×100 steps/s²
STEP_MIN_DELTA_DEG  = 15.0                         # smallest angle between two consecutive targets
STEP_WAIT_S         = 0.5                          # wait after each move
STEP_TOLERANCE      = 4                            # target counted as reached within this many steps
STEP_TIMEOUT_S      = 5.0                          # shortest timeout per move
STEP_SEED           = 42                           # same seed = same move sequence

# ── Session 2: sine sweep (SN) ──
# position = center − amplitude·cos(2πft), starting at zero speed; the frequency increases step by step.
SINE_CENTER         = 2048
SINE_AMPLITUDE_DEG  = 30.0
SINE_FREQS          = [0.1, 0.2, 0.3, 0.5, 0.7, 1.0, 1.5]   # Hz
SINE_CYCLES         = 4          # full periods per frequency (the first one is discarded in the analysis)
SINE_MIN_S          = 3.0        # shortest duration per frequency
SINE_CMD_HZ         = 50         # targets sent per second
SINE_SPEED          = 2400       # speed limit in the G command (steps/s)
SINE_ACCEL          = 50         # acceleration in the G command (×100 steps/s²)
SINE_SAMPLE_HZ      = 200        # Pico measurement rate during the sweep
NORMAL_SAMPLE_HZ    = 50         # Pico measurement rate outside the sweep

# ── RoboDK ──
TWIN_ARM            = True                     # False: show only the measured arm
TWIN_ARM_NAME       = "ST3215 twin"
TWIN_ARM_COLOR      = [0.25, 0.55, 1.0, 0.35]  # R, G, B, opacity: semi-transparent blue
MODEL_MAX_HZ        = 50                       # RoboDK update rate, at most
STATUS_PRINT_S      = 0.5                      # console status line refresh interval, s

# Fields of the D lines (pico/main.py); replaced by the "H,..." header line if the Pico sends one.
DEFAULT_FIELDS = ["t_us", "seq", "pos", "target", "speed", "load", "voltage",
                  "temp", "current", "status", "moving", "read_us"]
TICKS_PERIOD = 1 << 30        # the Pico's ticks_us wraps around every 2^30 µs (~17.9 min)
ACCEL_SETTING_MAX = 50        # largest acceleration setting the servo applies (×100 steps/s²)


# ═══════════════════════════════ HELPERS ═══════════════════════════════
def pos_to_deg(pos):
    """Servo position (0–4095) → angle, 0° at position 3720."""
    return (pos - 3720) * 360.0 / 4096.0


def raw_deg_to_pos(deg):
    """Servo raw angle (0–360°) → position (0–4095)."""
    return max(0, min(4095, int(round(deg * 4096.0 / 360.0))))


def pos_diff(a, b):
    """Shortest difference between two positions (steps, −2048 … +2047)."""
    d = (a - b) % 4096
    return d - 4096 if d >= 2048 else d


def estimated_duration(distance, speed, accel):
    """Approximate duration (s) of a move with a trapezoidal speed profile (used for the timeout)."""
    a = max(1, min(accel, ACCEL_SETTING_MAX)) * 100.0
    v = max(speed, 1)
    if distance <= v * v / a:                  # peak speed not reached (triangular profile)
        return 2.0 * (distance / a) ** 0.5
    return distance / v + v / a


def wrap_angle(deg):
    """−180 ≤ angle < +180 (RoboDK joint limits)."""
    return (deg + 180.0) % 360.0 - 180.0


def setup_robodk():
    """Connects to RoboDK and finds the mechanism; loads the station if it is missing."""
    rdk = Robolink()
    servo = rdk.Item(MECHANISM_NAME, ITEM_TYPE_ROBOT)
    if not servo.Valid():
        station = (Path(__file__).resolve().parent / STATION_FILE).resolve()
        if station.exists():
            print(f"'{MECHANISM_NAME}' is not open, loading the station: {station.name}")
            rdk.AddFile(str(station))
            servo = rdk.Item(MECHANISM_NAME, ITEM_TYPE_ROBOT)
    if not servo.Valid():
        raise SystemExit(f"No mechanism named '{MECHANISM_NAME}' was found in RoboDK.")
    return servo


def find_item(rdk, name, item_type):
    """The item with exactly this name, or None (RoboDK's Item() may return the closest match)."""
    item = rdk.Item(name, item_type)
    return item if item.Valid() and item.Name() == name else None


def setup_twin_arm(servo):
    """Finds the twin arm in the station or creates it by copying the mechanism once.
    Returns the RoboDK item, or None (then only the measured arm is shown; logging is not affected)."""
    if not TWIN_ARM:
        return None
    rdk = servo.RDK()
    try:
        arm = find_item(rdk, TWIN_ARM_NAME, ITEM_TYPE_ROBOT)
        if arm is None:
            try:
                servo.Copy(False)                         # without attached items
            except TypeError:
                servo.Copy()                              # older RoboDK API
            arm = rdk.Paste(servo.Parent())               # same parent → same base position
            if isinstance(arm, list):
                arm = arm[0] if arm else None
            if arm is None or not arm.Valid():
                raise RuntimeError("the mechanism could not be copied")
            arm.setName(TWIN_ARM_NAME)
            print(f"RoboDK: twin arm '{TWIN_ARM_NAME}' created (save the station to keep it).")
        arm.setColor(TWIN_ARM_COLOR)
        arm.setVisible(False)                             # shown once the twin starts monitoring
        return arm
    except Exception as e:
        print(f"RoboDK: the twin arm could not be set up ({e}); only the measured arm is shown.")
        return None


# ═══════════════════════════════ RoboDK VIEW ═══════════════════════════════
class RoboDKView(threading.Thread):
    """Moves the measured arm and the twin arm in RoboDK, in its own thread.

    A RoboDK update can take a whole screen refresh (~15 ms per call was measured on 11 Dec 2026
    with the twin arm visible). If the main loop waited for it, the measurement lines would queue
    up in the serial buffer and get late PC time stamps (median +16 ms in that recording).
    The main loop therefore only hands over the newest angles and never waits for RoboDK.
    Both arms are moved with one call, so RoboDK redraws the screen once per update."""

    def __init__(self, servo, twin_arm):
        super().__init__(daemon=True)
        self.servo, self.twin_arm = servo, twin_arm
        self.rdk = servo.RDK()
        self.lock = threading.Lock()
        self.new_data = threading.Event()
        self.running = True
        self.latest = None        # (pc_perf of the line, measured angle, twin angle, monitoring)
        self.finished = None      # last completed update: (setJoints ms, line arrival → done ms)
        self.message = None       # text for the console
        self.twin_visible = False

    # ── called by the main loop (return immediately) ──
    def show(self, pc_perf, angle, twin_angle, monitoring):
        with self.lock:
            self.latest = (pc_perf, angle, twin_angle, monitoring)
        self.new_data.set()

    def take_finished(self):
        """The update completed since the previous call, or None."""
        with self.lock:
            done, self.finished = self.finished, None
        return done

    def take_message(self):
        with self.lock:
            text, self.message = self.message, None
        return text

    def stop(self):
        self.running = False
        self.new_data.set()
        self.join(timeout=1.0)

    # ── RoboDK thread ──
    def _twin_off(self, e):
        self.twin_arm = None
        with self.lock:
            self.message = f"RoboDK twin arm switched off ({e}); logging continues."

    def _update(self, angle, twin_angle, monitoring):
        arm = self.twin_arm
        if arm is not None and monitoring != self.twin_visible:
            try:
                if monitoring:
                    arm.setVisible(True, VISIBLE_ROBOT_AXIS_1_3D)   # only the moving link
                else:
                    arm.setVisible(False)
                self.twin_visible = monitoring
            except Exception as e:                  # e.g. the twin arm was deleted in RoboDK
                self._twin_off(e)
                arm = None
        if arm is not None and self.twin_visible:
            try:
                try:
                    self.rdk.setJoints([self.servo, arm], [[angle], [twin_angle]])   # one redraw
                except AttributeError:              # older RoboDK API: two calls
                    self.servo.setJoints([angle])
                    arm.setJoints([twin_angle])
                return
            except Exception as e:
                self._twin_off(e)
        self.servo.setJoints([angle])

    def run(self):
        period = 1.0 / MODEL_MAX_HZ
        last = -1.0
        while self.running:
            if not self.new_data.wait(0.2):
                continue
            wait = last + period - time.perf_counter()
            if wait > 0:
                time.sleep(wait)                    # at most MODEL_MAX_HZ updates per second
            self.new_data.clear()
            with self.lock:
                item = self.latest
            if item is None or not self.running:
                continue
            pc_perf, angle, twin_angle, monitoring = item
            t0 = time.perf_counter()
            try:
                self._update(angle, twin_angle, monitoring)
            except Exception as e:
                with self.lock:
                    self.message = f"RoboDK update failed ({e}); logging continues."
                time.sleep(0.5)
                continue
            t1 = time.perf_counter()
            last = t0
            with self.lock:
                self.finished = ((t1 - t0) * 1000.0, (t1 - pc_perf) * 1000.0)


# ═══════════════════════════════ SCENARIOS ═══════════════════════════════
class StepScenario:
    """Session 1: random step test."""

    def __init__(self, send, log, say):
        self.send = send          # sends a command to the Pico (logged)
        self.log = log            # writes a marker line to the command CSV
        self.say = say            # prints a message on the console
        self.active = False

    def _random_steps(self, start_pos):
        rng = random.Random(STEP_SEED)
        low = raw_deg_to_pos(STEP_MIN_DEG)
        high = raw_deg_to_pos(STEP_MAX_DEG)
        min_step = raw_deg_to_pos(STEP_MIN_DELTA_DEG)
        pairs = [(v, a) for v in STEP_SPEEDS for a in STEP_ACCELS]
        rng.shuffle(pairs)
        previous, n = start_pos, 0
        while True:
            # A target at least STEP_MIN_DELTA_DEG away from the previous one. The servo does not
            # pass through the 0/4095 boundary, so the path it takes is the plain difference.
            while True:
                target = rng.randint(low, high)
                if previous is None or abs(target - previous) >= min_step:
                    break
            speed, accel = pairs[n % len(pairs)]
            n += 1
            previous = target
            yield target, speed, accel

    def start(self, values):
        start_pos = values["pos"] if values else None
        self.steps = self._random_steps(start_pos)
        low, high = raw_deg_to_pos(STEP_MIN_DEG), raw_deg_to_pos(STEP_MAX_DEG)
        self.move = 0
        self.target = None
        self.wait = STEP_WAIT_S                    # short wait for the torque to come on
        self.timeout = STEP_TIMEOUT_S
        self.t_start = time.perf_counter()
        self.state, self.t_state = "WAITING", self.t_start
        self.active = True
        self.log(f"#SCENARIO_START mode=random seed={STEP_SEED} range={low}-{high} "
                 f"duration={STEP_DURATION_S}")
        self.say(f"Random step test started: position {low}–{high}, {STEP_DURATION_S:.0f} s. "
                 f"Type S to stop.")
        self.send("T,1")

    def finish(self, reason):
        self.active = False
        self.log(f"#SCENARIO_END mode=random reason={reason} moves={self.move}")
        self.say(f"Random step test finished ({reason}), {self.move} moves.")

    def tick(self, values):
        """Called on every pass of the main loop; sends the move that is due."""
        if not self.active:
            return
        now = time.perf_counter()
        if self.state == "MOVING":
            arrived = (values is not None and values["moving"] == 0 and
                       abs(pos_diff(values["pos"], self.target)) <= STEP_TOLERANCE)
            # in the first ~150 ms after the command the servo may not have started moving yet
            if (arrived and now - self.t_state >= 0.15) or now - self.t_state > self.timeout:
                if not arrived:
                    self.say(f"! Move {self.move}: timeout, moving on to the next one")
                    self.log(f"#TIMEOUT move={self.move}")
                self.state, self.t_state = "WAITING", now
            return
        if now - self.t_state < self.wait:
            return
        if now - self.t_start >= STEP_DURATION_S:
            self.finish("time_up")
            return
        target, speed, accel = next(self.steps)
        start_pos = values["pos"] if values else self.target
        distance = abs(target - start_pos) if start_pos is not None else 4096
        self.timeout = max(STEP_TIMEOUT_S, 1.5 * estimated_duration(distance, speed, accel) + 1.0)
        self.move += 1
        self.target, self.wait = target, STEP_WAIT_S
        self.send(f"G,{target},{speed},{accel}")
        self.say(f"→ [{self.move}] G,{target},{speed},{accel}  ({target * 360 / 4096:.1f}°)")
        self.state, self.t_state = "MOVING", now


class SineScenario:
    """Session 2: sine sweep."""

    def __init__(self, send, log, say):
        self.send, self.log, self.say = send, log, say
        self.active = False

    def start(self, values):
        self.A = int(round(SINE_AMPLITUDE_DEG * 4096 / 360))
        self.fi = -1
        self.active = True
        self.log(f"#SCENARIO_START mode=sine center={SINE_CENTER} amplitude={self.A} "
                 f"freqs={'/'.join(str(f) for f in SINE_FREQS)} "
                 f"cycles={SINE_CYCLES} cmd_hz={SINE_CMD_HZ} sample_hz={SINE_SAMPLE_HZ}")
        self.send("T,1")
        self.send(f"R,{SINE_SAMPLE_HZ}")
        total = sum(max(SINE_CYCLES / f, SINE_MIN_S) + 1.5 for f in SINE_FREQS)
        self.say(f"Sine sweep started: ±{SINE_AMPLITUDE_DEG:.0f}°, {len(SINE_FREQS)} frequencies, "
                 f"about {total:.0f} s. Type SN to stop.")
        self._go_to_start()

    def _go_to_start(self):
        # starting point of the sine (center − amplitude); go there and wait 1.5 s
        self.send(f"G,{SINE_CENTER - self.A},{SINE_SPEED},{SINE_ACCEL}")
        self.phase, self.t_state = "PREP", time.perf_counter()

    def finish(self, reason):
        if self.phase == "SINE":
            self.log(f"#SINE_END f={SINE_FREQS[self.fi]}")
        self.active = False
        self.send(f"R,{NORMAL_SAMPLE_HZ}")
        self.log(f"#SCENARIO_END mode=sine reason={reason}")
        self.say(f"Sine sweep finished ({reason}).")

    def tick(self, values):
        if not self.active:
            return
        now = time.perf_counter()
        if self.phase == "PREP":
            if now - self.t_state < 1.5:
                return
            self.fi += 1
            if self.fi >= len(SINE_FREQS):
                self.finish("completed")
                return
            f = SINE_FREQS[self.fi]
            self.duration = max(SINE_CYCLES / f, SINE_MIN_S)
            self.t0 = self.next_send = now
            self.phase = "SINE"
            self.log(f"#SINE_START f={f} amplitude={self.A} center={SINE_CENTER}")
            self.say(f"→ sine {f} Hz, {self.duration:.1f} s")
            return
        t = now - self.t0
        f = SINE_FREQS[self.fi]
        if t >= self.duration:
            self.log(f"#SINE_END f={f}")
            self._go_to_start()
            return
        # fixed time grid: the next send time advances by exactly one period
        if now >= self.next_send:
            target = int(round(SINE_CENTER - self.A * math.cos(2 * math.pi * f * t)))
            self.send(f"G,{target},{SINE_SPEED},{SINE_ACCEL}")
            self.next_send += 1.0 / SINE_CMD_HZ
            if self.next_send < now:                 # fell far behind: don't try to catch up
                self.next_send = now + 1.0 / SINE_CMD_HZ


class Keyboard:
    """Collects keys without stopping the program; returns the command when Enter is pressed."""

    def __init__(self):
        self.buffer = ""

    def read_new(self):
        if msvcrt is None:
            return None
        while msvcrt.kbhit():
            ch = msvcrt.getwch()
            if ch in ("\r", "\n"):
                command, self.buffer = self.buffer.strip().upper(), ""
                return command
            elif ch == "\x08":                     # Backspace
                self.buffer = self.buffer[:-1]
            elif ch == "\x1b":                     # Esc
                self.buffer = ""
            elif ch in ("\x00", "\xe0"):           # arrow keys etc.: discard the second byte
                msvcrt.getwch()
            elif ch.isprintable():
                self.buffer += ch
        return None


# ═══════════════════════════════ MAIN PROGRAM ═══════════════════════════════
def main():
    if os.name == "nt":
        os.system("")          # enables the line-erase code (\033[K) in the Windows console
    servo = setup_robodk()
    print(f"RoboDK: '{MECHANISM_NAME}' found.")
    try:
        ser = serial.Serial(PORT, 115200, timeout=0.02)   # baud is not used on USB, pyserial needs a value
    except serial.SerialException as e:
        raise SystemExit(f"Could not open {PORT}. Thonny may be open; close it and try again.\n{e}")
    print(f"{PORT} opened.")

    log_dir = Path(__file__).resolve().parent / "recordings"
    log_dir.mkdir(exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = log_dir / f"twin_{stamp}.csv"
    config_path = log_dir / f"twin_{stamp}_servo_config.txt"
    command_path = log_dir / f"twin_{stamp}_commands.csv"
    csv_file = open(csv_path, "w", newline="", encoding="utf-8")
    config_file = open(config_path, "w", encoding="utf-8")
    command_file = open(command_path, "w", newline="", encoding="utf-8")
    command_writer = csv.writer(command_file)
    command_writer.writerow(["pc_time_s", "pc_perf_s", "command"])
    writer = None                  # the measurement CSV header is written with the first D line

    def log_command(text, t_perf=None):
        """Writes a time-stamped line to the command CSV."""
        t_perf = time.perf_counter() if t_perf is None else t_perf
        command_writer.writerow([f"{time.time():.6f}", f"{t_perf:.6f}", text])
        command_file.flush()

    monitor = TwinMonitor()        # live twin: sees only the commands (twin_model.py)

    def send_command(text):
        """Sends a command line to the Pico, logs the moment it was sent and gives it to the twin."""
        ser.write((text + "\r\n").encode("ascii"))
        t_perf = time.perf_counter()
        log_command(text, t_perf)
        monitor.command(t_perf, text)

    fields = list(DEFAULT_FIELDS)
    keyboard = Keyboard()

    # The Pico is already sending D lines: discard old lines, request the settings and the header (C).
    ser.reset_input_buffer()
    send_command("C")
    if TORQUE_AT_START is not None:
        send_command(f"T,{TORQUE_AT_START}")

    t_us_prev = None
    t_us_add = 0
    last_status_time = 0.0
    n_samples = n_samples_last = 0
    rate_hz = 0.0
    last_line = None
    last_twin = None

    def print_status():
        if not last_line:
            return
        d, angle = last_line
        twin = ("twin: monitoring off" if last_twin is None or not last_twin["monitoring"]
                else f"residual {last_twin['residual']:+5.2f}°")
        sys.stdout.write(
            f"\rpos {d['pos']:4d}  target {d['target']:4d}  angle {angle:7.1f}°  "
            f"{d['voltage'] / 10:4.1f} V  {d['temp']:2d} °C  {d['current'] * 6.5:6.1f} mA  "
            f"{rate_hz:3.0f} Hz  {twin}  > {keyboard.buffer}\033[K")
        sys.stdout.flush()

    def print_line(text):
        sys.stdout.write("\r\033[K" + text + "\n")
        print_status()

    scenarios = {"S": StepScenario(send_command, log_command, print_line),
                 "SN": SineScenario(send_command, log_command, print_line)}
    scenario = scenarios["S"]

    view = RoboDKView(servo, setup_twin_arm(servo))   # RoboDK is updated in its own thread
    view.start()

    print("Running. Session 1: S   Session 2: SN   (or a command such as G,2048). "
          "Ctrl+C to quit.\n")
    try:
        while True:
            # 1) keyboard
            command = keyboard.read_new()
            if command in scenarios:
                if scenario.active:
                    scenario.finish("stopped_by_user")
                else:
                    scenario = scenarios[command]
                    scenario.start(last_line[0] if last_line else None)
            elif command:
                send_command(command)
                print_line(f"→ {command}")

            # 2) scenario: send the command that is due
            scenario.tick(last_line[0] if last_line else None)

            # 3) serial port: one line (waits at most 20 ms)
            raw = ser.readline()
            if not raw:
                print_status()
                continue
            pc_time = time.time()             # moment the line reached the PC (Unix, s)
            pc_perf = time.perf_counter()     # the same moment, high-resolution counter (s)
            line = raw.decode("ascii", errors="replace").strip()
            if not line:
                continue
            kind, _, body = line.partition(",")

            if kind == "D":
                chunk = body.split(",")
                if len(chunk) != len(fields):
                    continue                    # partial or corrupt line
                try:
                    values = dict(zip(fields, (int(p) for p in chunk)))
                except ValueError:
                    continue

                # continuous Pico time (independent of the ticks_us wrap-around)
                t = values["t_us"]
                if t_us_prev is not None and t < t_us_prev:
                    t_us_add += TICKS_PERIOD
                t_us_prev = t
                pico_t_us = t + t_us_add

                servo_angle = pos_to_deg(values["pos"])
                robodk_angle = wrap_angle(DIRECTION * servo_angle + ZERO_OFFSET_DEG)

                # twin prediction and residual (the measurement is used only for syncing while
                # torque is off and right after it is enabled)
                tw = monitor.measurement(pc_perf, values["pos"])

                # RoboDK: hand over the newest angles; the RoboDK thread updates the screen at most
                # MODEL_MAX_HZ times per second. An update that finished since the previous line is
                # written on this row:
                #   robodk_ms         : duration of the RoboDK call
                #   robodk_latency_ms : from the line reaching the PC until RoboDK finished the update
                twin_angle = wrap_angle(DIRECTION * pos_to_deg(tw["prediction"]) + ZERO_OFFSET_DEG)
                view.show(pc_perf, robodk_angle, twin_angle, tw["monitoring"])
                done = view.take_finished()
                if done is None:
                    robodk_updated, robodk_ms, robodk_latency_ms = 0, "", ""
                else:
                    robodk_updated, robodk_ms, robodk_latency_ms = 1, f"{done[0]:.3f}", f"{done[1]:.3f}"
                text = view.take_message()
                if text:
                    print_line(text)

                if writer is None:
                    writer = csv.writer(csv_file)
                    writer.writerow(["pc_time_s", "pc_perf_s", "pico_t_us"] + fields +
                                    ["servo_angle_deg", "robodk_angle_deg", "robodk_updated",
                                     "robodk_ms", "robodk_latency_ms", "twin_pos", "twin_profile",
                                     "twin_speed", "residual_deg", "monitoring"])
                writer.writerow([f"{pc_time:.6f}", f"{pc_perf:.6f}", pico_t_us] +
                                [values[a] for a in fields] +
                                [f"{servo_angle:.2f}", f"{robodk_angle:.2f}", robodk_updated,
                                 robodk_ms, robodk_latency_ms, f"{tw['prediction']:.2f}",
                                 f"{tw['profile']:.2f}", f"{tw['speed']:.1f}",
                                 f"{tw['residual']:.3f}", int(tw["monitoring"])])
                n_samples += 1
                last_line = values, servo_angle
                last_twin = tw

            elif kind == "H":                   # header: field names of the D lines
                fields = body.split(",")
            elif kind == "I":                   # servo info and settings
                config_file.write(line + "\n")
                config_file.flush()
                if not line.startswith("I,cfg,"):
                    print_line(line)
            elif kind in ("A", "X"):            # command acknowledgment, error
                print_line(line)

            if pc_perf - last_status_time >= STATUS_PRINT_S:
                elapsed = pc_perf - last_status_time if last_status_time else STATUS_PRINT_S
                rate_hz = (n_samples - n_samples_last) / elapsed
                last_status_time = pc_perf
                n_samples_last = n_samples
                csv_file.flush()
                print_status()

    except KeyboardInterrupt:
        print("\n\nStopped.")
    finally:
        view.stop()
        ser.close()
        csv_file.close()
        config_file.close()
        command_file.close()
        print(f"{n_samples} measurements saved: {csv_path}")


if __name__ == "__main__":
    main()
