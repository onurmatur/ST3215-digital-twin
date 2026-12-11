# twin_model.py — Prediction model of the ST3215 digital twin
#
# The twin sees only the commands sent to the servo (G,<target>,<speed>,<accel>); it does NOT see
# the measured position. Measured − predicted = residual, the accuracy measure of the twin.
#
# The model is a grey-box chain of three blocks:
#
#   command ──[ CMD_DELAY ]──► PROFILE GENERATOR ──► profile ──[ MOTOR_DELAY ]──► position
#                                  (speed and acceleration limited)
#
#   1) CMD_DELAY    : effective time from the command leaving the PC until the servo's internal
#                     profile starts, as seen on the PC clock (USB + Pico + bus + servo, and the
#                     return of the measurement to the PC). 5 ms.
#   2) Profile generator: imitates the servo's internal motion planner (the "target" column of the
#                     recordings) with a time-optimal tracker. Speed limit = SPEED_SCALE × commanded
#                     speed; acceleration = min(ACCEL_SCALE × 100 × commanded accel, ACCEL_LIMIT).
#                     When leaving rest the profile starts at START_SPEED. If a new target arrives
#                     during a move, the profile continues from its current position and speed
#                     (assumption: this case was not observed in the identification session).
#   3) MOTOR_DELAY  : lag of the measured position behind the profile, a pure delay. 37 ms.
#
# Parameters: identified from Session 1 (random step test, 22 moves); the dead band is the servo's
# EEPROM setting. analysis.py reproduces the identification and the validation on Session 2.
#
# The same code is used live (bridge.py) and offline (analysis.py).

import math
from collections import deque

# ═══════════════════════════════ PARAMETERS ═══════════════════════════════
CMD_DELAY_S    = 0.005    # command → moment the profile starts (PC clock), s
MOTOR_DELAY_S  = 0.037    # profile → measured position, s
ACCEL_LIMIT    = 5120.0   # largest acceleration the servo applies, steps/s²
ACCEL_SCALE    = 1.02     # applied acceleration / (commanded accel × 100)
SPEED_SCALE    = 1.008    # applied peak speed / commanded speed
START_SPEED    = 50.0     # speed at which the profile starts when leaving rest, steps/s
DEADBAND       = 1.0      # distance the servo counts as "arrived", steps (EEPROM dead band)
SIM_STEP_S     = 0.001    # integration step of the model, s
HISTORY_S      = 0.5      # profile history kept for the motor delay, s
SYNC_WINDOW_S  = 1.0      # longest time the twin follows the measurement after torque is enabled

STEP_DEG = 360.0 / 4096.0
DEFAULT_SPEED = 2400      # used when a G command has no speed
DEFAULT_ACCEL = 50        # used when a G command has no acceleration


class TwinModel:
    """Predicts the servo position from commands (times in seconds, all on the same clock).

        m = TwinModel(start_pos, t0)
        m.command(t, target, speed, accel)   # moment a G command is sent
        m.prediction(t)                      # expected measured position at t (steps)
        m.profile_prediction(t)              # expected servo profile at t ("target" column)
        m.sync(t, measured_pos)              # set the twin to the measured position
    """

    def __init__(self, pos, t, cmd_delay=CMD_DELAY_S, motor_delay=MOTOR_DELAY_S,
                 accel_limit=ACCEL_LIMIT, start_speed=START_SPEED,
                 accel_scale=ACCEL_SCALE, speed_scale=SPEED_SCALE):
        self.cmd_delay = cmd_delay
        self.tau = motor_delay
        self.a_max = accel_limit
        self.v0 = start_speed
        self.a_scale = accel_scale
        self.v_scale = speed_scale
        self.pending = deque()               # (effective time, target, speed limit, acceleration)
        self._reset(float(pos), t)

    def _reset(self, pos, t):
        self.p = pos                         # profile position (steps)
        self.v = 0.0                         # profile speed (steps/s)
        self.target = pos
        self.v_max = float(DEFAULT_SPEED)
        self.a = self.a_max
        self.t_sim = t                       # time the integration has reached
        self.mp = pos                        # motor (measured) position
        self.history = deque([(t, pos, 0.0, pos)])   # (time, profile, motor speed, motor position)

    # ── inputs ──
    def command(self, t, target, speed=None, accel=None):
        """A G command was sent to the servo; it takes effect cmd_delay later."""
        speed = DEFAULT_SPEED if speed is None else speed
        accel = DEFAULT_ACCEL if accel is None else accel
        a = self.a_max if accel <= 0 else min(accel * 100.0 * self.a_scale, self.a_max)
        self.pending.append((t + self.cmd_delay, float(max(0, min(4095, target))),
                             float(max(1, speed)) * self.v_scale, a))

    def sync(self, t, pos):
        """Sets the twin to the measured position (at rest). Pending commands are kept."""
        pending = self.pending
        self._reset(float(pos), t)
        self.pending = pending

    # ── core ──
    def _advance(self, t_end):
        """Advances the profile and the motor up to t_end in fixed steps."""
        dt = SIM_STEP_S
        while self.t_sim + dt <= t_end + 1e-12:
            self.t_sim += dt
            while self.pending and self.pending[0][0] <= self.t_sim:
                _, self.target, self.v_max, self.a = self.pending.popleft()
            e = self.target - self.p
            if abs(e) <= DEADBAND and abs(self.v) <= self.a * dt * 2:
                self.v = 0.0                                   # stop inside the dead band
            else:
                # Eq. (1): speed from which braking at a stops exactly at the target
                v_des = math.copysign(min(self.v_max, math.sqrt(2.0 * self.a * abs(e))), e)
                if self.v == 0.0 and self.v0 > 0:              # leaving rest
                    self.v = math.copysign(min(self.v0, abs(v_des)), e)
                else:                                          # Eq. (2): acceleration-limited step
                    self.v += max(-self.a * dt, min(self.a * dt, v_des - self.v))
                self.p += self.v * dt
            # Eq. (3): the motor follows the profile with a pure delay
            new = self._from_history(self.t_sim - self.tau)
            v_motor = (new - self.mp) / dt
            self.mp = new
            self.history.append((self.t_sim, self.p, v_motor, self.mp))
        while len(self.history) > 2 and self.history[1][0] < self.t_sim - HISTORY_S:
            self.history.popleft()

    def _from_history(self, t, k=1):
        """Value at time t from the history: k=1 profile, k=2 motor speed, k=3 motor position."""
        g = self.history
        if t <= g[0][0]:
            return g[0][k]
        if t >= g[-1][0]:
            return g[-1][k]
        i = int((t - g[0][0]) / SIM_STEP_S)                    # the history is evenly spaced
        i = max(0, min(len(g) - 2, i))
        a, b = g[i], g[i + 1]
        if b[0] == a[0]:
            return b[k]
        return a[k] + (b[k] - a[k]) * (t - a[0]) / (b[0] - a[0])

    # ── outputs ──
    def profile_prediction(self, t):
        self._advance(t)
        return self._from_history(t)

    def prediction(self, t):
        """Expected measured position at time t (steps, fractional)."""
        self._advance(t)
        return self._from_history(t, 3)

    def speed_prediction(self, t):
        """Expected motor speed at time t (steps/s)."""
        self._advance(t)
        return self._from_history(t, 2)


class TwinMonitor:
    """Model + torque-state rules. bridge.py (live) and analysis.py (offline replay) use the same class.

      - While torque is off (T,0) the servo does not follow commands: the twin is set to the
        measured position at every measurement and monitoring is off.
      - When torque is enabled (T,1) the servo goes to its last stored target, which the twin does not
        know; the twin follows the measurement until the first G command or for SYNC_WINDOW_S,
        then monitoring starts and the measurement is no longer used.
    """

    def __init__(self, **model_params):
        self.model_params = model_params
        self.model = None
        self.torque = None                   # None: unknown
        self.t_sync = None                   # start of the torque-enable sync, if running
        self.last_pos = None
        self.pending_commands = []           # G commands that arrived before the first measurement

    @property
    def monitoring(self):
        return self.model is not None and self.torque is True and self.t_sync is None

    def command(self, t, text):
        """A command line sent to the servo. Only G and T affect the twin."""
        p = text.strip().upper().split(",")
        if p[0] == "T" and len(p) > 1:
            if p[1] == "1":
                self.torque, self.t_sync = True, t
            else:
                self.torque, self.t_sync = False, None
        elif p[0] == "G" and len(p) > 1:
            try:
                target = int(p[1])
                speed = int(p[2]) if len(p) > 2 else None
                accel = int(p[3]) if len(p) > 3 else None
            except ValueError:
                return
            if self.model is None:
                self.pending_commands.append((t, target, speed, accel))
                return
            if self.t_sync is not None and self.last_pos is not None:
                self.model.sync(t, self.last_pos)              # torque-enable phase is over
                self.t_sync = None
            if self.torque is None:                            # unknown state: assume torque on
                self.torque = True
            self.model.command(t, target, speed, accel)

    def measurement(self, t, pos):
        """One measurement. Returns a dict: prediction, profile, speed, residual (°), monitoring."""
        if self.model is None:
            self.model = TwinModel(pos, t, **self.model_params)
            for c in self.pending_commands:
                self.model.command(*c)
            self.pending_commands = []
        if self.torque is not True or (self.t_sync is not None and t - self.t_sync < SYNC_WINDOW_S):
            self.model.sync(t, pos)
        elif self.t_sync is not None:                          # sync window over: start monitoring
            self.model.sync(t, pos)
            self.t_sync = None
        self.last_pos = pos
        pred = self.model.prediction(t)
        return {"prediction": pred, "profile": self.model.profile_prediction(t),
                "speed": self.model.speed_prediction(t), "residual": (pos - pred) * STEP_DEG,
                "monitoring": self.monitoring}


def replay(meas_t, positions, command_lines, **model_params):
    """Offline: replays a recording with the same rules as the live twin in bridge.py.
      meas_t, positions : pc_perf_s and pos columns of the measurement CSV
      command_lines     : [(pc_perf_s, text), ...] from the command CSV (marker lines start with #)
      model_params      : optional TwinModel parameters (e.g. motor_delay=0.036)
    Returns a dict of lists as long as the measurements: prediction, profile, speed, residual, monitoring."""
    mon = TwinMonitor(**model_params)
    result = {k: [] for k in ("prediction", "profile", "speed", "residual", "monitoring")}
    ci = 0
    for t, pos in zip(meas_t, positions):
        while ci < len(command_lines) and command_lines[ci][0] <= t:
            tk, text = command_lines[ci]
            ci += 1
            text = str(text).strip()
            if text and not text.startswith("#"):
                mon.command(tk, text)
        r = mon.measurement(t, pos)
        for k in result:
            result[k].append(r[k])
    return result
