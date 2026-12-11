# main.py — Raspberry Pi Pico 2 W  ↔  ST3215 bus servo bridge
#
# ════════════════════════════ OVERVIEW ════════════════════════════
# This program acts as a bridge between the Pico and the ST3215 servo:
#   1) At startup it reads the servo's settings once and, for each setting, writes a line
#      of the form "I,cfg,<name>,<value>,<unit>"
#      (example: I,cfg,max_temp,70,C). Settings written:
#        From EEPROM: firmware, hw_version, id, baud, response_level,
#          min_angle_limit, max_angle_limit, max_temp, max_voltage, min_voltage,
#          max_torque, phase_bits, protection_bits, led_alarm_bits, pos_P,
#          pos_D, pos_I, min_start_torque, deadband_pos, deadband_neg,
#          protection_current, angle_resolution, pos_offset_raw, operating_mode,
#          hold_torque, protection_time, overload_torque, speed_P, overcurrent_time, speed_I
#        From RAM: torque_on, accel, goal_pos, goal_speed, torque_limit, lock
#   2) It reads the servo's current state at regular intervals and sends lines
#      to the computer over USB in this form:
#        D,<t_us>,<seq>,<pos>,<target>,<speed>,<load>,<voltage>,<temp>,<current>,<status>,<moving>,<read_us>
#      (example: D,278233044,420,2048,2048,0,0,123,33,0,0,0,993)
#   3) It applies the commands coming from the computer (target position, torque on/off,
#      send rate, settings).
#
# The field names of the H/D lines become the column names of the recordings.
#
# ═══════════════════════════ WIRING ═══════════════════════════
# Resistor-based half-duplex connection (a single data wire for both transmit and receive):
#   GP0 (pin 1) TX --[1k]--+---- servo DATA (white wire, connector pin 1)
#   GP1 (pin 2) RX --------+
#   3V3 (pin 36) --[10k]---+        (pull-up: the line sits at 3.3 V when idle)
#   Pico GND (pin 38) and servo GND (black wire) MUST be common.
#   Servo VCC (red wire) is powered from a separate 12 V adapter.
#
# ═════════════════════ PICO → COMPUTER LINES ═════════════════════
# The first letter of each line tells the line type:
#
# H  Header: order of the fields in the D lines. Sent once at startup:
#    H,t_us,seq,pos,target,speed,load,voltage,temp,current,status,moving,read_us
#
# D  Data: measurement line sent at regular intervals.
#    D,<t_us>,<seq>,<pos>,<target>,<speed>,<load>,<voltage>,<temp>,<current>,<status>,<moving>,<read_us>
#      t_us      : Estimate of the measurement instant, microseconds since the Pico booted.
#                  Start of the read + half of the read duration. Wraps to zero every ~17.9 minutes.
#      seq       : Measurement sequence number. A skipped number = a lost measurement.
#      pos       : 0–4095, 1 step = 360/4096 = 0.088°. 2048 = middle position.
#      target    : Point the servo's internal planner is currently driving the motor to (same unit).
#                  target − pos = tracking error.
#      speed     : Current speed, steps/s (1 step/s ≈ 0.0146 RPM). Negative = reverse direction.
#      load      : PWM duty cycle driving the motor, in 0.1% units (1000 = 100%). Negative = reverse direction.
#                  Not the actual torque, only an approximate indicator of torque.
#      voltage   : 0.1 V units (123 = 12.3 V).
#      temp      : °C.
#      current   : Motor phase current, 6.5 mA units (100 = 650 mA).
#      status    : Error bits (0 = no error). If there are several errors they are added:
#                    1 = voltage out of range, 2 = magnetic encoder error,
#                    4 = overtemperature, 8 = overcurrent, 32 = overload.
#      moving    : 1 = moving, 0 = stopped.
#      read_us   : How many microseconds it took the Pico to read this line from the servo.
#
# I,cfg  Servo settings. Sent at startup and on the C command. Format: I,cfg,<name>,<value>,<unit>
#    From EEPROM (persistent settings, addresses 0–39):
#      firmware               Firmware version (major.minor)
#      hw_version             Servo hardware version (major.minor)
#      id                     Servo's number on the bus (factory: 1)
#      baud                   Communication speed, bps (factory: 1000000)
#      response_level         0 = replies only to reads and ping, 1 = replies to every command
#      min_angle_limit        Smallest position the servo can go to, steps
#      max_angle_limit        Largest position the servo can go to, steps
#      max_temp               Protection kicks in at this temperature, °C
#      max_voltage            Upper voltage limit, V
#      min_voltage            Lower voltage limit, V
#      max_torque             Value loaded into the torque limit at startup, %
#      phase_bits             Direction and unit settings (bitwise)
#      protection_bits        Which errors cut motor power (bitwise, same order as the status bits)
#      led_alarm_bits         Which errors make the LED blink (bitwise)
#      pos_P / pos_D / pos_I  PID gains of the position control loop
#      min_start_torque       Lowest torque applied for the motor to start moving, %
#      deadband_pos / deadband_neg   Stops when this many steps from the target, steps
#      protection_current     Current limit, mA
#      angle_resolution       Encoder resolution multiplier (factory: 1)
#      pos_offset_raw         Zero-point offset (raw value, factory: 0)
#      operating_mode         position / constant_speed / pwm / step (ours: position)
#      hold_torque            Torque applied under overload protection, %
#      protection_time        How long the overload must last to trigger protection, ms
#      overload_torque        Torque threshold counted as overload, %
#      speed_P / speed_I      Speed control loop gains (in constant speed mode)
#      overcurrent_time       Time for overcurrent to trigger protection, ms
#    From RAM (current command registers, addresses 40–55; cleared when the servo powers off):
#      torque_on              0 = motor idle, 1 = motor energized
#      accel                  Acceleration/deceleration value (0 = fastest)
#      goal_pos               Last written target position, steps
#      goal_speed             Last written speed, steps/s
#      torque_limit           Current torque limit, %
#      lock                   1 = writes to EEPROM are not persistent (we never write to EEPROM)
#
# A  Command acknowledgment:  A,<command letter>,<1 = success / 0 = servo did not reply>
# I  Info message:            I,servo ready,id=1
# X  Error message:           e.g. X,read error,<seq>
#
# ═════════════════════ COMPUTER → PICO COMMANDS ═════════════════════
# Each command is a single line ending with Enter:
#   G,<pos>[,<speed>,<acc>]   Go to target position.  Example: G,2048,1000,20
#   T,<1|0>                   Enable / disable torque.  T,0 → the servo can be turned by hand
#   R,<hz>                    Change the data send rate (1–200)
#   C                         Print the settings and the header line again

from machine import UART, Pin
import sys
import select
import time

# ═══════════════════════════════ SETTINGS ═══════════════════════════════
SERVO_ID = 1          # The servo's bus number. Factory setting is 1; we didn't change it.
                      # If there were several servos on the same line, each would get a different ID.

BAUD = 1000000        # Communication speed, bits/second. 1 Mbps = 1000000 bps.
                      # This is the factory setting of the ST series; it must match the servo.

PIN_TX = 0            # GP0 (physical pin 1): Pico → servo
PIN_RX = 1            # GP1 (physical pin 2): servo → Pico

RATE_HZ = 50          # How many D lines per second to send to the computer.
                      # Recommended: 50 Hz. 20–50 Hz is enough to show the model in RoboDK smoothly.
                      # Upper limit: 200 Hz (the R command does not allow going above it). One read takes
                      # ~1 ms, and printing the line over USB also takes some time, so
                      # anything above 200 Hz is not reliable.
                      # Can be changed at runtime with the R command (e.g. R,2 → 2 lines per second).

# ═══════════════════════ SERVO PROTOCOL CONSTANTS ═══════════════════════
# In the Feetech STS protocol, every packet the Pico sends looks like this:
#
#   0xFF  0xFF  ID  LEN  INSTR  PARAM_1  PARAM_2  (as many as there are parameters)  CHECKSUM
#
#   0xFF 0xFF : Header. 0xFF is 255 in hexadecimal (all 8 bits set). Two consecutive
#               0xFF bytes mean "a new packet starts"; the servo finds the start of the packet here.
#   ID        : Which servo the packet is for (ours is 1).
#   LEN       : Number of bytes after LEN = 1 (INSTR) + N (parameters) + 1 (CHECKSUM)
#               = N + 2. Hence the "+2".
#   INSTR     : What to do: PING, READ or WRITE (below).
#   CHECKSUM  : Error check. The lowest 8 bits of the sum ID + LEN + INSTR + parameters
#               are taken and inverted. The receiver does the same calculation; if it doesn't match, the packet is corrupt.
#
# The servo's reply has the same structure, except that an ERROR byte comes instead of INSTR:
#
#   0xFF  0xFF  ID  LEN  ERROR  DATA_1  DATA_2  (as many as the requested data)  CHECKSUM
#
#   ERROR 0 means no problem. LEN here is also = 1 (ERROR) + N (data) + 1 (CHECKSUM).

INST_PING  = 0x01   # "Are you there?" Carries no data; the servo responds with an empty reply packet.
                    # We use it at startup to test the connection.
INST_READ  = 0x02   # Read from the servo's memory. Parameters: [start address, number of bytes].
                    # The servo sends the requested number of bytes starting from that address in its reply.
INST_WRITE = 0x03   # Write to the servo's memory. Parameters: [start address, 1st data byte,
                    # 2nd data byte, ... as many as the bytes to write]. The servo writes the bytes in order
                    # starting from the start address.
                    # Commands like target position, speed and torque on/off are given with this.

# The servo's memory has two sections:
#   EEPROM (addresses 0–39) : Persistent settings. Not erased when the servo powers off.
#   RAM    (addresses 40–70): Commands (40–55) and live measurements (56–70). Cleared at power off.
# In 2-byte values the low byte comes first (little-endian).
ADDR_EEPROM_START  = 0     # Address where the settings start
EEPROM_LEN         = 40    # 0..39 = 40 bytes
ADDR_RAM_CMD_START = 40    # Address where the command registers start
RAM_CMD_LEN        = 16    # 40..55 = 16 bytes

ADDR_TORQUE_ENABLE = 40    # Torque switch:
                           #   1 = motor energized: holds its position and obeys target commands.
                           #   0 = motor idle: can be turned by hand, the position is still read.
                           #   (2 = damping mode, 128 = take the current position as 2048;
                           #    we don't use these two.)
ADDR_ACC           = 41    # 41: acceleration, 42–43: target position, 44–45: (unused in position mode),
                           # 46–47: speed. The target command writes the 7 bytes starting at 41 in one go.
ADDR_STATE_START   = 56    # Address where the live measurements start
STATE_LEN          = 15    # 56..70 = 15 bytes

BAUD_CODES = {0: 1000000, 1: 500000, 2: 250000, 3: 128000,
              4: 115200, 5: 76800, 6: 57600, 7: 38400}   # meaning of the baud code in EEPROM
MODES = {0: "position", 1: "constant_speed", 2: "pwm", 3: "step"}   # operating mode code in EEPROM

# ═══════════════════════════════ HARDWARE ═══════════════════════════════
# We connect the Pico's internal UART0 unit to pins GP0 (TX) and GP1 (RX).
#   timeout=0, timeout_char=0 : uart.read() returns without waiting if there is no data;
#                               we manage the waiting ourselves inside transact().
#   rxbuf=256                 : 256-byte buffer for incoming bytes (our longest reply is ~50 bytes).
uart = UART(0, baudrate=BAUD, tx=Pin(PIN_TX), rx=Pin(PIN_RX),
            timeout=0, timeout_char=0, rxbuf=256)


# ═══════════════════════════ PROTOCOL LAYER ═══════════════════════════
# This section knows "how to talk" to the servo: it builds the packet, sends it,
# waits for the reply and validates it. The functions built on top of it (read position, write target)
# just call read_block() and transact() without knowing these details.

def build_packet(sid, inst, params=b""):
    """
    Builds the raw packet to be sent to the servo.
      sid    : servo ID
      inst   : instruction (INST_PING / INST_READ / INST_WRITE)
      params : parameter bytes
    Example: build_packet(1, INST_PING) → FF FF 01 02 01 FB
    """
    length = len(params) + 2                      # INSTR + parameters + CHECKSUM
    body = bytes([sid, length, inst]) + bytes(params)
    checksum = (~sum(body)) & 0xFF                # low 8 bits of the sum, inverted
    return b"\xff\xff" + body + bytes([checksum])


def parse_response(resp, nparams):
    """
    Decodes and validates the servo's reply.
      resp    : received bytes
      nparams : expected number of data bytes
    Returns: (error_byte, data), or None if no packet is found / the checksum doesn't match.
    """
    i = resp.find(b"\xff\xff")                    # find the header
    if i < 0 or len(resp) < i + 6 + nparams:      # 6 = FF FF ID LEN ERR CHECKSUM
        return None
    sid, length, err = resp[i + 2], resp[i + 3], resp[i + 4]
    data = resp[i + 5 : i + 5 + nparams]
    chk = resp[i + 5 + nparams]
    if ((~(sid + length + err + sum(data))) & 0xFF) != chk:
        return None                               # corrupt packet
    return err, data


def transact(pkt, nparams, timeout_us=3000):
    """
    A single request-reply transaction: sends the packet and waits for the servo's reply.
      pkt        : packet to send (built with build_packet)
      nparams    : number of data bytes expected in the reply (0 for ping and write)
      timeout_us : maximum time to wait for the reply, microseconds
    Returns: result of parse_response(), or None if no reply arrives.

    Important: since TX and RX are connected to the same data wire, the Pico also reads back
    the packet it sent on RX (echo). So first as many bytes as the packet we sent are
    discarded; the rest is the servo's reply.
    """
    while uart.any():                             # clear bytes left over from the previous transaction
        uart.read()
    uart.write(pkt)
    while not uart.txdone():                      # wait until the last bit has left the line
        pass

    need = len(pkt) + 6 + nparams                 # echo + reply packet
    buf = b""
    t0 = time.ticks_us()
    while len(buf) < need:
        n = uart.any()
        if n:
            buf += uart.read(n)
        elif time.ticks_diff(time.ticks_us(), t0) > timeout_us:
            return None                           # the servo didn't reply in time
    return parse_response(buf[len(pkt):], nparams)  # discard the echo and decode the reply


def read_block(addr, n):
    """
    Reads n bytes from the servo's memory starting at address addr.
    Returns: n bytes of data, or None on error.
    """
    r = transact(build_packet(SERVO_ID, INST_READ, bytes([addr, n])), n)
    return None if r is None else r[1]


# ═══════════════════════════════ HELPERS ═══════════════════════════════
def u16(b, i):
    """2-byte number from bytes i and i+1 of array b (low byte first)."""
    return b[i] | (b[i + 1] << 8)


def signed15(v):
    """
    In position and speed the sign is given by bit 15 (sign-magnitude format):
    if bit 15 = 1 the number is negative, and the magnitude is in the lower 15 bits.
    """
    return -(v & 0x7FFF) if v & 0x8000 else v


def signed10(v):
    """In load the sign is in bit 10; the magnitude is in the lower 10 bits."""
    return -(v & 0x3FF) if v & 0x400 else v


# ═══════════════════════════════ SERVO COMMANDS ═══════════════════════════════
def ping():
    """Returns True if the servo replies. Used for the connection test at startup."""
    return transact(build_packet(SERVO_ID, INST_PING), 0) is not None


def read_state():
    """
    Reads the live measurements (addresses 56–70) in a single packet.
    Since they all come from the same reply of the servo, they are taken to belong to the same instant.
    Returns: dict with the values, or None if the read fails.
    """
    p = read_block(ADDR_STATE_START, STATE_LEN)
    if p is None:
        return None
    # p[0] corresponds to address 56, p[14] to address 70.
    return {
        "pos":     signed15(u16(p, 0)),    # 56–57 current position
        "speed":   signed15(u16(p, 2)),    # 58–59 current speed
        "load":    signed10(u16(p, 4)),    # 60–61 load (PWM duty cycle)
        "volt":    p[6],                   # 62    voltage
        "temp":    p[7],                   # 63    temperature
                                           # 64    async write flag (not used)
        "status":  p[9],                   # 65    error bits
        "moving":  p[10],                  # 66    moving flag
        "target":  signed15(u16(p, 11)),   # 67–68 the servo's current target
        "current": u16(p, 13),             # 69–70 phase current
    }


def print_config():
    """
    Reads the settings (EEPROM, 0–39) and the command registers (RAM, 40–55) and
    writes each one as an I,cfg,<name>,<value>,<unit> line.
    Only reads, does not change any setting. The meaning of the fields is at the top of the file.
    """
    e = read_block(ADDR_EEPROM_START, EEPROM_LEN)   # e[k] = address k
    r = read_block(ADDR_RAM_CMD_START, RAM_CMD_LEN) # r[k] = address 40 + k
    if e is None or r is None:
        print("X,could not read settings")
        return
    items = [
        ("firmware",               "%d.%d" % (e[0], e[1]), ""),
        ("hw_version",           "%d.%d" % (e[3], e[4]), ""),
        ("id",                     e[5], ""),
        ("baud",                   BAUD_CODES.get(e[6], "code %d" % e[6]), "bps"),
        ("response_level",         e[8], ""),
        ("min_angle_limit",         u16(e, 9), "steps"),
        ("max_angle_limit",         u16(e, 11), "steps"),
        ("max_temp",           e[13], "C"),
        ("max_voltage",            e[14] / 10, "V"),
        ("min_voltage",            e[15] / 10, "V"),
        ("max_torque",               u16(e, 16) / 10, "%"),
        ("phase_bits",            e[18], ""),
        ("protection_bits",         e[19], ""),
        ("led_alarm_bits",      e[20], ""),
        ("pos_P",                e[21], ""),
        ("pos_D",                e[22], ""),
        ("pos_I",                e[23], ""),
        ("min_start_torque",       e[24] / 10, "%"),
        ("deadband_pos",      e[26], "steps"),
        ("deadband_neg",      e[27], "steps"),
        ("protection_current",           u16(e, 28) * 6.5, "mA"),
        ("angle_resolution", e[30], ""),
        ("pos_offset_raw",       u16(e, 31), ""),
        ("operating_mode",           MODES.get(e[33], e[33]), ""),
        ("hold_torque",            e[34], "%"),
        ("protection_time",          e[35] * 10, "ms"),
        ("overload_torque",        e[36], "%"),
        ("speed_P",                  e[37], ""),
        ("overcurrent_time",      e[38] * 10, "ms"),
        ("speed_I",                  e[39], ""),
        ("torque_on",              r[0], ""),
        ("accel",                   r[1], ""),
        ("goal_pos",      signed15(u16(r, 2)), "steps"),
        ("goal_speed",              signed15(u16(r, 6)), "steps/s"),
        ("torque_limit",            u16(r, 8) / 10, "%"),
        ("lock",                  r[15], ""),
    ]
    for name, value, unit in items:
        print("I,cfg,%s,%s,%s" % (name, value, unit))


def write_goal(pos, speed=2400, acc=50):
    """
    Writes target position, speed and acceleration to the servo (7 bytes starting at address 41, single packet).
      pos   : target position, 0–4095 (2048 = middle)
      speed : speed, steps/s (1000 ≈ 88°/s; the maximum depends on the servo variant, see its datasheet)
      acc   : acceleration, 0–254 (small = soft start; 0 = hardest)
    Returns: True if the servo acknowledged.
    """
    pos = max(0, min(4095, pos))
    acc = max(0, min(254, acc))
    params = bytes([ADDR_ACC, acc,                    # 41: acceleration
                    pos & 0xFF, pos >> 8,             # 42–43: target position
                    0, 0,                             # 44–45: unused in position mode
                    speed & 0xFF, (speed >> 8) & 0xFF])  # 46–47: speed
    return transact(build_packet(SERVO_ID, INST_WRITE, params), 0) is not None


def set_torque(on):
    """Enables (on=True) or disables (on=False) torque. Returns: True if the servo acknowledged."""
    params = bytes([ADDR_TORQUE_ENABLE, 1 if on else 0])
    return transact(build_packet(SERVO_ID, INST_WRITE, params), 0) is not None


# ═══════════════════ COMMUNICATION WITH THE COMPUTER (USB) ═══════════════════
# Everything written with print() goes to the computer over USB.
# Lines coming from the computer are read from sys.stdin.

HEADER = "H,t_us,seq,pos,target,speed,load,voltage,temp,current,status,moving,read_us"

# select.poll: lets us check whether data has arrived over USB without waiting.
# This way the measurement loop doesn't stop while waiting for commands.
poll = select.poll()
poll.register(sys.stdin, select.POLLIN)
period_ms = 1000 // RATE_HZ        # time between two D lines, ms


def read_command():
    """Returns a line if one arrived over USB; otherwise returns None without waiting."""
    if poll.poll(0):
        return sys.stdin.readline().strip()
    return None


def handle(line):
    """Parses and applies a command line coming from the computer (command list at the top of the file)."""
    global period_ms
    parts = line.split(",")
    cmd = parts[0].upper()
    try:
        if cmd == "G":                              # go to target position
            pos = int(parts[1])
            spd = int(parts[2]) if len(parts) > 2 else 2400
            acc = int(parts[3]) if len(parts) > 3 else 50
            print("A,G,%d" % write_goal(pos, spd, acc))
        elif cmd == "T":                              # torque on/off
            print("A,T,%d" % set_torque(parts[1] == "1"))
        elif cmd == "R":                              # send rate
            hz = max(1, min(200, int(parts[1])))
            period_ms = 1000 // hz
            print("A,R,%d" % hz)
        elif cmd == "C":                              # print the settings again
            print_config()
            print(HEADER)
        elif cmd:
            print("X,unknown command," + line)
    except (IndexError, ValueError):
        print("X,bad command," + line)


# ═══════════════════════════════ MAIN LOOP ═══════════════════════════════
def main():
    """
    1) Waits for the servo to power up, pings it, writes the settings and the header.
    2) In an endless loop:
       - If a command arrived from the computer, applies it immediately.
       - When it is due (every period_ms), reads the servo and sends a D line.
    """
    time.sleep_ms(300)                             # short wait for the servo to power up
    if ping():
        print("I,servo ready,id=%d" % SERVO_ID)
        print_config()
    else:
        print("X,servo not responding (power, common GND, data line, ID?)")
    print(HEADER)

    seq = 0
    next_t = time.ticks_ms()                       # time of the next measurement
    while True:
        line = read_command()
        if line:
            handle(line)

        now = time.ticks_ms()
        if time.ticks_diff(now, next_t) >= 0:      # is it time to measure?
            next_t = time.ticks_add(next_t, period_ms)
            if time.ticks_diff(now, next_t) > period_ms:
                next_t = time.ticks_add(now, period_ms)   # if we fell too far behind, recover

            t0 = time.ticks_us()
            s = read_state()
            dt = time.ticks_diff(time.ticks_us(), t0)     # read duration
            t_mid = time.ticks_add(t0, dt // 2)           # best estimate of the measurement instant
            if s is None:
                print("X,read error,%d" % seq)
            else:
                print("D,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d" % (
                    t_mid, seq, s["pos"], s["target"], s["speed"], s["load"],
                    s["volt"], s["temp"], s["current"], s["status"], s["moving"], dt))
            seq += 1


main()
