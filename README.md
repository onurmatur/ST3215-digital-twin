# Command-Based Grey-Box Digital Twin for the ST3215 Smart Servo

This repository contains the embedded firmware, the PC–RoboDK bridge, the grey-box digital twin model, the offline analysis script and the experimental datasets for a **Waveshare ST3215** smart serial bus servo.

> **Associated paper:** *Akıllı Bir Seri Veriyolu Servosu İçin Komut Tabanlı Gri-Kutu Dijital İkiz Modeli: Rastgele Adım Hareketleriyle Sistem Tanılama ve Kademeli Sinüs Taramasıyla Kör Doğrulama* (*A Command-Based Grey-Box Digital Twin for a Smart Serial Bus Servo: System Identification from Random Step Motions and Blind Validation with a Stepped-Frequency Sine Sweep*)
> **Authors:** Onur Matur, Savaş Dilibal

---

## Overview

Unlike a "digital mirror" or "digital shadow" that only displays the measured angle, this twin predicts the servo's angular position **from the motion commands alone** (`G,<position>,<speed>,<acceleration>`). The measured position is not fed back into the model, except to synchronize the twin while torque is disabled and right after it is enabled. Measured − predicted = residual, the accuracy measure of the twin.

The model is a chain of three blocks:

    command ──[ command delay ]──► profile generator ──► profile ──[ motor delay ]──► position

| Block | Parameter | Value | How it was obtained |
|---|---|---|---|
| Command delay | `cmd_delay` | 5 ms | Session 1, sweep (profile RMS) |
| Profile generator | speed scale `k_v` | 1.008 | Session 1, constant-speed phase |
| | acceleration scale `k_a` | 1.02 | Session 1, early acceleration phase |
| | acceleration limit `a_max` | 5120 steps/s² | Session 1, sweep (position RMS) |
| | start speed `v_0` | 50 steps/s | Session 1, sweep (profile RMS) |
| | dead band | 1 step (0.088°) | servo EEPROM setting |
| Motor delay | `motor_delay` (pure delay) | 37 ms | Session 1, sweep (position RMS) |

- The command delay is the effective time from the command leaving the PC until the servo's internal profile starts, as seen on the PC clock (USB, Pico, servo bus, servo, and the return of the measurement to the PC).
- The profile generator is a time-optimal tracker limited in speed (`k_v` × commanded speed) and acceleration (`min(k_a` × 100 × commanded accel, `a_max)`), integrated in 1 ms steps.

Six parameters were identified from 22 pseudo-random step moves (**Session 1**, `seed=42`); the dead band was read from the servo. The model was then validated, unchanged, on a stepped-frequency sine sweep from 0.1 Hz to 1.5 Hz that was not used for identification (**Session 2**).

---

## Repository Structure

    ├── pico/
    │   └── main.py              # Raspberry Pi Pico 2 W MicroPython firmware (servo bus at 1 Mbps, half-duplex)
    ├── pc/
    │   ├── bridge.py            # serial bridge, RoboDK update, live twin, test scenarios S and SN, logging
    │   ├── twin_model.py        # grey-box twin model (used live by bridge.py and offline by analysis.py)
    │   └── analysis.py          # offline analysis: data pipeline, step moves, parameter identification,
    │                            #   load/current regression, frequency response, twin validation, figures
    ├── robodk/
    │   └── ST3215_station.rdk   # RoboDK station with the "ST3215" mechanism and its "ST3215 twin" copy
    ├── data/
    │   ├── session_1/           # identification: 22 random step moves, 50 Hz sampling
    │   └── session_2/           # validation: sine sweep 0.1–1.5 Hz, 200 Hz sampling during the sweep
    ├── requirements.txt
    └── README.md

---

## Data

Each recording consists of three files:

| File | Content |
|---|---|
| `<name>.csv` | one row per measurement |
| `<name>_commands.csv` | every command sent to the servo with the moment it was sent (`pc_time_s`, `pc_perf_s`, `command`), plus marker lines such as `#SCENARIO_START`, `#SINE_START f=...` |
| `<name>_servo_config.txt` | servo settings read at the start (`I,cfg,<name>,<value>,<unit>`) |

Main columns of the measurement file:

| Column | Meaning |
|---|---|
| `pc_time_s`, `pc_perf_s` | moment the line reached the PC (Unix time; high-resolution counter, same clock as the commands) |
| `pico_t_us`, `t_us`, `seq` | Pico timestamp (continuous / raw) and sample number |
| `pos`, `target` | measured position and the servo's internal profile (steps, 4096 per turn) |
| `speed`, `load`, `voltage`, `temp`, `current`, `status`, `moving` | servo registers |
| `read_us` | time of the servo bus read (µs) |
| `servo_angle_deg`, `robodk_angle_deg` | servo angle and the angle shown in RoboDK |
| `robodk_updated`, `robodk_ms`, `robodk_latency_ms` | RoboDK update flag, call duration, line arrival → RoboDK updated |

The Session 1 and Session 2 recordings of 5 December 2026 were made before the live twin was added to the bridge, so they contain no twin columns. `analysis.py` replays the twin offline from the command file. Recordings made with the current `bridge.py` also contain the live twin (`twin_pos`, `twin_profile`, `twin_speed`, `residual_deg`, `monitoring`).

---

## Hardware Setup (Pico 2 W ↔ ST3215)

Half-duplex single-wire serial bus at 1 Mbps:
- **GP0 (pin 1) TX** `--[1 kΩ]-->` **Servo DATA**
- **GP1 (pin 2) RX** `---------->` **Servo DATA**
- **3V3 (pin 36)** `--[10 kΩ]-->` **Servo DATA** (pull-up)
- **Pico GND (pin 38)** ↔ **Servo GND** (common ground)
- **Servo VCC** → external regulated 12 V DC supply

---

## Installation & Usage

### 1. Install the dependencies
    pip install -r requirements.txt
*(`robodk`, `pyserial`, `numpy`, `pandas`, `matplotlib`)*

### 2. Flash the microcontroller
Copy `pico/main.py` to the Raspberry Pi Pico 2 W (for example with Thonny), then close Thonny and replug the Pico so that `main.py` runs.

### 3. Run the bridge
Open RoboDK (if the ST3215 mechanism is not open, `robodk/ST3215_station.rdk` is loaded automatically), set `PORT` in `pc/bridge.py` to the Pico's serial port, and run from the `pc` folder:

    cd pc
    python bridge.py

Console commands (type and press Enter):
- `S` — start / stop the random step test (Session 1 protocol, 60 s)
- `SN` — start / stop the sine sweep (Session 2 protocol, about 105 s)
- `G,<pos>,<speed>,<accel>` — go to a target position, 0–4095 (e.g. `G,2048,1000,25`)
- `T,1` / `T,0` — enable / disable torque
- `R,<hz>` — measurement rate of the Pico, 1–200
- `C` — read the servo settings again
- `Ctrl+C` — quit

Recordings are written to `pc/recordings/` (`twin_<date_time>.csv`, `_commands.csv`, `_servo_config.txt`). Run each session in a separate start of the program. RoboDK is updated in a separate thread, so the screen never delays the time stamps of the measurements.

### 4. Offline analysis
From the `pc` folder:

    python analysis.py ../data/session_1/session_1_twin_20261205_212028.csv
    python analysis.py ../data/session_2/session_2_twin_20261205_214945.csv

Without an argument the newest recording in `pc/recordings/` is analysed. The report is printed and saved next to the recording (`_analysis.txt`), together with tables (`_moves.csv`, `_parameters.csv`, `_sine.csv`, `_twin_validation.csv`, `_sine_model.csv`) and figures (`_load_speed.png`, `_sine.png`, `_sine_model.png`).

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
