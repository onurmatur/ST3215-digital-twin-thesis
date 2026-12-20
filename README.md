# Command-Based Digital Twin of the ST3215 Servo – M.Sc. Thesis Repository

This repository contains the programs, the RoboDK station and the experimental recordings of the M.Sc. thesis:

> **Komut Tabanlı Dijital İkiz ile Servo Eyleyicilerde Konum Kestirimi ve Sapma Algılama**
> (*Position Estimation and Deviation Detection in Servo Actuators Using a Command-Based Digital Twin*)
> Onur Matur, İstanbul Gedik University, Mechatronics Engineering, 2026

The related paper has its own repository with its own recordings: https://github.com/onurmatur/ST3215-digital-twin. The programs are the same files in both repositories. Table numbers in the comments of `analysis.py` refer to the paper.

---

## Overview

The twin predicts the angular position of a **Waveshare ST3215** serial bus servo **from the motion commands alone** (`G,<position>,<speed>,<acceleration>`). The measured position is not fed back into the model, except to synchronize the twin while torque is disabled and right after it is enabled. Measured − predicted = residual, the accuracy measure of the twin.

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

Session 1 (22 pseudo-random step moves, `seed=42`) was used for identification. Session 2 (stepped sine sweep, ±30°, 0.1–1.5 Hz) was used for validation with unchanged parameters. Each session was repeated five times with identical commands; all five repeats of Session 1 give the same sweep optima.

### Results (mean of five repeats)

| Test | Prediction error (° RMS) | Smallest–largest repeat |
|---|---|---|
| Session 1, step moves | 0.16 | 0.153–0.159 |
| Session 2, 0.1 Hz | 0.11 | 0.11–0.12 |
| Session 2, 0.2 Hz | 0.09 | 0.09–0.10 |
| Session 2, 0.3 Hz | 0.10 | 0.10–0.10 |
| Session 2, 0.5 Hz | 0.23 | 0.22–0.25 |
| Session 2, 0.7 Hz | 2.92 | 2.82–3.13 |
| Session 2, 1.0 Hz | 1.21 | 0.95–1.37 |
| Session 2, 1.5 Hz | 3.50 | 2.98–4.38 |

The error grows above about 0.62 Hz, where the ±30° sine needs more acceleration than the servo applies. The results hold for one servo, without added load, and at ±30° amplitude.

---

## Repository Structure

    ├── pico/
    │   └── main.py                  # Raspberry Pi Pico 2 W MicroPython firmware (servo bus at 1 Mbps, half-duplex)
    ├── pc/
    │   ├── bridge.py                # serial bridge, RoboDK update, live twin, test scenarios S and SN, logging
    │   ├── twin_model.py            # grey-box twin model (used live by bridge.py and offline by the analysis scripts)
    │   ├── analysis.py              # data pipeline, step moves, parameter identification, frequency response, validation
    │   └── deviation_analysis.py    # joint delay scan, deviation threshold, deviations added by calculation
    ├── robodk/
    │   └── ST3215_station.rdk       # RoboDK station with the "ST3215" mechanism and its "ST3215 twin" copy
    ├── data/
    │   ├── session_1/               # identification: five repeats, 50 Hz sampling
    │   └── session_2/               # validation: five repeats, 200 Hz sampling during the sweep
    ├── requirements.txt
    └── README.md

---

## Data

All recordings were made on 20 December 2026 with the same servo and the same arm, with the live twin running.

| Repeat | Session 1 | Session 2 |
|---|---|---|
| 1 | `session_1_repeat_1` | `session_2_repeat_1` |
| 2 | `session_1_repeat_2` | `session_2_repeat_2` |
| 3 | `session_1_repeat_3` | `session_2_repeat_3` |
| 4 | `session_1_repeat_4` | `session_2_repeat_4` |
| 5 | `session_1_repeat_5` | `session_2_repeat_5` |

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
| `twin_pos`, `twin_profile`, `twin_speed` | live twin: predicted position, profile and speed |
| `residual_deg`, `monitoring` | measured − predicted position (°); 1 while the twin runs on the commands alone |

---

## Hardware Setup (Pico 2 W ↔ ST3215)

The servo carries a two-part printed arm: a 100 mm curved part on the output shaft and an 80 mm straight part screwed to its end. No other load is attached.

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

Recordings are written to `pc/recordings/`. Run each session in a separate start of the program.

### 4. Offline analysis
From the `pc` folder, one recording at a time (the thesis reports the mean of the five repeats):

    python analysis.py ../data/session_1/session_1_repeat_1.csv
    python analysis.py ../data/session_2/session_2_repeat_1.csv

`deviation_analysis.py` reads the two recordings named by `SESSION_1` and `SESSION_2` at the top of the script. Set them to the repeat to be analysed, for example:

    SESSION_1 = DATA / "session_1" / "session_1_repeat_1"
    SESSION_2 = DATA / "session_2" / "session_2_repeat_1"

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
