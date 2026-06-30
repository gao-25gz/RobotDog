# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a quadruped robot dog (四足机器狗) project containing MicroPython firmware, EDA hardware designs, 3D models, and supporting resources. The project is a collaboration with 川哈工 (ChuanHaGong) team.

## Repository Structure

```
m_Dog/
├── 硬件+软件/              # Main active project
│   ├── Ldog/               # "Small dog" firmware (MicroPython, ESP32)
│   ├── Mdog/               # "Medium dog" firmware (MicroPython, ESP32) — more advanced
│   ├── 硬件/               # EDA design files (立创 EDA)
│   ├── 模型/               # 3D models (中狗/大狗)
│   ├── yolov5-master/      # YOLOv5 for vision/AI tasks
│   └── 黑白红三色电子纸资料/ # E-paper (SSD1680) display documentation & font tools
├── Mdog_old/               # Older firmware version (predecessor to Mdog)
└── 川哈工/                 # Partner team files (3D models, Rhino, student sub-projects)
```

## MicroPython Firmware Architecture

Both Ldog and Mdog run on **ESP32 (MicroPython)** and share the same control loop pattern: a 20ms hardware timer drives `padog.mainloop()` which chains gait planning → inverse kinematics → IMU stabilization → servo output.

### Mdog (current main firmware, `m_Dog/硬件+软件/Mdog/`)

```
main.py          # Entry: starts 20ms motion timer, WiFi/BLE config, EPD display, key scan
    ├── padog.py           # Core motion control: gait scheduling, IK, IMU stabilization, servo output, battery ADC
    │   ├── SERVO.py       # PCA9685 I2C 16-channel PWM servo driver
    │   ├── GAIT.py        # Gait patterns: trot, walk, jump, handstand, roll
    │   ├── IK.py          # Inverse kinematics solver (leg geometry)
    │   ├── stab.py        # PID attitude stabilization (pitch/roll → leg height compensation)
    │   ├── ICM20948BasicARHS.py  # ICM20948 9-axis AHRS fusion
    │   ├── ICM20948.py    # ICM20948 IMU register-level driver
    │   ├── ARHSAlgorithms.py     # AHRS filtering math (Madgwick/Mahony)
    │   └── load_config.py # Load config.json into global namespace
    ├── BLEconnet.py       # BLE GATT server for WiFi credential provisioning
    ├── web_c.py           # WebSocket-based remote control server
    ├── EPD_display.py     # E-paper status display (WiFi, BLE, battery, logo)
    │   └── EPD/           # Low-level EPD driver (SSD1680) and GUI/paint library
    └── config.json         # Robot dimensions, gait params, PID gains
```

### Ldog (simpler variant, `m_Dog/硬件+软件/Ldog/`)

- Uses **MPU6050** (6-axis) instead of ICM20948 (9-axis)
- Simpler gait: `PA_GAIT.py` and `PA_SERVO.py` replace `GAIT.py` + `SERVO.py`
- No EPD display, no AHRS filtering — otherwise similar structure to Mdog
- `main.py` currently has its motion loop commented out (web service thread only)

### Mdog_old (legacy, `m_Dog/Mdog_old/`)

- Predecessor to Mdog, same ESP32 MicroPython architecture
- Uses `PA_SERVO.py` / `PA_GAIT.py` naming convention like Ldog
- Has `set2048.py` for servo calibration

## Hardware Design Files (`m_Dog/硬件+软件/硬件/`)

| File | Description |
|------|-------------|
| `ProPrj_中狗_2026-04-23.epro` | Team's own final completed version (立创 EDA standard) |
| `ProDoc_Board V2.1_2026-06-15.epro2` | Outsourced team's latest (立创 EDA Professional) |
| `ProDoc_Board V2.0_2026-06-15.epro2` | Outsourced team's V2.0 intermediate |
| `3D_PCB1_2026-05-09.step` | 3D PCB model for mechanical integration |
| `川哈工-中狗_Schematic1_20260512...xls` | Schematic/BOM export |
| `硬件设计需求.docx` | Hardware design requirements document |

立创 EDA files (`.epro` / `.epro2`) can be opened at https://lceda.cn/ or with the desktop client.

## Config File (`config.json`)

Robot geometry and gait parameters. Key fields: `w` (body width), `l` / `l1` / `l2` (leg segment lengths), `h` (height), `b` (body length), PID gains (`pit_Kp_G`, `pit_Kd_G`, `rol_Kp_G`, `rol_Kd_G`), gait timing (`trot_cg_f`, `trot_cg_b`, `trot_cg_t`), `speed`, `walk_speed`, `walk_h`.

## Key Project Note

- `m_key.bat` is the Claude Code launcher using DeepSeek as the API backend. **It contains an API key — do not commit or share it.**

## Reference Notes

These files contain detailed technical reference extracted from the source code and documentation. Read them when you need specific hardware parameters or protocol details:

- `硬件笔记.md` — GPIO pin mappings, I2C/SPI buses, chip models, battery monitoring, EPD display
- `舵机参数.md` — Servo protocols (PCA9685 PWM + serial bus), channel mappings, calibration offsets, leg coordinates
- `固件架构笔记.md` — Module dependency graph, main loop flow, config.json parameters, IMU config, communication protocols, Mdog vs Ldog differences
