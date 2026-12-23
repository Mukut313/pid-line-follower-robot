# PID Line Follower Robot

Five-sensor PID line follower that stops for obstacles.

**Category:** Robotics · **Board:** Arduino Uno / Nano

## Overview

A differential-drive line follower using five digital IR sensors and a PD/PID controller, with an ultrasonic sensor that stops the robot when something is in the way. The code is split into a small sketch holding the pin settings and headers holding the logic.

## Features

- Proportional-derivative line correction
- Recovers a lost line by turning toward the side it was last seen
- Ultrasonic obstacle stop
- Digital sensor mode (default) and an analog QTR-style header

## Components

| Qty | Component |
|----:|-----------|
| 1 | Arduino Uno or Nano |
| 1 | 5-channel digital IR sensor array |
| 1 | L298N motor driver |
| 2 | N20 or TT gear motors |
| 1 | HC-SR04 ultrasonic sensor |
| 1 | 2S Li-ion battery |
| 1 | Chassis and caster |

## Circuit

![Line follower wiring](docs/circuit.svg)

| Module | Module pin | Arduino Uno pin |
|---|---|---|
| L298N driver | ENA | D3 |
| L298N driver | IN1 | D9 |
| L298N driver | IN2 | D8 |
| L298N driver | ENB | D5 |
| L298N driver | IN3 | D7 |
| L298N driver | IN4 | D6 |
| IR array (5 sensors) | S1 (leftmost) | A4 |
| IR array (5 sensors) | S2 | A3 |
| IR array (5 sensors) | S3 | A2 |
| IR array (5 sensors) | S4 | A1 |
| IR array (5 sensors) | S5 (rightmost) | A0 |
| IR array (5 sensors) | VCC | 5V |
| IR array (5 sensors) | GND | GND |
| HC-SR04 | TRIG | D11 |
| HC-SR04 | ECHO | D10 |
| HC-SR04 | VCC | 5V |
| HC-SR04 | GND | GND |

> **Power:** Battery → L298N; L298N 5V → Arduino; common GND.

## Software setup

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Select **Tools → Board → Arduino Uno** (a Nano works with the same pin numbers).

### Libraries

- None for the default digital mode (the analog header needs `QTRSensors` and `L298N`)

## Configuration

Tune these in `LFR_PID.ino`:

| Setting | Meaning |
|---|---|
| `kp`, `kd` | Controller gains |
| `OBSTACLE_MAX_DISTANCE` | Stop distance in cm |
| `base_L`, `base_R` (in the digital header) | Base speed; the sign sets direction |

## Build and upload

1. Clone or download this repository.
2. Open `LFR_PID/LFR_PID.ino` in the Arduino IDE.
3. Install the libraries listed above with **Library Manager**.
4. Select the board and port, then click **Upload**.

## Usage

Place the robot over the line and power it. If it drives backwards, change the sign of `base_L`/`base_R` or swap motor wires. If it turns away from the line, reverse the sensor order. Start with `kd = 0`, raise `kp` until it follows with slight oscillation, then add `kd`.

## How it works

Sensor readings are inverted and combined into a weighted position error (−20…+20). `correction = kp·e + kd·Δe` is added to one motor and subtracted from the other.

## Repository layout

```
pid-line-follower-robot/
├── docs/
│   └── circuit.svg
├── LFR_PID/
│   ├── LFR_PID_ANALOG.h
│   ├── LFR_PID_DIGITAL.h
│   ├── LFR_PID.ino
│   └── ReadIRData.h
├── .gitignore
└── README.md
```

## Known limitations

- The analog mode header is experimental and not the tested path.
- The ultrasonic read can block for a long time if the sensor is disconnected.

## Author

[Mukut313](https://github.com/Mukut313)
