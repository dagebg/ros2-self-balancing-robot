# ROS 2 Self-Balancing Robot

![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue?logo=ros)
![C++](https://img.shields.io/badge/C%2B%2B-17-blue?logo=cplusplus)
![License](https://img.shields.io/badge/license-MIT-green)
[![CI](https://github.com/dagebg/ros2-self-balancing-robot/actions/workflows/ci.yml/badge.svg)](https://github.com/dagebg/ros2-self-balancing-robot/actions/workflows/ci.yml)
[![Docs](https://github.com/dagebg/ros2-self-balancing-robot/actions/workflows/docs.yml/badge.svg)](https://dagebg.github.io/ros2-self-balancing-robot/)
[![Docker images](https://github.com/dagebg/ros2-self-balancing-robot/actions/workflows/docker.yml/badge.svg)](https://github.com/dagebg/ros2-self-balancing-robot/actions/workflows/docker.yml)

A two-wheeled robot that stands up from the floor by itself, balances, drives from your phone and
lies down again. An ESP32 closes the balance loop at 200 Hz, a Raspberry Pi 4 connects it to ROS 2,
and a web app in the browser controls it.

**[Full documentation → dagebg.github.io/ros2-self-balancing-robot](https://dagebg.github.io/ros2-self-balancing-robot/)**

<p align="center">
  <img src="docs/img/robot.webp" width="100%" alt="The robot stands up from the floor, drives and lies down again" />
  <br /><em>The real robot in real time. The background was replaced and the colours corrected.</em>
</p>

<p align="center">
  <img src="docs/img/robot_front.webp" width="49%" alt="The balancing robot from the front" />
  <img src="docs/img/robot_side.webp" width="49%" alt="The balancing robot from the side" />
</p>

| | |
|---|---|
| **Balance loop** | 200 Hz on a dedicated ESP32 core, sensors to motors in less than 5 ms |
| **Standing up** | from lying on the floor to upright in 0.16 s, without extra actuators |
| **Lying down** | the motors brake the fall, so that it touches down softly |
| **Driving** | up to 0.5 m/s, from a browser or phone, the keyboard, a gamepad or ROS 2 |
| **Safety** | tilt cut-off, dead man's switch, sensor supervision and an independent motor stop |

## Measured on the robot

In a series of 50 runs in random order the robot stood up, was pushed, drove and lay down again without
help. Every stand-up and every landing succeeded, and all 200 control cycles per second were recorded.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/run_dark.gif" />
  <img src="docs/img/run_light.gif" width="100%" alt="The robot stands up, takes a push, drives and lies down; its tilt is drawn below" />
</picture>

<p align="center"><em>One recorded run, to scale. The arrow shows the motor command.</em></p>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/repeat_dark.webp" />
  <img src="docs/img/repeat_light.webp" width="100%" alt="Tilt of the robot in 50 stand-ups and 50 landings; the curves nearly coincide" />
</picture>

To accelerate, the robot has to lean. Leaning at once follows the speed more closely, but shakes the
robot with every short key press. With a smoothed lean, the shaking falls by 70 % (85 to 25 °/s rms).

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/commands_dark.webp" />
  <img src="docs/img/commands_light.webp" width="100%" alt="Tilt rate during four short commands, with the full lean at once and with a smoothed lean" />
</picture>

The data and scripts of these figures are in [`docs/plots`](docs/plots).

## How it works

```mermaid
flowchart LR
  WEB["Web app<br/>(React)"] <-- "WebSocket" --> RB["rosbridge"]
  subgraph PI["Raspberry Pi 4 · ROS 2 Jazzy"]
    RB <--> BR["robot_bridge"]
    BR --> TOP["/odom · /imu · /balance/state<br/>TF · diagnostics"]
  end
  BR <-- "UART 460 kBd<br/>COBS + CRC-16" --> FW
  subgraph ESP["ESP32 · FreeRTOS · C++17"]
    FW["comms task"] <--> CL["200 Hz control task<br/>fusion → cascaded PID"]
  end
  IMU["MPU-9250 + MPU-6050"] --> CL
  ENC["Hall encoders (PCNT)"] --> CL
  CL --> MOT["TB6612FNG → N20 motors"]
```

The ESP32 keeps the robot upright on its own: it fuses two IMUs, runs a cascaded controller
(velocity → lean angle → motor command, plus yaw rate) at 200 Hz and owns every safety decision.
The Pi only sends velocity targets and turns telemetry into ROS 2 topics; a browser drives,
arms and tunes the robot through rosbridge.

## Highlights

- **One control implementation, four places.** The balance controller, estimator, odometry and
  protocol are plain C++17 libraries (`shared/`) compiled into the ESP32 firmware, the ROS 2
  bridge, host unit tests and the simulator.
- **Software-in-the-loop with the real code.** In Gazebo, a *virtual ESP32* runs the firmware's own
  control and communication code behind the unchanged ROS 2 bridge over a pseudo-terminal. CI arms
  the simulated robot, keeps it balancing and drives it forward on every pull request.
- **Stands up and lies down by itself.** From its front edge the robot drives under its own body and
  is upright in about 0.2 s; to lie down, it brakes its own fall with the motors.
- **Tunes itself on the floor.** `tools/tune.py` compares parameters in repeated, interleaved trials
  and records all 200 control cycles per second over WiFi without gaps.
- **Closed-loop tests.** A wheeled-inverted-pendulum model (Lagrangian dynamics,
  DC-motor curve) with noisy, biased, delayed sensors checks balancing, push recovery and velocity
  tracking. The default gains keep it upright across ±30–40 % parameter error.
- **A protocol that survives a noisy UART.** COBS framing, CRC-16 and version and enum
  validation, with golden-byte tests, seeded fuzzing and an ASan/UBSan run.
- **Hardware behind interfaces.** Drivers for the IMUs, H-bridge and PCNT encoders are tested
  against fakes; one source file (`config/robot_params.yaml`) feeds the firmware, URDF and launch
  files, with compile-time checks.
- **Engineering process.** 13 architecture decision records, Sphinx + Doxygen docs built with
  warnings as errors, pre-commit, clang-tidy with the C++ Core Guidelines, a ≥ 90 % coverage gate
  on the shared code, Docker images for the Pi and tagged releases with flashable firmware.

## Quick start

### On the robot

```bash
# Firmware, over USB the first time and over WiFi afterwards
cd firmware/esp32/robot-firmware && pio run -e esp32 -t upload

# Raspberry Pi with a fresh Ubuntu Server 24.04: serial port, Docker, ROS 2 and the web app
tools/setup-pi.sh user@robot-pi.local
```

Open `http://<pi>:8080` on a phone or computer, lay the robot on its front edge and press **Stand
up**. Without the Pi, `tools/robot.py arm` does the same from the keyboard of any computer in the
network. See the
[tuning guide](https://dagebg.github.io/ros2-self-balancing-robot/firmware/tuning.html) for the first
start.

### In simulation

Everything except the hardware runs on a laptop with Docker, Node.js and Python 3.

```bash
# Simulation (Gazebo headless) with rosbridge published on port 9090
tools/ros-docker.sh colcon-build
ROS_DOCKER_ARGS="-p 9090:9090" tools/ros-docker.sh \
  "cd ros2_ws && source install/setup.bash && ros2 launch robot_sim sim.launch.py"

# Web app against the simulation: open http://localhost:5173/?ros=ws://localhost:9090
cd webapp && npm install && npm run dev
```

All checks that CI runs can be run locally; see
[Development environment](https://dagebg.github.io/ros2-self-balancing-robot/development/setup.html).

## Hardware

| Component | Role |
|---|---|
| Raspberry Pi 4B 4 GB | Main computer running ROS 2 |
| ESP32 DevKit C V4 | Real-time balance control, sensors, motors |
| 2× N20 200 RPM + Hall encoders | Drive wheels and wheel odometry |
| TB6612FNG dual motor driver | Motor direction and PWM |
| MPU-9250 9-DOF IMU | Primary IMU (lower deck, facing forward) |
| MPU-6050 6-DOF IMU | Secondary IMU (second deck, facing backward) |
| 2× 7.4 V 2000 mAh Li-Ion 2S | Main power source |
| 3× HW-140 DC-DC converter | 5.1 V (Pi), 5 V (ESP32), 11 V (motors) |
| 3D-printed chassis + wheels | Designed in Autodesk Fusion and Siemens NX, printed on a BambuLab P1S |

<p align="center">
  <img src="docs/img/mpu9250_lower_deck_front.JPG" width="32%" alt="MPU-9250 on the lower deck" />
  <img src="docs/img/mpu6050_second_deck_back.JPG" width="32%" alt="MPU-6050 on the second deck" />
  <img src="docs/img/buck_converters.JPG" width="32%" alt="DC-DC converters" />
</p>

The electronics are documented in KiCad
([schematic](mechanical_hardware/schematics/schematics.kicad_sch),
[PDF](mechanical_hardware/schematics/schematics.pdf)); the
[pinout](https://dagebg.github.io/ros2-self-balancing-robot/hardware/pinout.html) is derived from
the netlist.

## Repository layout

```text
ros2-self-balancing-robot/
├── firmware/esp32/robot-firmware/  ESP32 firmware (PlatformIO, Arduino-ESP32, FreeRTOS)
├── shared/                         portable C++17: robot_protocol, balance_core
├── ros2_ws/src/                    ROS 2: interfaces, bridge, description, bringup, sim
├── webapp/                         browser control panel (React, TypeScript, Vite)
├── config/robot_params.yaml        single source of robot constants
├── docker/                         Pi images, dev container, compose file
├── docs/                           Sphinx + Doxygen documentation, ADRs
├── tools/                          driving, tuning and measuring, code generation, Pi setup
└── mechanical_hardware/            CAD and KiCad schematics
```

## License

[MIT](LICENSE)
