# Roadmap

The project is built in small, reviewable milestones. Each one lands with its code, tests,
CI job and documentation together.

| # | Milestone | Status |
|---|---|---|
| 1 | Documentation foundation: Sphinx, MyST, Doxygen, ADRs, hardware reference | Done |
| 2 | CI foundation: pre-commit, formatting, static analysis | Done |
| 3 | Firmware refactor to modern C++17, host unit-test harness | Done |
| 4 | Binary UART protocol shared by firmware and ROS 2 | Done |
| 5 | Firmware drivers: IMUs, motor driver, encoders, hardware bring-up tool | Done |
| 6 | Balance core: sensor fusion, cascaded PID, odometry, safety state machine | Done |
| 7 | Firmware application: FreeRTOS tasks, comms, live tuning | Done |
| 8 | ROS 2 bridge node | Done |
| 9 | Robot description (URDF) and bringup launch files | Done |
| 10 | Gazebo software-in-the-loop simulation | Done |
| 11 | Web app control panel | Done |
| 12 | Release and deployment pipeline (firmware images, Docker on the Pi) | Done |
| 13 | Project front page and release process | Done |
| 14 | Hardware bring-up, first balance and tuning on the robot | Done |
| 15 | Standing up and lying down by itself | Done |

## Next

- Camera on the Raspberry Pi, with the picture in the web app and following a person.
- Battery-voltage sensing with a low-battery cut-off (needs a voltage divider to a free ADC1 pin).
- Learning better controller values while driving, within fixed safety limits.
