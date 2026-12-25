# ROS2 Self-Balancing Robot

A two-wheeled robot that stands up from the floor by itself, balances, drives and lies down again. An
ESP32 closes the balance loop at 200 Hz, a Raspberry Pi 4 runs ROS 2 Jazzy as the high-level layer,
and a web app controls the robot from any browser.

```{image} ../img/run_light.gif
:alt: The robot stands up, takes a push, drives and lies down; its tilt is drawn below
```

- **Source:** [github.com/dagebg/ros2-self-balancing-robot](https://github.com/dagebg/ros2-self-balancing-robot)
- **Changes:** {doc}`changelog` and {doc}`overview/roadmap`

## Where to start

| If you want to… | Read |
|---|---|
| understand the system | {doc}`overview/architecture` |
| see how it balances | {doc}`control` |
| run it without hardware | {doc}`ros2/simulation` and {doc}`webapp` |
| build and start the robot | {doc}`hardware/bringup`, {doc}`deployment/pi-setup`, {doc}`firmware/tuning` |
| drive it | {doc}`webapp` or `tools/robot.py` ({doc}`firmware/tuning`) |
| set up a development machine | {doc}`development/setup` |
| know why things are the way they are | {doc}`development/adr/index` |

:::{toctree}
:maxdepth: 2
:caption: Overview

overview/architecture
overview/roadmap
:::

:::{toctree}
:maxdepth: 2
:caption: Hardware

hardware/index
:::

:::{toctree}
:maxdepth: 2
:caption: Software

firmware/index
protocol
control
ros2/index
webapp
:::

:::{toctree}
:maxdepth: 2
:caption: Deployment

deployment/pi-setup
deployment/docker
deployment/networking
:::

:::{toctree}
:maxdepth: 2
:caption: Development

development/setup
development/contributing
development/testing
development/ci-cd
development/releasing
development/adr/index
:::

:::{toctree}
:maxdepth: 1
:caption: Reference

api/index
changelog
:::
