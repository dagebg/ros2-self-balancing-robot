# Known hardware issues

What to know when working on the hardware. Each item states its impact and how the software deals with
it.

## MPU-6050 tilt can jump

The accelerometer of the MPU-6050 occasionally jumps by about 28° of tilt until the sensor is reset.
The cause is not known.

- **Mitigation:** the firmware detects the jump within 40 ms, continues with the MPU-9250 alone,
  refuses to arm and restarts both sensors as soon as the motors are off.
- **Fix:** replace the breakout board.

## Loose plugs

Vibration can loosen the plugs of the sensors. Both share one I2C bus, so one loose wire can take both
away; the firmware then reports an IMU fault and does not arm. Secure the plugs mechanically.

## Wheels can slip while standing up

On a dusty floor the wheels sometimes turn without lifting the body. The motors then switch off after
0.6 s. Wipe the tyres and try again.

## Motor outputs not connected in the schematic

The TB6612FNG outputs `AO1`, `AO2`, `BO1` and `BO2` are drawn, but in the netlist they are not
connected to the motor connectors J5/J6 (`M+`/`M-`).

- **On the robot:** channel A drives the right wheel and channel B the left one, both not inverted.
  This was measured with the bring-up tool and is set in `config/robot_params.yaml`.
- **Fix:** connect the outputs to J5/J6 in KiCad.

## MPU-9250 `VDDIO` unconnected

Pin 8 (`VDDIO`) of the MPU-9250 symbol has no connection. Most breakout boards tie it to `VDD`
on-board, and the sensor works on the robot, so only the schematic is incomplete.

## Encoder inputs on input-only pins

GPIO 34, 35 and 36 are input-only and have no internal pull-up or pull-down resistors. This is fine
for Hall encoders with push-pull outputs; open-collector encoders would need external pull-ups.

GPIO 36 (`SENSOR_VP`) is also affected by an ESP32 erratum: it can see short spurious low pulses
when the ADC or WiFi is active. The firmware decodes encoders with the PCNT peripheral and its
glitch filter, which rejects pulses that short.

## UART0 is shared between USB and the Pi

ESP32 UART0 (GPIO 1/3) is connected both to the DevKit's USB-serial chip and to the Pi.

- While flashing over USB, the Pi's TX line drives the same RX pin. Stop the ROS bridge (or
  unplug the Pi link) before flashing.
- The ESP32 boot ROM prints messages on UART0 at reset. The protocol's framing and CRC discard
  this noise.
- Firmware logs therefore never go to `Serial`; they go over WiFi telnet and as protocol log
  frames.

## No battery-voltage sensing

No battery voltage reaches an ADC pin, so the firmware cannot detect a low battery. A voltage
divider from the battery to a free ADC1 pin (for example GPIO 39) would fix this.
