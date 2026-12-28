# Driving, tuning and measuring

Everything on this page runs on a computer in the same WiFi network and talks to the ESP32 directly;
the Raspberry Pi is not needed. The tools need only Python 3.

| Tool | Purpose |
|---|---|
| `tools/robot.py arm` | stand up, drive with the arrow keys, lie down with L, switch off with Enter |
| `tools/robot.py disarm` | switch the motors off from any terminal |
| `tools/tune.py` | find better controller values by itself |
| `tools/tune.py --duel pitch_kp=4.6` | compare certain values with the current ones |
| `tools/series.py` | repeat one experiment many times in random order, for statistics |
| `tools/series.py --stand` | find the values with which it stands most quietly |
| `tools/series.py --blind` | judge sets of values by eye, without knowing which one it is |
| `tools/series.py --check` | compare driving with and without the softer values for standing |
| `tools/series.py --fast` | compare sets of values at a higher speed |
| `tools/series.py --feel` | drive in the web app and judge the same sets of values, without knowing which one it is |

The robot switches its motors off when it hears nothing from the tool for a second.

## 1. Measure the robot

Follow {doc}`../hardware/bringup` until every parameter in {doc}`parameters` is marked
`measured`. Wrong wiring parameters make tuning impossible: an inverted encoder, for example,
turns the velocity loop's negative feedback into positive feedback.

## 2. Check the estimator

Flash the firmware, stand the robot upright by hand, watch the telemetry (`pitch`, `pitch_rate`)
and tilt it slowly:

- Pitch must read about 0 when the robot is balanced by hand, and grow **positive when tilted
  forwards** (REP-103). If the sign is wrong, the IMU mounting parameters are wrong.
- `pitch_rate` must be close to 0 while still. If not, the robot moved during calibration; disarm,
  keep it still for 2 s and try again.

## 3. First balance

Lay the robot on its front edge, keep a metre in front of it clear and run `tools/robot.py arm`. It
stands up by itself. If you hold it upright instead, it starts balancing after 0.5 s within 3° of
upright. A wrong sign shows up as the robot driving away from the direction it leans and falling
within a second. The tilt fault cuts the motors at 22°.

## 4. Let it tune itself

`tools/tune.py` needs about a metre of free floor in every direction and 20 minutes. In every trial
the robot stands, gets pushes from its own motors, drives, reacts to short commands and turns. The
program computes eleven metrics from the recording of every control cycle.

1. A plan of 24 trials changes all parameters at the same time (Plackett-Burman design with
   foldover), with check runs in between.
2. The values it recommends then have to win five interleaved rounds against the current ones.
   Otherwise nothing changes.
3. Trials in which the robot touched something are recognised by a sudden yaw motion and repeated.

Recording, metrics and state are on disk at once (`logs/tune/`), so a session survives a fall, a lost
connection or an empty battery and continues where it stopped. To keep a result, enter it as the
default in `BalanceConfig` in `shared/balance_core`.

## 5. Tune by hand

Single values can be changed while the robot balances, in the web app or with
`set <parameter> <value>` over telnet. Tune from the inside out:

| Loop | Value | Increase until | Then |
|---|---|---|---|
| Pitch $K_p$ | 4 | the robot oscillates quickly (several Hz) | back off by a third |
| Pitch $K_d$ | 0.05 | the oscillation is damped | stay below 0.08, above it oscillates at 10 Hz |
| Pitch $K_i$ | 26 | the speed follows the command well | too much causes slow rocking |
| Velocity $K_p$ | 0.3 | the robot holds its position under small pushes | back off if it starts to rock slowly |
| Velocity $K_i$ | 0.1 | it returns to rest without creeping | too much causes slow oscillation |
| Yaw rate $K_p$, $K_i$ | 0.12, 0.4 | turns follow the command | reduce if turning upsets balance |

Symptoms and causes:

| Symptom | Likely cause |
|---|---|
| Fast oscillation (> 3 Hz) | pitch $K_p$ too high or $K_d$ too low |
| Slow rocking back and forth | velocity gains too high, or pitch $K_i$ too high |
| Creeps in one direction | velocity $K_i$ too low, or the centre of mass is far off the axle |
| Falls slowly in one direction | motor or encoder inversion wrong, or motors saturating (check duty in telemetry) |
| Motors buzz | pitch $K_d$ too high for the gyro noise |

## 6. What the model can and cannot do

`sim::PendulumParams` holds the measured parameters, and the closed-loop tests run the real
controller on this model. It is a rigid body: it is good for finding errors, but too optimistic about
high gains, because the foam tyres and gears of the real robot give way. Values from the model always
need a comparison on the robot.
