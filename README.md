# Advanced Fire Fighter Bot

Firmware for a small Arduino Uno robot that finds a flame, drives to it, sprays it with water and checks that it is really out.

<img src="docs/robot.jpg" alt="The robot: Arduino Uno, L298N motor driver, three flame sensors at the front, servo, relay and water tank on a four-wheel chassis" width="360">

The focus is on what happens **after** the robot senses a fire. Many small fire fighting robots start the pump as soon as a sensor passes a limit. This one confirms the flame, measures its direction, moves to spraying distance, and uses its sensors to judge every burst of water.

**Status:** compiled for the Arduino Uno and tested in software (see [Testing](#testing)). It has not been run on the physical robot yet. Follow [First run](#first-run) before using water.

## How it reacts to a fire

![Flow of the robot's states from search to watch](docs/flow.png)

| Step | What the robot does |
|---|---|
| **Confirm** | Stands still and checks whether the light flickers. A flame varies at a few hertz. A steady lamp does not. |
| **Align** | Turns in short pulses. Each pulse matches the remaining angle, and the angle is measured again after each one. |
| **Approach** | Steers towards the flame and slows down as the light grows. Stops at spraying distance and backs away if it is too close. |
| **Suppress** | Sprays in bursts of up to 1.6 s with a narrow sweep around the measured direction. |
| **Assess** | Stops the pump and compares the light with the value before the burst. If it is weaker, the robot repeats. If not, it widens the sweep, then changes its distance. |
| **Verify and watch** | The spot must stay dark for 1 s. The robot then watches it for 6 s and sprays at once if the flame returns. |

### Direction from flicker

Three light sensors can estimate direction by comparing brightness, but a lamp in the same view pulls the result towards itself. This robot compares only the part of the light that flickers. A flame makes the sensors that see it move together, and a steady lamp adds nothing.

![Measured direction against true direction, with a lamp in view](docs/direction.png)

The calculation needs a few integer operations per sample and runs on the Uno 100 times per second. See [`src/flame_sense.cpp`](src/flame_sense.cpp).

### Safety

- The relay pin is set to "off" before it becomes an output, so the pump does not start at power-up.
- The pump runs in one state only and never while the robot is driving.
- There are three separate limits: length of one burst, total pump time, and an independent cut-off in the hardware layer.
- A watchdog resets the board if the program hangs.
- After 8 failed bursts or an empty water budget, the robot stops and flashes its LED quickly.

## Hardware

| Part | Arduino pin |
|---|---|
| Flame sensors (analog): left, centre, right | A0, A1, A2 |
| L298N, left motors: ENA, IN1, IN2 | D5, D8, D9 |
| L298N, right motors: ENB, IN3, IN4 | D6, D10, D11 |
| Relay module for the pump (active low) | D3 |
| SG90 servo for the nozzle | D4 |

- Give the servo its own 5 V supply and connect all grounds.
- Fit a 10 kΩ resistor from the relay input to 5 V. It keeps the pump off while the board starts.
- Fit a diode across the pump, with the striped end on the positive side.
- Point the two outer flame sensors 15 to 30 degrees outwards.

## Build

Install [PlatformIO](https://platformio.org/), then:

```
pio run -e uno -t upload      # normal firmware
pio run -e bench -t upload    # sensors only: motors, servo and pump stay off
pio device monitor            # 115200 baud
```

## First run

Work on a surface that cannot burn, use one candle, and keep a fire extinguisher within reach.

1. **Bench mode, no flame.** Upload `bench` and open the monitor. `L`, `C` and `R` should stay near 0.
2. **Direction.** Put a lit candle 20 degrees to the right. `deg` should read about 20. If it does not, adjust `BEARING_TO_DEG`.
3. **Spraying distance.** Put the candle where the water lands. Write the highest of `L`, `C` and `R` into `STOP_RISE`.
4. **Flicker.** With the candle, `flick` should stay above `FLICKER_MIN_PCT`. With a lamp, it should stay below.
5. **Turning.** Upload `uno` with the pump disconnected. Adjust `TURN_90_MS` until a turn is about 90 degrees.
6. **Nozzle side.** If the nozzle points away from the flame, set `SERVO_RIGHT_SIGN` to `-1`.
7. **Water.** Connect the pump, set `PUMP_BUDGET_MS` to suit the tank, and repeat with the candle.

All values are in [`src/config.h`](src/config.h). The ones to check are marked `TUNE`.

## Testing

| Test | Result |
|---|---|
| Build for Arduino Uno | 12,108 bytes of flash (37%), 559 bytes of RAM (27%) |
| Compiled program on a simulated ATmega328P | 400 samples per second per sensor as designed, no resets, pump off during start-up |
| Unit tests | All pass |
| Simulated rooms | See below |

The simulator runs the real firmware in a virtual room with motors, sensors, a flame and a water jet. Each row covers 1,000 random rooms that were not used for tuning.

| Room | Fire out within 120 s | Median time | Mean pump time |
|---|---|---|---|
| Flame straight ahead, 0.3 to 0.5 m | 99.9% | 5.0 s | 1.7 s |
| Flame to the side, 0.3 to 0.5 m | 99.7% | 6.2 s | 1.8 s |
| Flame further away, 0.6 to 1.6 m | 93.5% | 10.3 s | 1.5 s |
| Flame and a lamp, 0.6 to 1.6 m | 75.6% | 12.8 s | 2.9 s |
| Lamp only | pump started by mistake in 1.4% | | |

The motor, sensor and water values in the simulator are assumptions, not measurements of the robot. The results show that the logic works. They do not predict how often the real robot will succeed.

Run the tests on a PC:

```
g++ -std=c++11 -Isrc test/test_response.cpp src/flame_sense.cpp src/fire_response.cpp -o run_tests && ./run_tests
g++ -O2 -std=c++17 -Isim/mock -Isrc sim/world.cpp src/*.cpp -o sim/sim && python3 sim/run_sim.py --runs 1000 --seed 10001
```

`./sim/sim 10028 mixed 0.5 15 log` prints one run line by line.

## Limits

- There is no obstacle sensor. The robot can drive into furniture.
- A lamp close to the flame is still the hardest case. In the simulated rooms with a lamp, 6 of 845 "fire out" reports came too early. Without a lamp there were none in 3,252.
- A flame that hardly flickers can be mistaken for a lamp. Set `FLICKER_MIN_PCT` to 0 to accept steady light as fire.
- Water must not be used on electrical or oil fires. This is an educational robot, not a safety device.

## Files

```
src/config.h            pins and tuning values
src/flame_sense.*       light level, direction and flicker
src/fire_response.*     decisions, one step every 10 ms, no delays
src/main.cpp            Arduino inputs and outputs
test/                   unit tests for a PC
sim/                    room simulator and summary script
```
