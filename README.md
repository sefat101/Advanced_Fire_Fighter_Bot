# Advanced Fire Fighter Bot

Arduino Uno robot that finds a flame, drives to it, sprays it and checks that it is out.

<img src="docs/robot.jpg" alt="The robot: Arduino Uno, L298N motor driver, three flame sensors, servo, relay and water tank on a four-wheel chassis" width="320">

**Status:** compiled and simulated. Not yet run on the physical robot.

## How it works

![Robot states from search to watch](docs/flow.png)

| State | Action |
|---|---|
| Confirm | Checks that the light flickers. Rejects steady lamps. |
| Align | Turns in short pulses and measures the angle after each. |
| Approach | Steers to the flame and stops at spraying distance. |
| Suppress | Sprays for up to 1.6 s with a narrow sweep. |
| Assess | Compares the light before and after. Repeats, widens the sweep or moves. |
| Verify, watch | Needs 1 s of darkness, then guards for 6 s. |

Direction comes from the flickering part of the light, so a lamp does not pull the aim away:

![Measured direction against true direction, with a lamp in view](docs/direction.png)

**Safety:** pump off at power-up and while driving, limits on burst and total pump time, watchdog, stop after 8 failed bursts.

## Wiring

| Part | Pin |
|---|---|
| Flame sensors: left, centre, right | A0, A1, A2 |
| L298N left: ENA, IN1, IN2 | D5, D8, D9 |
| L298N right: ENB, IN3, IN4 | D6, D10, D11 |
| Pump relay (active low) | D3 |
| Nozzle servo (SG90) | D4 |

- Servo on its own 5 V supply, all grounds connected
- 10 kΩ from relay input to 5 V
- Diode across the pump, stripe to positive
- Outer sensors 15 to 30 degrees outwards

## Build

With [PlatformIO](https://platformio.org/):

```
pio run -e uno -t upload      # robot
pio run -e bench -t upload    # sensors only: motors, servo and pump off
pio device monitor            # 115200 baud
```

## First run

One candle, a surface that cannot burn, a fire extinguisher within reach. All values are in [`src/config.h`](src/config.h).

1. Load `bench`. Without a flame, `L`, `C` and `R` read near 0.
2. Candle 20 degrees to the right: `deg` reads near 20. Adjust `BEARING_TO_DEG`.
3. Candle where the water lands: set `STOP_RISE` to the highest of `L`, `C` and `R`.
4. Set `FLICKER_MIN_PCT` between the `flick` values of a lamp and the candle.
5. Load `uno` with the pump disconnected. Set `TURN_90_MS` for a 90 degree turn. If the nozzle points the wrong way, set `SERVO_RIGHT_SIGN` to `-1`.
6. Connect the pump. Set `PUMP_BUDGET_MS` for the tank.

## Tests

- 12,108 bytes of flash (37%), 559 bytes of RAM (27%)
- 400 readings per second per sensor on a simulated ATmega328P
- 1,000 simulated rooms per row:

| Room | Fire out in 120 s | Median time | Mean pump time |
|---|---|---|---|
| Flame ahead, 0.3 to 0.5 m | 99.9% | 5.0 s | 1.7 s |
| Flame to the side, 0.3 to 0.5 m | 99.7% | 6.2 s | 1.8 s |
| Flame at 0.6 to 1.6 m | 93.5% | 10.3 s | 1.5 s |
| Flame and lamp, 0.6 to 1.6 m | 75.6% | 12.8 s | 2.9 s |
| Lamp only | pump started in 1.4% | | |

Motor, sensor and water values in the simulator are assumptions, not measurements.

```
g++ -std=c++11 -Isrc test/test_response.cpp src/flame_sense.cpp src/fire_response.cpp -o run_tests && ./run_tests
g++ -O2 -std=c++17 -Isim/mock -Isrc sim/world.cpp src/*.cpp -o sim/sim && python3 sim/run_sim.py --runs 1000 --seed 10001
```

## Limits

- No obstacle sensor.
- With a lamp in view, 6 of 845 "fire out" reports came too early. Without one, 0 of 3,252.
- A calm flame can pass as a lamp. `FLICKER_MIN_PCT 0` accepts steady light as fire.
- Not for electrical or oil fires. Not a safety device.
