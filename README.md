# BLDC Motor Driver

A speed controller for a small 24 V brushless motor with Hall sensors. It starts the motor smoothly, holds a set speed and shuts down on overcurrent, overheating or a stall.

Made by Jayam Srivastava.

## Hardware

- Nucleo-F446RE
- X-NUCLEO-IHM07M1 driver board (L6230)
- 24 V BLDC motor with Hall sensors, rated under 1.4 A
- 10k thermistor and a 10k resistor
- Bench supply with a current limit

## Wiring

The driver board plugs onto the Nucleo.

| From | To |
|------|----|
| Motor phases | J2 |
| Halls H1, H2, H3, 5V, GND | J3 pins 1 to 5 |
| Bench supply | J1 |
| Thermistor | PC4 (CN10 pin 34) and GND |
| 10k resistor | PC4 and 3.3 V |

Leave the driver board's jumpers as they come. **J9 must be open**, or 24 V reaches the Nucleo.

## Build

Needs `arm-none-eabi-gcc`, `make` and `openocd`. On Windows run it from Git Bash.

```
make
make flash
```

Set `POLE_PAIRS` in `src/config.h` to match the motor. `make test` runs the control code against a simulated motor and needs a normal `gcc`.

## Use

Clamp the motor down and keep hands clear of the shaft. Open the USB serial port at 115200 baud and send:

| Command | |
|---------|--|
| `run`, `stop` | the blue button also stops the motor |
| `speed 1000` | target in RPM, 200 to 4000 |
| `limit 500` | current limit in mA |
| `trip 1400` | overcurrent fault in mA |
| `hot 70` | overheat fault in °C |
| `hall` | print the Hall pattern when it changes |
| `map 0` | phase order, 0 to 5 |
| `dir 0` | direction, 0 or 1 |
| `kp 80`, `ki 800`, `kd 200` | PID gains in thousandths |
| `clear` | clear a fault |

For a new motor, start at 12 V with `limit 200` and try each `map`. Keep the one that reaches the target speed with the least current.

## Faults

The red LED turns on and the motor stays off until `clear`.

| Code | |
|------|--|
| 1 | overcurrent |
| 2 | overheating, or the thermistor is loose |
| 3 | stall |
| 4 | the driver chip shut itself down |
| 5 | bad Hall signal |

## Graphs

```
pip install pyserial matplotlib
python tools/log.py COM5 step.csv "0:speed 1000" 0.2:run "6:speed 2000" 12:stop
python tools/plot.py step.csv
```
