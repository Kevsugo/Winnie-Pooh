# Hardware and control architecture

The archived V7.1 source targets the custom PLACA_2026 based on RP2040. The firmware's pin definitions are authoritative for that specific PCB, and may differ from earlier bench prototypes.

| Signal | RP2040 GPIO |
|---|---|
| IR emitter enable | GP11 |
| MUX select C0–C3 | GP12–GP15 |
| Multiplexed analog input | GP26 / ADC0 |
| Motor 1 bridge inputs B, A, nSLEEP | GP10, GP2, GP3 |
| Motor 2 bridge inputs B, A, nSLEEP | GP6, GP27, GP19 |
| Encoder 1 A/B | GP7, GP16 |
| Encoder 2 A/B | GP22, GP23 |
| BOT1 start/stop | GP20 |
| BOT2 calibration | GP21 |
| Status LEDs 1–3 | GP18, GP17, GP25 |
| UART0 TX/RX | GP0, GP1 |

The source also uses board-specific power latch and Bluetooth reset outputs. Check the complete pin map and schematic before energizing unfamiliar hardware. This mapping is informational and is not a wiring guide for a standard Pico board.

## Timing and calibration

The V7.1 firmware defines a nominal 10 ms controller period and a 2 ms sensor publication interval. The example recording reports a 10 ms control period and a 30 ms logging interval. Sensor calibration consists of three seconds on white, two seconds to move to black, and three seconds on black, with a contrast check across all channels.

## Control notes

The external position controller uses three gain zones, blended PID coefficients and ADALINE-based adaptive correction. The inner motor controllers combine multiple inverse models, PID and adaptive contributions with quadrature encoder feedback. The source includes speed scheduling, lost-line recovery, a safety-stop phase and data logging.

Source file header comments describe earlier iterations in places. Use current constants and implementation when verifying behavior.
