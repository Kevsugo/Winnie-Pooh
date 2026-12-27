<h1 align="center">Winnie-Pooh</h1>
<p align="center"><strong>High-speed line-following robot · Embedded control · Experimental telemetry</strong></p>

<p align="center">
  <img src="assets/robot.webp" alt="Photograph of the Winnie-Pooh line-following robot and its 16-channel IR sensor bar" width="410">
</p>

<p align="center"><code>RP2040</code> · <code>C</code> · <code>Python</code> · <code>PID</code> · <code>ADALINE</code> · <code>PyQtGraph</code></p>

## Project overview

Winnie-Pooh is a student robotics project developed at Universidad de Pamplona, Colombia, for high-speed line following. The robot integrates a 16-channel infrared sensor array, closed-loop DC motor speed control, adaptive algorithms and a Python telemetry interface.

The team participated in the XIX Olimpiadas de Robótica in Cúcuta, Colombia, on 11–12 December 2026, under the team name **Los amigos del Bosque**. The competition participation certificate records the robot name as Winnieh Poo.

### Reported development results

| Initial test lap | Best reported test lap | Reduction in lap time |
| :---: | :---: | :---: |
| 10.8 s | **6.5 s** | **39.8%** |

The values are reported development test results; they are not official competition times. The improvement reflects iterative control tuning and mechanical adjustments.

## System architecture

```mermaid
flowchart TD
    A["16 IR sensors and MUX"] --> B["Core 0: sensor acquisition"]
    B --> C["Shared line position"]
    C --> D["Core 1: position PID + adaptive ADALINE"]
    D --> E["Speed targets for each wheel"]
    E --> F["M.I.M. + PID + ADALINE"]
    F --> G["PWM and DC motors"]
    G --> H["Quadrature encoders"]
    H --> F
    F --> I["Telemetry queue"]
    I --> J["Core 0: USB serial"]
    J <--> K["Python desktop interface"]
```

The dual-core firmware separates sensor acquisition and USB communication from the time-critical control loop. The outer position controller adjusts wheel speed targets; the inner controllers regulate each motor using encoder feedback.

## Key features

- Multiplexed 16-channel infrared sensor acquisition with white/black calibration.
- Local centroid and interpolated position estimation.
- Three-zone position PID and adaptive ADALINE correction.
- Multiple inverse motor models (M.I.M.) and encoder-based wheel speed control.
- Nominal 10 ms control loop, with dedicated sensor acquisition and telemetry logging.
- Speed scheduling, line-loss recovery and safety-stop logic.
- Python desktop interface for configuration, live plots and CSV export.

See the [hardware and calibration notes](docs/HARDWARE.md) for the archived PCB pin mapping.

## Experimental telemetry

![Measured line position, target and measured RPM and PWM commands from the 11 December recording](assets/telemetry.png)

| Metric from sample CSV | Recorded value |
| --- | ---: |
| Log samples | 783 |
| Log interval | 30 ms |
| Last logged time | 23.49 s |
| Lost-line samples | 0 |
| Mean absolute line position | 24.9 mm |

This log is a separate recorded session. It contains no lost-line samples but significant position errors remain. It must not be interpreted as a single 6.5 s lap. The raw data and parameters are included for reproducibility; the plot is generated from the actual run.

## Repository contents

| Directory | Contents |
| --- | --- |
| [firmware](firmware/) | Archived V7.1 RP2040 C source and adapted CMake build file |
| [telemetry](telemetry/) | V7.1 Python GUI and original run-metrics helper |
| [data](data/) | Original CSV recording and parameter JSON |
| [docs](docs/) | Hardware notes and reproducible telemetry chart script |
| [assets](assets/) | Robot photograph and measured telemetry chart |

## Running the tools

### Desktop telemetry

Install Python and dependencies, then start the interface for a compatible device connected over USB serial.

```bash
cd telemetry
python -m pip install -r requirements.txt
python interfaz_seguidor_v7_1.py
```

Select the serial port and connect. Verify device configuration and calibration before allowing motion. Test on a supported, secured robot with the wheels clear of the surface first.

### Firmware

Install the Raspberry Pi Pico SDK, its compatible Arm toolchain and CMake. Configure the PICO_SDK_PATH environment variable and select the board definition matching the custom hardware. For an RP2040 Pico SDK baseline:

```bash
cmake -S firmware -B firmware/build -DPICO_BOARD=pico
cmake --build firmware/build
```

These are build instructions for the retrieved source snapshot. The adapted CMake configuration has not been compiled in this environment; the correct board definition and pin assignments must be verified before flashing. The source is specific to the custom PLACA_2026 hardware.

### Recreate the telemetry plot

From the repository root:

```bash
python -m pip install numpy matplotlib
python docs/analyze_run.py
```

For the original metrics utility:

```bash
python telemetry/metricas_corrida.py data/corrida_20261211_173433.csv
```

Its additional velocity and distance estimates depend on the wheel geometry assumptions in the script.

## Development status

The included V7.1 firmware and GUI are the most recently updated matching source files recovered from the development archive. Later-numbered experimental variants exist; the snapshot is provided to document the development process. The firmware version responsible for the best reported lap has not been independently established. No hardware or GUI execution test is claimed for this repository package.

## Credits

Student engineering project — Universidad de Pamplona.
Competition team: Los amigos del Bosque.

Portfolio maintained by [Kevin Zahir Suárez Goyeneche](https://github.com/Kevsugo).
[LinkedIn](https://www.linkedin.com/in/kevsugo/)

Project collaborators retain credit for their contributions. No license is asserted for material whose ownership has not been confirmed.
