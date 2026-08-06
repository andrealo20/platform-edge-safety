# Platform Edge Safety System

[![CI](https://github.com/andrealo20/platform-edge-safety/actions/workflows/ci.yml/badge.svg)](https://github.com/andrealo20/platform-edge-safety/actions/workflows/ci.yml)
[![licence: MIT](https://img.shields.io/badge/licence-MIT-blue.svg)](LICENSE)
[![target: STM32F429](https://img.shields.io/badge/target-STM32F429-orange.svg)](boards/)
[![language: C11](https://img.shields.io/badge/language-C11-blue.svg)](boards/)

**A two-board Cortex-M4 system that detects people standing too close to a
railway platform edge, escalates the alert as they get closer, and silences
itself when a train arrives — because passengers have to approach the edge to
board.**

Built and tested on a scale model with a scanning LiDAR, three infrared
sensors, a servo, an RGB LED and a buzzer. Across 55 trials it detected the
person in **29 of 30 trials where someone was present**, with **no false alarms
in the 25 trials where nothing should have triggered**. The single miss was in
the red zone — the most dangerous one — and §"What I found" below is about why.

![The system on the scale model](docs/figures/model-photo.png)

## How it works

The platform is divided into three zones by distance from the edge. A LiDAR on
a servo sweeps the whole area; two fixed IR sensors sit on the zone boundaries
and catch anyone crossing them. A third IR sensor at the track detects an
arriving train.

| Zone | Distance from the LiDAR | Response |
|---|---|---|
| Green | beyond 32 cm | green LED, no alert |
| Yellow | 20–32 cm | yellow LED, three short beeps on entry |
| Red | within 20 cm | red LED, continuous buzzer |
| Train present | — | everything silenced |

![Top-down layout of the platform model](docs/figures/platform-layout.png)

Two boards, so that sensing and alerting are physically separable the way they
would be on a real platform:

| Board | Role | Peripherals |
|---|---|---|
| `sensing` | reads the person-detection sensors, classifies the zone, sends the result | TFmini-S LiDAR (USART1, 115200), SG90 servo (TIM2 PWM), 2× Sharp GP2Y0A41SK (ADC1) |
| `alert` | detects the train, drives the outputs, silences everything when a train is in | 1× Sharp GP2Y0A41SK (ADC1), RGB LED, buzzer |

They talk over UART5 at 9600 baud, 8N1, with interrupt-driven receive on both
ends: `sensing` sends `"yellow,red\n"` after every loop, `alert` sends `"0\n"`
or `"1\n"` only when the train state changes.

![Two live operating states on the on-board LCDs](docs/figures/lcd-states.png)

## Results

11 scenarios, 5 trials each. Rather than a single accuracy figure, the two
numbers that matter for a safety system, which do not trade off equally:

| | Trials | Correct | |
|---|---:|---:|---|
| A person was present and should have been detected | 30 | 29 | **96.7 % sensitivity** |
| Nothing should have triggered an alert | 25 | 25 | **0 false alarms** |

The one failure: a person standing still deep in the red zone, near the side
wall, in the corner the LiDAR sweep does not reach and the boundary IR sensor
has already been crossed past. On the model the area was taped off; on a real
platform it would be gated.

## What I found going back through the firmware

Re-reading the code a year later, with the written design next to it, turned up
three places where the two disagree. All three are verifiable from the sources
in this repository; `docs/design-notes.md` has the line references and the
arithmetic.

1. **The servo sweeps about ten times slower than designed.** The step is gated
   on a 5 ms timer, but it lives in a loop that ends in `HAL_Delay(50)`, so it
   advances once per iteration — roughly 700 ms per sweep direction instead of
   the intended 70 ms.
2. **Zone classification uses slant range, not perpendicular distance.** The
   design classifies on the perpendicular distance, the range multiplied by the
   cosine of the sweep angle; the firmware compares the raw LiDAR reading
   against 20 cm and 32 cm and never uses the servo angle. At the ±45° extremes
   of the sweep a 20 cm slant range is only 14.1 cm perpendicular, so the
   red-zone boundary bows outward exactly where the blind spot was measured.
   This is the most likely mechanism behind the one failed trial.
3. **The LCD colour thresholds do not match the alert thresholds.** The display
   switches colour at 18 cm and 27 cm; the alert logic switches at 20 cm and 32
   cm. Between 27 cm and 32 cm the buzzer is in yellow-zone behaviour while the
   text on screen is still black.

None of these were known at the time. Finding them is the reason this
repository exists rather than sitting as a PDF.

## Build

Requires `arm-none-eabi-gcc`. No IDE.

```sh
make            # both boards into build/<board>/<board>.elf
make sensing    # one board
make clean
```

```
   text    data     bss     dec     hex   filename
  55528     188    3396   59112    e6e8   build/sensing/sensing.elf
  49632     184    2696   52512    cd20   build/alert/alert.elf
```

The original project was an STM32CubeIDE workspace whose generated makefiles
carried absolute Windows paths to the linker script and to the BSP includes,
plus a vendor-only compiler flag. It built on exactly one machine. The Makefile
here replaces it. Built with the same toolchain the original images were built
with, `arm-none-eabi-gcc` 13.2 with Debian's newlib, it reproduces their section
sizes exactly. Built with a different one it does not, and should not be
expected to: section sizes are a property of the compiler and the C library, not
of the sources. Arm's own `gcc-arm-embedded` on macOS links a different newlib
and gives 51668/176/3392 for the sensing image against 55528/188/3396 above. CI
checks the exact sizes against the reference toolchain on Linux, and on both
platforms checks the thing that is toolchain-independent: that the image fits
the 2 MB of flash and 256 kB of SRAM on the part. The CubeMX `.ioc` files are
kept under `boards/*/cubemx/` so the peripheral configuration is still the
source of truth.

## Repository layout

```
boards/sensing/     firmware for the sensing board (LiDAR, servo, zone IR)
boards/alert/       firmware for the alert board (train IR, LED, buzzer)
Drivers/            ST HAL, CMSIS and Discovery BSP, shared by both images
Utilities/Fonts/    BSP font tables
docs/design-notes.md  the three findings, the theory, the reproducibility work
```

## Attribution

Originally a three-person MSc group project. My own contribution was the
inter-board UART protocol, the UART RX/TX interrupt handlers, and the firmware
implementation and debugging on both boards; the zone classification logic and
thresholds, the integration testing and the accuracy measurements were shared
across the group. Sensor bring-up on the sensing board and the alert outputs on
the alert board were done by other group members, who have agreed to this
publication and have asked not to be named.

The analysis in "What I found", the portable build and everything under
`docs/` are mine and were done after the fact.

## Limitations

Stated here rather than left to be discovered.

* **The measurements cannot be reproduced from this repository.** The hardware
  no longer exists and the per-trial raw logs were not kept. The numbers above
  come from the original test campaign; the table is all that survives of it.
  The firmware builds and is inspectable — the results are not re-runnable.
* **Scale model, not a platform.** Distances are in tens of centimetres, the
  "passengers" were cardboard figures, and the lighting was one indoor room.
  Sharp IR sensors are sensitive to ambient light and would behave differently
  outdoors.
* **The three findings above are unfixed.** They are documented, not corrected:
  fixing them without hardware to re-test on would produce a firmware whose
  behaviour nobody has measured, which is worse than a known-imperfect one that
  matches its published results.
* **No RTOS, no watchdog, no fault handling.** A super-loop with a 50 ms period
  and interrupt-driven UART receive. Adequate for a prototype, nowhere near
  what a safety-related deployment would require.
* **Vendored ST drivers.** `Drivers/` and `Utilities/` are STMicroelectronics
  code, redistributed under their own licence headers, unmodified.

## Licence

MIT for the firmware and documentation written for this project — see
[LICENSE](LICENSE). ST's HAL, CMSIS and BSP sources under `Drivers/` and
`Utilities/` keep their original licence headers.
