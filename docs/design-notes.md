# Design notes

Everything here was written after the project was finished, going back through
the firmware with the original written design next to it. The three findings in
section 2 were not known at the time.

## 1. What the system does

Three zones by distance from the platform edge: green beyond 32 cm, yellow
between 20 cm and 32 cm, red within 20 cm. A TFmini-S LiDAR on an SG90 servo
sweeps roughly ±45° across the platform; two Sharp GP2Y0A41SK infrared sensors
sit on the zone boundaries and fire when someone crosses them. The two sensing
methods cover each other's weakness: the LiDAR gives a distance anywhere in the
swept area but only along the current beam, the IR sensors are instantaneous
but only on a line.

A third IR sensor at the track detects an arriving train. When it fires, every
alert is silenced — passengers have to approach the edge to board, so an alarm
at that moment would train people to ignore it.

### Sensing

The TFmini-S reports over UART in 9-byte frames beginning `0x59 0x59`, with the
distance in bytes 2–3, little-endian. Frames are assembled a byte at a time in
`HAL_UART_RxCpltCallback`, resynchronising on the header if a byte arrives out
of place.

The Sharp sensors output a voltage that falls non-linearly with distance,

$$
V(d) = \frac{a}{d + b}
$$

with $a \approx 12.0$ and $b \approx 0.5$ for the GP2Y0A41SK. The firmware does
not convert counts to distance; it compares the raw 12-bit ADC count against a
threshold, which is one comparison instead of a division. The zone sensors use
40 counts, just above the noise floor, so any reflection inside their 30 cm
range counts as a detection. The train sensor uses 500 counts: solving
$V = a/(d+b)$ for $V = 0.40$ V gives $d \approx 29.5$ cm, so it sees the train
and ignores everything further away.

### Inter-board protocol

UART5 at 9600 baud, 8N1, interrupt-driven receive on both ends.

* sensing → alert: `"yellow,red\n"`, e.g. `"0,1\n"`, once per main loop
  (~50 ms).
* alert → sensing: `"0\n"` or `"1\n"`, sent only when the train state changes.

Sending the train flag on change rather than periodically keeps the link almost
idle: at 9600 baud a 4-byte message takes about 4 ms, and the sensing board
transmits one every loop, so the link is roughly 8 % occupied.

The first version of this only worked one way. UART5 on the sensing board was
configured for transmit and the receive interrupt was never enabled, so the
board could not be told a train had arrived. The fix was to enable the UART5
NVIC interrupt and add a second branch to `HAL_UART_RxCpltCallback`, which now
serves both USART1 (LiDAR frames) and UART5 (train flag) and dispatches on
`huart->Instance`.

## 2. Three places where the design and the firmware disagree

### 2.1 The servo sweeps about ten times slower than designed

`boards/sensing/Core/Src/main.c`:

```c
367:  if ((HAL_GetTick() - last_servo_time) >= 5)   /* step every 5 ms */
386:  HAL_Delay(50);                                /* ...inside a 50 ms loop */
```

The guard is correct in isolation, but it sits inside a loop that ends with a
50 ms delay, so it can be reached at most once per 50 ms. The compare value
moves 60 µs per step across the 1100–1900 µs range, so a sweep is

$$
\frac{1900 - 1100}{60} \approx 14 \text{ steps} \times 50 \text{ ms} \approx 700 \text{ ms}
$$

per direction, against the 70 ms the design assumed. Whatever the sweep was
meant to guarantee about temporal coverage, it does not.

### 2.2 Zone classification uses slant range, not perpendicular distance

The written design classifies on the perpendicular coordinate,

$$
x = d \sin\theta, \qquad y = d \cos\theta
$$

with the zone decided by $y$. The firmware does this instead:

```c
296:  if (distance < 20)        { red_zone = 1; }
300:  else if (distance < 32)   { yellow_zone = 1; }
```

`distance` is the raw LiDAR reading — the slant range along the current beam —
and the servo angle never enters the comparison. At the sweep extremes, where
$\theta = \pm 45^\circ$,

$$
y = d \cos 45^\circ = 20 \times 0.7071 = 14.1 \text{ cm}
$$

so a target the firmware calls "red zone at 20 cm" is really 14.1 cm from the
edge, and conversely a target genuinely at 20 cm perpendicular but off-axis
reads as 28.3 cm of slant range and is classified yellow. The red-zone boundary
bows outward toward the sweep extremes — which is exactly where the one failed
trial happened. The report attributed that failure to lateral coverage width;
the coordinate mismatch is at least as likely a cause, and the two are hard to
separate without the hardware.

### 2.3 Display thresholds do not match alert thresholds

```c
316:  if (distance > 0 && distance < 18)        /* LCD red    */
318:  else if (distance > 0 && distance < 27)   /* LCD orange */
```

against 20 cm and 32 cm in the alert logic. Between 27 cm and 32 cm the buzzer
and LED are in yellow-zone behaviour while the on-screen text is black; between
18 cm and 20 cm the screen is orange while the alert is still yellow. Nobody
noticed because the two are read at different moments — you look at the LEDs
when the buzzer sounds, and at the screen when it doesn't.

None of the three are fixed here. Correcting them without hardware to re-test
on would produce a firmware whose behaviour nobody has measured, which is worse
than a known-imperfect one that matches its published numbers.

## 3. Making it reproducible

The project was an STM32CubeIDE workspace. Four things stopped it building
anywhere else:

1. the generated `.d` dependency files contain Windows paths, and the colon in
   `C:` makes GNU make read them as multiple targets;
2. the makefile hard-codes an absolute path to the linker script;
3. 61 generated `.mk` files carry absolute include paths to the BSP and font
   directories;
4. `-fcyclomatic-complexity` is a vendor addition, not a GCC flag.

The Makefile at the repository root replaces all of that. It builds both images
from the same sources with `arm-none-eabi-gcc` and produces identical section
sizes to the original IDE build:

```
  text    data     bss   image
 55528     188    3396   sensing
 49632     184    2696   alert
```

`Drivers/` and `Utilities/` are shared between the two boards instead of being
duplicated — the two copies in the original workspace were identical except for
the TIM module, which only the sensing board uses and which is harmless to
compile for both.

## 4. An independent check on the stack usage

The build emits GCC `-fstack-usage` data. Running
[stackbound](https://github.com/andrealo20/stackbound) — a static stack
analyser that works from the ELF and never sees the source — over the sensing
image and comparing its per-function frame sizes against GCC's own numbers:

**170 functions with an unambiguous `.su` entry, 170 exact agreements, zero
disagreements.** That covers HAL, BSP and newlib code, none of it written for
this project.

The first attempt at this comparison reported 9 mismatches. They were all
`MspInit`-style functions, which have weak duplicate definitions across
translation units, so keying the comparison by function name alone collided
entries from different files. Restricting it to names with a single `.su` entry
removed every mismatch. The tool was right; the comparison was wrong.

The same run also found a real limit of the analyser rather than of the
firmware: it cannot produce a finite whole-program bound here. `sscanf` and
`sprintf` from newlib call through function pointers, the analyser's fallback
tier admits every address-taken function at those sites, and that introduces a
cycle through most of the call graph. A bound of "unbounded" is honest but
useless — and it is a concrete next milestone for that tool.
