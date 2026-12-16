# g2fw: firmware contract

This file is the **single source of truth** for the firmware. If the code and this README
disagree, the code is wrong, or this README is changed first in its own PR.

- **Board:** ESP32-DevKitC-32E, the module on our drone PCB (`board = esp32dev`). The DOIT ESP32
  DEVKIT V1 used on the breadboard has the same chip and GPIO numbers.
- **Module:** ESP32-WROOM-32E, without PSRAM. IO16 and IO17 (INT_TOF_INF, INT_ALT) are free only
  on WROOM modules: a WROVER module uses them for its PSRAM. Do not swap the module without
  moving those two signals.
- **PlatformIO env:** `esp32` (`pio run -e esp32`). CI builds it in the job `build (esp32)`.
- **Serial port (UART0, USB of the DevKit):** 115200 baud. This is the output the tests read.
- **Firmware version:** taken from the git tags at build time (see *Versions and releases*).

## System architecture (proposal, 16/12/2026)

> **Proposal, pending approval by the group.** Branch `propuesta-arquitectura-esp32`. It replaces
> the old plan in which the ESP32 sent its measurements to the DSP. If it is approved, the
> sections below become the contract and the new components get their own issues.

**The ESP32 is the brain of the board.** The DSP only *sees*: it finds the gate in the image and
sends its position. The ESP32 reads its own sensors, decides what to do and is the only one that
talks to the flight controller. The flight controller turns our orders into attitude and motor
commands (its own IMUs keep the drone stable, at a much higher rate than ours).

```text
camera --> DSP --$GATE, UART1, 30 Hz----> deteccion --> navegacion ---------+
             \--DSP_SYNC, IO33 (time)---> camera                            |
                                                                            v
tof_front, tof_inf, imu INT2 --> seguridad --"quieto" (always wins)----> fc_link --UART2--> flight controller
```

Two paths, each at its own rate:

| Path | Input | Rate | Output |
|------|-------|------|--------|
| **Navigation** (slow) | `$GATE` from the DSP | 30 Hz, set by the camera (NTSC) | where to fly to cross the gate |
| **Safety** (fast) | `tof_front` (INT, 60 Hz), `tof_inf` (up to ~50 Hz), IMU INT2 (free fall / shock) | as soon as each sensor has a new sample | **`quieto`**, which overrides any navigation order |

Every sensor keeps being read at its own rate, as today: nothing waits for the camera. `DSP_SYNC`
only gives the time of each image, so a gate detection can be matched with the sensor samples
taken at the same moment.

### When the ESP32 sends a line to the flight controller

One line format, one sender (`fc_link`). A line is sent **as soon as** any of these happens:

1. a new `$GATE` arrives from the DSP (navigation order, no added delay);
2. `seguridad` detects danger (`cmd=quieto`, without waiting);
3. 20 ms have passed with nothing sent (heartbeat, at least 50 Hz: the last line is repeated, so
   the flight controller side knows the ESP32 is alive; if lines stop arriving, it should stop
   the drone).

While the danger lasts, every line carries `cmd=quieto`. From danger to line on the wire: about
1-2 ms (plus up to ~2.5 ms if a line is still being sent).

## Planned components (proposal)

They follow the same `begin` / `update` / `get` pattern and do not change any existing component.

| Component | What it does | Uses |
|-----------|--------------|------|
| `deteccion` | Reads the `$GATE` frames of the DSP on UART1 RX (IO35), checks header and checksum, keeps the last valid detection and its time. Does not decide anything. | `Serial1`, 115200 |
| `seguridad` | Checks every new sample of `tof_front` (16 zones), `tof_inf` and the IMU INT2 flag. Forces `cmd=quieto` if any of them is in danger. | getters of those components |
| `navegacion` | Turns the last detection into **one** of the 7 orders of `fc_link` with a small state machine. No yaw: the flight controller side controls speed and acceleration. | `deteccion_get()` |
| `fc_link` | Sends the text line shared with group 1 to the flight controller on UART2 (IO25), applying the `quieto` of `seguridad` above everything. | `Serial2` |
| `imu` (change) | Also configures the LSM6DSV16X to raise **INT2 (IO18)** on free fall or shock, detected by the IMU itself. Interrupt routine only sets a flag. | INT2, set up once in `imu_begin()` |

Data flow inside `loop()`: sensors `update()` -> `deteccion_update()` -> `seguridad_update()` ->
`navegacion_update()` -> `fc_link_update()` (sends if one of the three cases above happened).

### deteccion: frame from the DSP (`$GATE`, binary, 14 bytes, little-endian)

Sent by the DSP once per image (30 Hz), **also when there is no gate** (`found = 0`, rest 0).
DSP code: folder `fm_dsp/`, `led_detect.h`, `led_build_gate_frame()` (version 2; until it is
merged into `main`, it lives in branch `fm-dsp-v2`).

| Bytes | Field | Type | Meaning |
|-------|-------|------|---------|
| 0-1   | header | `0xA5 0x5A` | start of frame |
| 2-3   | `seq` | uint16 | image number, wraps at 65535 |
| 4     | `found` | uint8 | 1 = gate (4 LEDs) found, 0 = not found |
| 5-6   | `cx` | int16 | gate centre - image centre, x, px (negative = left) |
| 7-8   | `cy` | int16 | same in y, px (positive = down) |
| 9-10  | `w` | uint16 | apparent gate width, px (bigger = closer) |
| 11-12 | `h` | uint16 | apparent gate height, px |
| 13    | checksum | uint8 | XOR of bytes 2 to 12 |

```cpp
struct deteccion_data_t {
  uint16_t seq;
  bool     found;
  int16_t  cx, cy;      // px, from the image centre
  uint16_t w, h;        // px
  uint32_t rx_us;       // micros() when the frame was complete
};

int deteccion_begin();
int deteccion_update();  // FW_ERR_BAD_DATA on a bad checksum (frame dropped)
int deteccion_get(deteccion_data_t *out);
```

If no valid frame arrives for `DET_TIMEOUT_MS`, `deteccion_get()` reports `found = false`: the DSP
is considered lost (hung, cable, power), not just "no gate".

### seguridad: fast safety path

| Sensor | ESP32 pin | What the interrupt says | Who decides "danger" |
|--------|-----------|-------------------------|----------------------|
| `tof_front` (VL53L8CX) | IO34 | "new 4x4 frame ready" | ESP32: any of the 16 zones < `SEG_FRONT_STOP_MM` |
| `tof_inf` (VL53L1X) | IO16 | "new measurement ready" | ESP32: distance < `SEG_INF_MIN_MM` |
| `imu` INT2 (LSM6DSV16X) | IO18 | "free fall or shock" | the IMU itself |

```cpp
struct seguridad_data_t {
  bool     stop;         // true = danger, fc_link must send cmd=quieto
  uint8_t  cause;        // bit0 tof_front, bit1 tof_inf, bit2 imu free fall, bit3 imu shock
  uint16_t front_min_mm; // closest obstacle ahead, mm
};

int seguridad_begin();
int seguridad_update();
int seguridad_get(seguridad_data_t *out);
```

### navegacion: from detection to order

| State | When | Order |
|-------|------|-------|
| Searching | `found = 0` | `quieto` (no yaw order; a left/right sweep can be tried later) |
| Aligning | gate seen, far from the centre (`cx`, `cy` outside `NAV_DEAD_X` / `NAV_DEAD_Y`) | `izquierda` / `derecha` / `arriba` / `abajo`, one per line, to centre it |
| Forward | gate centred | `adelante` |
| Crossing | gate was big and centred, then disappears | `adelante` for `NAV_CROSS_MS`, then Searching |

A short loss (one or two images) does **not** start Searching: the last order is kept for
`NAV_LOST_MS`. When the drone is very close, the LEDs leave the image and `found = 0` arrives:
that is the Crossing state, not a lost gate.

### fc_link: line to the flight controller (UART2, text, shared with group 1)

The company that provides the flight controller controls speed and acceleration; we only say
**what** to do, with 7 orders. They asked both groups to use the same protocol, so we use the
**same text line as group 1** (decision of 16/12/2026). Only the prefix changes: group 1 sends
`[dsp]` (their DSP decides the order), we send `[esp32]`. How each group decides the order is
its own business.

```text
[esp32] t=<ms> cmd=<order>\n
[esp32] t=15320 cmd=izquierda
```

- UART2, 115200 baud, 8N1 (baud rate to confirm with the company). One line per order, ending
  in a line feed.
- `t`: milliseconds since the ESP32 started (`millis()`).
- `cmd`: one of these, lower case, no accents (same codes as group 1):

| Code | `cmd` | The drone |
|-----:|-------|-----------|
| 0 | `quieto` | stays still (no gate, or danger) |
| 1 | `arriba` | goes up |
| 2 | `abajo` | goes down |
| 3 | `izquierda` | moves left |
| 4 | `derecha` | moves right |
| 5 | `adelante` | moves forward |
| 6 | `atras` | moves back |

**To tell the company:** read only `t=` and `cmd=` (the prefix differs between groups), the
baud rate, and that we send one line every 20 ms as a heartbeat even if the order does not change.

### Values to tune in the tests (`// AJUSTAR TRAS PRUEBAS`)

All of them are constants at the top of their component, marked `// AJUSTAR TRAS PRUEBAS`.
The starting values only make the code work from day one: **none of them is measured yet.**

| Constant | Component | Start value | How to tune it |
|----------|-----------|-------------|----------------|
| `IMU_FF_THRESHOLD` | `imu` | ~0.3 g | drop the board onto something soft |
| `IMU_FF_DURATION_MS` | `imu` | ~30 ms | a short bump must not trigger it |
| `IMU_SHOCK_THRESHOLD` | `imu` | ~3 g | log the maximum in normal starts and stops, add a margin |
| `SEG_FRONT_STOP_MM` | `seguridad` | ~500 mm | measure how far the drone (rover first) needs to stop |
| `SEG_INF_MIN_MM` | `seguridad` | ~200 mm | from take-off and landing tests |
| `DET_TIMEOUT_MS` | `deteccion` | 200 ms | DSP considered lost after this |
| `NAV_DEAD_X` / `NAV_DEAD_Y` | `navegacion` | to measure | dead zone around the centre (px) where the gate counts as centred |
| `NAV_LOST_MS` | `navegacion` | ~300 ms | keep the last order during short losses |
| `NAV_CROSS_MS` | `navegacion` | to measure | time to fly through the gate |

### Future work (not in the first version)

- `tof_front`: use the VL53L8CX detection thresholds, so the sensor itself raises INT only when
  a zone is closer than the limit (like the IMU INT2). Same speed, less work for the ESP32.
- `tof_front`: raise I2C_TOF to 1 MHz (the VL53L8CX supports it; check the pull-ups first).
  The 4x4 read would go from ~2 ms to under 1 ms.
- `tof_front`: hardware SYNC with each image of the DSP (pin SYNC_TOF_FRONT, IO14).
- Orders from the ESP32 to the DSP over UART1 TX (IO32), e.g. calibration.

## Components

Every component lives in `fw/lib/<name>/` (`<name>.h` + `<name>.cpp`) and follows the same pattern:

```cpp
#include <fw_errors.h>

int <name>_begin();            // call once in setup(). May wait (see Rules). Returns FW_OK or an
                               // error code.
int <name>_update();           // call on every loop(). Never waits. Returns FW_OK if there was
                               // nothing to do or the read worked, or an error code if it failed.
int <name>_get(<type> *out);   // copies the LAST VALID sample into *out and returns FW_OK.
                               // Before the first valid sample it returns FW_ERR_NOT_READY and
                               // leaves *out untouched. It never touches the hardware.
```

**One rule for every component:** data is read only through `<name>_get()`, and "no data yet"
is always `FW_ERR_NOT_READY`, never a special value (0 mm and 0 m are real readings).

The I2C buses are started once in `main.cpp` (see *Pin mapping*); a library never calls
`Wire.begin()` or `Wire1.begin()`.

| Component   | Device                | Bus            | Real sample rate    | Printed on serial |
|-------------|-----------------------|----------------|---------------------|-------------------|
| `imu`       | LSM6DSV16X            | I2C_SENS       | 120 Hz              | 1 Hz              |
| `bar`       | LPS28DFW              | I2C_SENS       | 25 Hz               | 1 Hz              |
| `tof_inf`   | VL53L1X               | I2C_SENS       | up to ~50 Hz        | 1 Hz              |
| `tof_front` | VL53L8CX (4x4 zones)  | I2C_TOF        | 60 Hz               | 1 Hz              |
| `temp`      | MCP9808               | I2C_SENS       | 1 Hz (polling)      | 1 Hz              |
| `camera`    | camera, through the DSP | DSP_SYNC pulse | one pulse per image (30 Hz, NTSC) | 1 Hz |

### imu: accelerometer + gyroscope (LSM6DSV16X)

```cpp
struct imu_data_t {
  float ax, ay, az;  // acceleration, m/s^2
  float gx, gy, gz;  // rotation rate, deg/s
};

int imu_begin();
int imu_update();
int imu_get(imu_data_t *out);  // copies the last valid sample; FW_ERR_NOT_READY if none yet
```

### bar: barometer (LPS28DFW)

```cpp
struct bar_data_t {
  float hpa;         // air pressure, hPa
  float altitude_m;  // altitude relative to the pressure read in bar_begin(), m
};

int bar_begin();
int bar_update();
int bar_get(bar_data_t *out);
```

### tof_inf: bottom distance sensor, distance to the ground (VL53L1X)

```cpp
int tof_inf_begin();
int tof_inf_update();
int tof_inf_get(uint16_t *mm);  // distance to the ground, mm (0 to 4000)
```

### tof_front: front distance sensor, obstacles ahead (VL53L8CX, 4x4 zones)

```cpp
struct tof_front_data_t {
  uint16_t min_mm;       // closest obstacle over the 16 zones, mm (0 to 4000); 4000 if all zones are clear
  uint16_t zone_mm[16];  // distance of each zone, mm, in the order given by the ST driver;
                         // 4000 = no target in that zone (path clear up to max range)
};

int tof_front_begin();   // may wait up to 5 s while the driver starts (see Rules)
int tof_front_update();
int tof_front_get(tof_front_data_t *out);
```

A zone is valid only with ST target status 5 or 9 (UM3109). Status 255 (no target) is reported as 4000.
The SATEL-VL53L8 board is powered at **5 V** through EXT_5V0; its signals are 3.3 V.

### temp: temperature sensor (MCP9808)

```cpp
int temp_begin();
int temp_update();
int temp_get(float *celsius);  // temperature, degC
```

### camera: images of the camera, seen through the DSP

The camera is wired to the DSP (TI LCDK C6748), **not** to the ESP32. The DSP sends one pulse on
`DSP_SYNC` at the start of every image. The ESP32 counts these pulses: the count is the image
number (`n_img`). With the proposed architecture it gives the time of each image, so the
ESP32 can match a gate detection with the sensor samples of the same moment.

```cpp
struct camera_data_t {
  uint32_t frames;        // DSP_SYNC pulses (images) since boot
  uint32_t last_sync_us;  // micros() of the last pulse
};

int camera_begin();
int camera_update();  // FW_ERR_TIMEOUT if no pulse arrived in the last 1 s
int camera_get(camera_data_t *out);
```

## Error codes

Defined once in `fw/lib/common/fw_errors.h`. No C++ exceptions.

| Code | Name               | Meaning                                                     |
|-----:|--------------------|-------------------------------------------------------------|
| 0    | `FW_OK`            | everything fine                                             |
| 1    | `FW_ERR_NOT_FOUND` | the device did not answer (wrong address, not connected)    |
| 2    | `FW_ERR_TIMEOUT`   | a read started, or a pulse was expected, and nothing came   |
| 3    | `FW_ERR_BAD_DATA`  | data out of range, wrong length or wrong checksum           |
| 4    | `FW_ERR_NOT_READY` | called before `begin()`, or there is no valid sample yet    |

## Pin mapping

Taken from the board we sent to fabrication (rev B, 19/11/2026): schematic and PCB give the same
pins. The pins of rev A (first routing) are **no longer valid**.
Pin numbers are written **only** in `fw/lib/common/board_pins.h`; libraries include it and never
hard-code a number. All signals are 3.3 V; no level shifters on our board. The only 5 V supply is
the SATEL-VL53L8 (EXT_5V0).

Buses, started in `main.cpp` before any `<name>_begin()`:

| Bus      | Arduino object | SDA  | SCL  | Speed   | Devices (7-bit address)                                     |
|----------|----------------|------|------|---------|-------------------------------------------------------------|
| I2C_SENS | `Wire`         | IO21 | IO22 | 400 kHz | VL53L1X 0x29, MCP9808 0x18, LPS28DFW 0x5C, LSM6DSV16X 0x6B   |
| I2C_TOF  | `Wire1`        | IO27 | IO26 | 400 kHz | VL53L8CX 0x29                                               |

The two ToF sensors share address 0x29 but sit on different buses, so there is no clash.

Other signals:

| Component | Signal          | ESP32 pin | Direction              |
|-----------|-----------------|-----------|------------------------|
| imu       | INT1_IMU        | IO19      | input (interrupt)      |
| imu       | INT2_IMU        | IO18      | input (interrupt, safety: free fall / shock; proposal) |
| bar       | INT_ALT         | IO17      | input (interrupt)      |
| tof_inf   | XSHUT_TOF_INF   | IO4       | output, LOW = off      |
| tof_inf   | INT_TOF_INF     | IO16      | input (pull-up on the SATEL board) |
| tof_front | LPN_TOF_FRONT   | IO13      | output                 |
| tof_front | PWR_EN_FRONT    | IO12      | output, LOW at boot (see below) |
| tof_front | INT_TOF_FRONT   | IO34      | input only, no internal pull-up (pull-up on the SATEL board) |
| tof_front | SYNC_TOF_FRONT  | IO14      | keep as INPUT until it is used (see below) |
| camera    | DSP_SYNC        | IO33      | input, pulse per image |
| (status)  | LED_ESTADO      | IO2       | output                 |

Boot (strapping) pins, handle with care:

- **IO12 (PWR_EN_FRONT)** is MTDI: if it is HIGH at boot, the ESP32 sets its flash to 1.8 V and
  does not start. The 100 kΩ pull-down of the SATEL board keeps it LOW. Never add a pull-up.
- **IO2 (LED_ESTADO)** must be LOW or floating to enter download mode; the LED to GND keeps it
  LOW. On the breadboard DOIT board, its blue LED is now the status LED.
- **IO14 (SYNC_TOF_FRONT)** outputs pulses during boot. Harmless, because the sensor is still off
  (PWR_EN LOW), but configure it as INPUT until the sync feature is used.

Reserved, nobody else uses them:

| Pins        | Use                                                                   |
|-------------|-----------------------------------------------------------------------|
| IO1 / IO3   | UART0: USB of the DevKit, contract serial output                      |
| IO32 / IO35 | UART1 TX (DSP_LINK_A) / RX (DSP_LINK_B, input only): DSP, **115200 baud** (same as the DSP code) |
| IO25 / IO39 | UART2 TX / RX (input only): flight controller, text line shared with group 1 (`fc_link`); baud rate to confirm with the company |

## Serial format

UART0 at 115200 baud, one line per message, fields separated by one space, floats with 2 decimals.

| Message | Format                          | When                                       |
|---------|---------------------------------|--------------------------------------------|
| Version | `[fw] name=g2fw version=<version>` | once, in `setup()`, just before the banner |
| Banner  | `FPF-LAB READY`                 | once, the **last** line of `setup()`       |
| Update  | `[<name>] key=value key=value`  | once per second per component (`millis()`), only when `<name>_get()` returns `FW_OK` |
| Error   | `[<name>] ERR code=<n>`         | when `begin()` or `update()` returns != 0, at most once per second per component |

While `<name>_get()` returns `FW_ERR_NOT_READY`, nothing is printed for that component.

**Camera without the DSP.** With no DSP connected (in class and in Wokwi) no `DSP_SYNC` pulse
arrives, so `camera_update()` returns `FW_ERR_TIMEOUT` and `[camera] ERR code=2` is printed once
per second. This is the **expected** output, not a bug, and the VnV scenarios must accept it.

One example line per component:

```text
[fw] name=g2fw version=1.0.2
FPF-LAB READY
[imu] ax=0.02 ay=-0.01 az=9.81 gx=0.10 gy=-0.20 gz=0.00
[bar] hpa=1013.25 alt_m=0.00
[tof_inf] mm=850
[tof_front] mm=1200
[temp] c=21.50
[camera] frames=25
[temp] ERR code=2
[camera] ERR code=2
```

## Rules

- **Non-blocking**: `<name>_update()` and the getters never wait. Use `millis()` instead of
  `delay()`.
- **One-time waits only in `<name>_begin()`**: it runs once, in `setup()`, so a wait there only
  delays boot (sensor boot time, a firmware upload...). Every `delay()` inside a
  `<name>_begin()` is marked on the same line with `// setup-only`, e.g.
  `delay(10);  // setup-only`. CI's `lint` job rejects any `delay(` in `fw/lib` without that mark.
- **`tof_front` start-up**: `tof_front_begin()` waits while the ST driver uploads its ~84 KB
  firmware to the VL53L8CX over I2C (`WaitMs()`). The ST driver comes in as an external
  library, not inside `fw/lib`. Before calling the ST init, `tof_front_begin()` checks for an
  ACK at 0x29 and returns `FW_ERR_NOT_FOUND` at once if there is none (the ST driver would retry
  forever). The whole start-up is bounded to 5 s, or it returns `FW_ERR_TIMEOUT`. Expected time
  ≈2 s at 400 kHz (measured in test 05); VnV waits up to 5 s for the banner.
- **Interrupts**: an interrupt routine is marked `IRAM_ATTR` and only saves `micros()` and sets
  a flag. Every variable it writes is `volatile`. The main code copies them with interrupts
  disabled (`portENTER_CRITICAL()` / `portEXIT_CRITICAL()`) when they are wider than 32 bits or
  when several of them must be read together. The I2C read happens later, in `<name>_update()`.
  Never use `Wire` inside an interrupt.
- **Bounded buffers**: fixed-size arrays only, always check the index. No `String` in `fw/lib`.
- **Validate input**: check length and range of every value read from a sensor before using it.
- **Own folder only**: each pair changes only `fw/lib/<name>/` and its own `setupX()`/`loopX()`
  slot in `fw/src/main.cpp`.
- **Same header for mock and real driver**: the `.h` never changes when the mock is replaced.

## Versions and releases

- **Version number** `MAJOR.MINOR.PATCH`. It is never written by hand: `fw/scripts/version.py`
  (a PlatformIO pre-script) reads it from git at build time and passes it to the code as the
  macro `FW_VERSION`:

  | Built from                           | `<version>` printed     |
  |--------------------------------------|-------------------------|
  | a release tag `v1.0.2`               | `1.0.2`                 |
  | 3 commits after `v1.0.2`             | `1.0.2-3-g<commit>`     |
  | with local changes not committed     | `...-dirty` at the end  |
  | before the first release             | `0.0.0-g<commit>`       |

- **Releases.** Every merge into `main` runs `.github/workflows/release.yml`: it takes the last
  tag, adds 1 to the patch (`v1.0.0` if there is none), builds the firmware on that tag and
  publishes the GitHub release with `g2fw-vX.Y.Z.bin` and `.elf` and the list of merged PRs.
- To start a new minor or major version (`v1.1.0`, `v2.0.0`), a teacher creates that tag by hand;
  the next merges continue from it.

## Not in this version

The components of *Planned components* (`deteccion`, `seguridad`, `navegacion`, `fc_link` and
the INT2 change of `imu`) come later, in their own issues, once the architecture proposal is
approved. They use the getters above, so the existing component APIs do not change.

The old plan of a binary frame from the ESP32 to the DSP (header `0xAA 0x55`, sensor data tagged
with `n_img`) and of MAVLink v2 messages from the ESP32 to the Pixhawk is replaced by the
proposal: the DSP only sends detections, and the ESP32 sends the text line shared with group 1,
which the company reads for the flight controller.
