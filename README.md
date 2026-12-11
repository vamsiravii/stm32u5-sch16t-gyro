# SCH16T-K01 gyroscope driver for STM32U5 (non-blocking, SPI)

A driver for the Murata **SCH16T-K01** 6-axis IMU (3-axis gyroscope + 3-axis accelerometer + temperature) on the **STM32U575**, using the STM32 HAL.

It works the same way as the non-blocking [RM3100 driver](https://github.com/vamsiravii/stm32u5-rm3100-magnetometer/tree/rm3100-nonblocking):

- Every function returns straight away.
- SPI transfers run on interrupts.
- `SCH16T_Process()` in your main loop takes care of the waits.
- Nothing calls `HAL_Delay` or a blocking SPI function.

The driver uses only SPI and GPIO, so it can share a project with the RM3100 and BMI088 code, which use I2C.

**Status:**

- Builds for the STM32U575 and passes 117 host tests against a simulated sensor.
- Links cleanly into both the RM3100 project and the BMI088 project.
- Not yet run on real hardware.

## Files

| File | What it is |
|---|---|
| `Core/Inc/sch16t.h`, `Core/Src/sch16t.c` | The driver |
| `Core/Src/sch16t_hal_callbacks.c` | Forwards `HAL_SPI_TxRxCpltCallback` / `HAL_SPI_ErrorCallback` to the driver |
| `Core/Inc/sch16t_test.h`, `Core/Src/sch16t_test.c` | Bring-up test that shows live values in CubeIDE's Live Expressions |
| `tests/` | Host tests: a simulated SCH16T and a fake HAL. Run `sh tests/run.sh`; no board needed |

## 1. Wiring

From the data sheet's pin table (section 3.10):

| SCH16T pin | Connect to |
|---|---|
| 19 MISO, 21 SCK, 23 MOSI | SPI MISO / SCK / MOSI |
| 22 CS | Any GPIO output (the driver toggles it) |
| 20 DRY_SYNC | Optional: a GPIO input. With it, reads wait for fresh data. If unused, leave it open (internal pull-down) |
| 6 EXTRESN | Optional: a GPIO output. With it, Init resets the chip with a pulse instead of a soft reset. If unused, leave it open (internal pull-up) or tie it to VDDIO |
| 3 TA9, 4 TA8 | GND (SPI address 0) |
| 5, 7 (reserved) | **GND** |
| 2 (N.C.) | Leave open |
| 8, 17 V3P3 | 3.0–3.6 V supply |
| 18 VDDIO | 1.7–3.6 V I/O supply (3.3 V to match the STM32) |
| 9, 12, 13, 16 GND; 1, 24 heatsink | GND |
| 10 VREGA2 + 11 VREGA | Join the two pins on the PCB, with the 2.5 V regulator's external capacitor |
| 14 VREGD2 + 15 VREGD | Join the two pins on the PCB, with the 1.5 V regulator's external capacitor |

For pins 10/11 and 14/15 the data sheet only says "External capacitor connection ... Connected in PCB". Take the capacitor values and the exact connection from the application circuit in the full data sheet; the short one doesn't include it.

## 2. CubeMX settings

- **SPIx:**
  - Mode: Full-Duplex Master.
  - Hardware NSS: Disable (CS is a GPIO).
  - Data size: **8 bits**, First bit: **MSB**.
  - CPOL: **Low**, CPHA: **1 Edge** (SPI mode 0).
  - Prescaler: whatever gives **≤ 10 MHz** SCK.
  - Master Keep IO State: **Enabled**, so SCK doesn't float between frames.
- **NVIC:** tick **SPIx global interrupt**. The driver needs it.
- **CS pin:** GPIO_Output, push-pull, initial level **High**.
- **DRY pin (optional):** GPIO_Input.
- **EXTRESN pin (optional):** GPIO_Output, initial level **High**.

`SCH16T_Init` checks the SPI mode, data size and bit order, and refuses to start (`SCH16T_ERR_SPI_CONFIG`) if they're wrong.

## 3. Add it to your project

Copy `sch16t.h`, `sch16t.c` and `sch16t_hal_callbacks.c` into `Core/Inc` and `Core/Src`. Add the `sch16t_test` files too if you want the bring-up test.

If your project already defines `HAL_SPI_TxRxCpltCallback` or `HAL_SPI_ErrorCallback` for another SPI device, don't copy `sch16t_hal_callbacks.c`. Instead, call the driver from your own callback and pass anything it doesn't claim on to your other driver:

```c
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (!SCH16T_SPI_TxRxCpltCallback(hspi)) {
        /* not the SCH16T: pass to the other SPI driver */
    }
}
```

## 4. Quick start: bring-up test

```c
#include "sch16t_test.h"

/* after MX_SPI1_Init(): */
SCH16T_Test_Start(&hspi1, GYRO_CS_GPIO_Port, GYRO_CS_Pin, NULL, 0);   /* or the DRY port/pin */

while (1) {
    SCH16T_Test_Process();   /* returns at once */
    /* other work */
}
```

What it does:

1. Starts the sensor (about 0.8 s).
2. Reads it every 10 ms with a 30 Hz filter.
3. Averages the first second. **Keep the board still during that second.**

Open **Window → Show View → Live Expressions** and add these:

- `sch16t_test_status`:
  - `INIT...`, then `RUNNING - keep still` while it averages.
  - `PASS (running)`, `CHECK: gyro offset` or `CHECK: accel not 1 g` once the check is done.
  - `INIT FAIL e=NN r=0xRR`: `e` is an `SCH16T_Error` number (table below) and `r` is the register involved. `INIT REFUSED ...` means a wrong setting or SPI configuration; that one isn't retried.
- `sch16t_gyro_dps`, `sch16t_acc_mps2`, `sch16t_temp_c`: live values.
- `sch16t_gyro_bias_dps`, `sch16t_g_mps2`: results of the stationary check.
- `sch16t_samples`, `sch16t_errors`, `sch16t_restarts`, `sch16t_comp_id`, `sch16t_asic_id`.

If Init fails, the test tries again every second. Ten failed reads in a row restart Init.

## 5. Using the driver

```c
#include "sch16t.h"

static SCH16T_HandleTypeDef gyro = {
    .hspi       = &hspi1,
    .csPort     = GYRO_CS_GPIO_Port, .csPin  = GYRO_CS_Pin,
    .dryPort    = GYRO_DRY_GPIO_Port, .dryPin = GYRO_DRY_Pin,   /* or NULL, 0 */
    .resetPort  = NULL,                                         /* soft reset */
    .gyroFilter = SCH16T_FILTER_30HZ,
    .accFilter  = SCH16T_FILTER_30HZ,
    .decimation = SCH16T_DEC_738HZ,
};   /* static: the driver keeps a pointer to it */

/* once, after MX_SPI1_Init() */
SCH16T_Init(&gyro);                       /* about 760 ms, in the background */

uint32_t last = 0;
while (1) {
    SCH16T_Process(&gyro);                /* every loop pass */

    if (SCH16T_IsReady(&gyro) && !SCH16T_IsBusy(&gyro) && HAL_GetTick() - last >= 10) {
        last = HAL_GetTick();
        SCH16T_StartRead(&gyro, 5);       /* 8 frames, ~50 us of SPI */
    }

    SCH16T_Data d;
    if (SCH16T_GetData(&gyro, &d)) {      /* true once per new sample */
        float wx = SCH16T_RateToDps(d.rate[0]);   /* deg/s */
        float az = SCH16T_AccToMps2(d.acc[2]);    /* m/s^2 */
        float t  = SCH16T_TempToDegC(d.temp);     /* degC */
        /* d.saturated: the sensor flagged an output as saturated */
    }

    /* other drivers: RM3100_Process(&mag); ... */
}
```

Check `SCH16T_GetResult()` once `SCH16T_IsBusy()` goes false. On a failure, `SCH16T_GetError(&gyro, &reg)` tells you why and which register was involved. If reads keep failing, call `SCH16T_Init` again: it resets the chip and starts over.

### Functions

| Function | What it does |
|---|---|
| `SCH16T_Init` | Start-up: power-up wait, reset, read IDs, write settings, enable, clear status, End Of Initialization, then check status and read the settings back |
| `SCH16T_StartRead(dev, timeoutMs)` | Read gyro X/Y/Z, accel X/Y/Z and temperature. With DRY wired, waits up to `timeoutMs` for new data first |
| `SCH16T_ReadStatus` | Read the 10 status registers (`SCH16T_GetStatus`); 0xFFFF means all good |
| `SCH16T_Process` | Call every loop pass; never waits |
| `SCH16T_IsBusy`, `SCH16T_GetResult`, `SCH16T_GetError` | Progress and outcome of the last operation |
| `SCH16T_IsReady` | Init succeeded |
| `SCH16T_DataReady`, `SCH16T_GetData` | New measurement waiting / collect it |
| `SCH16T_GetCompId`, `SCH16T_GetAsicId` | IDs read during Init (K01: 0x23 / 0x21 in PX4's experience) |
| `SCH16T_RateToDps`, `SCH16T_AccToMps2`, `SCH16T_TempToDegC` | Unit conversions |
| `SCH16T_DeInit` | Make the driver forget the handle |

### Settings

| Field | Values | Default (0) |
|---|---|---|
| `gyroFilter`, `accFilter` | `SCH16T_FILTER_13HZ`, `30HZ`, `68HZ`, `235HZ`, `280HZ`, `370HZ`, `BYPASS` | 68 Hz |
| `decimation` | `SCH16T_DEC_738HZ`, `1475HZ`, `2950HZ`, `5900HZ`, `11800HZ` (output rate of the values read) | 11.8 kHz |

The measurement range is fixed at the defaults, ±300 °/s and ±80 m/s². That gives 1600 LSB per °/s, 3200 LSB per m/s² and 100 LSB per °C (data sheet tables 4, 6 and 8).

The temperature is the chip's own and only accurate to ±15 °C (data sheet table 8). It's fine for spotting trends, but not as a precise temperature sensor.

### Error codes (`SCH16T_GetError`)

| Code | Meaning | Usual cause |
|---|---|---|
| 1 `PARAM` | Bad handle or setting | Missing `hspi`/`csPort`, filter code 6, decimation above 4, more than 4 sensors |
| 2 `SPI_CONFIG` | SPI not master / mode 0 / 8-bit / MSB first | CubeMX settings |
| 3 `NOT_READY` | Read before a successful Init | |
| 4 `SPI` | HAL refused the transfer or reported an error | SPI not initialised |
| 5 `NO_RESPONSE` | MISO all 0s or all 1s | Wiring, power, CS pin, TA8/TA9 not grounded |
| 6 `CRC` | Response failed its CRC | Noise, SCK too fast, long wires |
| 7 `COMMAND` | The sensor rejected the request | Should not happen; report it |
| 8 `FRAME` | Response was for a different register | See notes below |
| 9 `SENSOR` | Sensor flagged an error in a data response | Run `SCH16T_Init` again |
| 10 `INIT_STATUS` | A status register was not 0xFFFF after start-up | Check `r` = register, supply, mechanical shock |
| 11 `READBACK` | A setting didn't read back as written | |
| 12 `TIMEOUT` | Transfer, DRY or operation timed out | SPI interrupt not enabled; DRY not wired as configured |

After a `TIMEOUT` from a frame that never completed, re-initialise the SPI (`HAL_SPI_DeInit` + `HAL_SPI_Init`) before the next operation.

## 6. Using it with the RM3100 and BMI088 code

- **Callbacks:** this driver forwards the **SPI** callbacks. The RM3100 and BMI088 code use the **I2C** callbacks, so nothing clashes. Both combined builds were linked and checked: the HAL's SPI callback lands in this driver, and the I2C callbacks are untouched.
- **Main loop:** call `SCH16T_Process(&gyro)` next to `RM3100_Process(&mag)`. Neither waits, so their order doesn't matter.
- **Globals:** every bring-up test global starts with `sch16t_`. They don't collide with the RM3100 test's `test_status`, `single`, `cont` and `cmp`.
- **Interrupt time:** each frame's completion interrupt checks the response and starts the next frame. That takes a few microseconds, including a 1 µs CS-high gap the sensor needs between frames. Give the SPI interrupt the same or lower priority than the I2C interrupts if timing there is tighter.

## 7. How it works

- **Frames:** the SCH16T uses SafeSPI 48-bit frames with a CRC-8 on every frame. It answers each request during the *next* frame. The driver tracks what each frame asked for and checks every answer's CRC, its command-error bit and, for sensor data, the register echo and status bits.
- **Saturation:** reported in `SCH16T_Data.saturated`, not as an error.
- **Start-up sequence:** wait 250 ms → reset → 250 ms → read IDs → write filter/decimation (and DRY enable) → `EN_SENSOR` → 250 ms → read status to clear flags → `EOI` → 5 ms → read status twice (must all be 0xFFFF) → read settings back. This is the order in the data sheet and in the PX4 driver. It takes about 760 ms. With EXTRESN wired, the reset pulse replaces the first wait, so it takes about 510 ms.
- **One operation at a time per handle.** Several sensors can share one SPI bus with separate CS pins (up to `SCH16T_MAX_DEVICES` = 4). A frame that finds the SPI busy with another device waits and is retried by `SCH16T_Process`, with its CS kept high.

## 8. Notes and assumptions

- **Data sheet:** written from the short data sheet (rev. 6) and the public full data sheet (rev. 2).
  - The CRC and the request frame layout match the data sheet's example frames exactly; the tests check this.
  - The start-up order and status checks follow PX4's SCH16T driver (BSD-3-Clause), which runs on SCH16T-K01 boards.
- **Register echo:** its position in responses (bits 44:37) is read off the data sheet's example frames, and the driver only checks it on sensor-data reads. If a working sensor fails every read with `SCH16T_ERR_FRAME`, compile with `-DSCH16T_CHECK_ADDR_ECHO=0`.
- **Temperature:** sits in the top 16 bits of the 20-bit field, as in PX4.
- **Range:** other ranges (±125, ±62.5 °/s) aren't offered. The short data sheet doesn't give their sensitivities, and I couldn't confirm them.
- **Not yet tested on the board.** The first things to check there are that Init succeeds, the IDs, and that `sch16t_g_mps2` is about 9.8.

## 9. Tests

```sh
sh tests/run.sh
```

This compiles the real driver, callbacks and bring-up test against a simulated SCH16T. The simulator implements the data-sheet framing, CRC, low-power start-up, EOI lock, status flags, and the DRY and reset pins, plus injected faults. The tests cover:

- Start-up timing.
- The exact `EN_SENSOR` and `EOI` frames.
- Settings and read-back.
- Values and conversions.
- CRC, echo, sensor-error and saturation faults.
- Missing sensor.
- Stuck and busy SPI.
- Two sensors on one bus.
- The DRY and EXTRESN pins.
- The bring-up test itself.

They also check that no blocking HAL call is ever made.

## References

- Murata, *SCH16T-K01 data sheet*, doc. 11624 (short version rev. 6; full version rev. 2, January 2024)
- [PX4 SCH16T driver](https://github.com/PX4/PX4-Autopilot/tree/main/src/drivers/imu/murata/sch16t) (BSD-3-Clause)
