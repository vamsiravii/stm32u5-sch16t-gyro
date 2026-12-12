# SCH16T-K01 gyroscope driver for STM32U5 (non-blocking, SPI)

A driver for the Murata **SCH16T-K01** 6-axis IMU (3-axis gyroscope + 3-axis accelerometer + temperature) on the **STM32U575**, using the STM32 HAL.

**100 readings per second, all from interrupts (timer mode, recommended):**

- A 100 Hz timer interrupt (e.g. TIM6) calls `SCH16T_TimerTick()`, which starts one read.
- SPI interrupts finish the read, and your callback receives the sample.
- Start-up, retries and recovery also run from the tick. The main loop does nothing, and nothing polls.

There is also a manual mode, the same as the non-blocking [RM3100 driver](https://github.com/vamsiravii/stm32u5-rm3100-magnetometer/tree/rm3100-nonblocking): you start each read yourself and call `SCH16T_Process()` from the main loop. Neither mode ever calls `HAL_Delay` or a blocking SPI function.

The driver uses only SPI and GPIO, so it can share a project with the RM3100 and BMI088 code, which use I2C.

**Status:**

- Builds for the STM32U575 and passes 136 host tests against a simulated sensor, including exactly 100 readings in every second of timer mode.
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
- **Timer (timer mode):** a basic timer such as **TIM6** at 100 Hz. The rate is timer clock ÷ ((Prescaler + 1) × (Period + 1)). With the 4 MHz MSI clock your projects use, that's **Prescaler 3999, Period 9**, as the BMI088 project already has. Tick **TIM6 global interrupt** in NVIC.
- **Same priority:** give the timer, SPI (and the I2C) interrupts **the same NVIC priority** (CubeMX's default, 0). Then they never interrupt each other.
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

## 4. Quick start: bring-up test (100 Hz, interrupts only)

```c
#include "sch16t_test.h"

/* after MX_SPI1_Init() and MX_TIM6_Init(): */
SCH16T_Test_Start(&hspi1, GYRO_CS_GPIO_Port, GYRO_CS_Pin, NULL, 0);   /* DRY not needed */
HAL_TIM_Base_Start_IT(&htim6);                                        /* 100 Hz */

/* in main.c (USER CODE section) */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
        SCH16T_Test_TimerTick();
}

while (1) {
    /* nothing needed here for the gyro */
}
```

What it does:

1. The first tick starts the sensor (about 0.8 s).
2. Each tick reads it once, with a 13 Hz filter. That's 100 readings per second.
3. It averages the first second. **Keep the board still during that second.**

Open **Window → Show View → Live Expressions** and add these:

- `sch16t_test_status`:
  - `INIT...`, then `RUNNING - keep still` while it averages.
  - `PASS (running)`, `CHECK: gyro offset` or `CHECK: accel not 1 g` once the check is done.
  - `INIT FAIL e=NN r=0xRR`: `e` is an `SCH16T_Error` number (table below) and `r` is the register involved. It retries every second.
  - `INIT REFUSED ...`: a wrong setting or SPI configuration; that one isn't retried.
- `sch16t_rate_hz`: readings in the last whole second. It **should show 100**.
- `sch16t_gyro_dps`, `sch16t_acc_mps2`, `sch16t_temp_c`: live values.
- `sch16t_gyro_bias_dps`, `sch16t_g_mps2`: results of the stationary check.
- `sch16t_samples`, `sch16t_errors`, `sch16t_overruns`, `sch16t_restarts`, `sch16t_comp_id`, `sch16t_asic_id`.

Ten failed reads in a row make the driver run Init again by itself.

## 5. Using the driver

### Timer mode: 100 readings per second (recommended)

```c
#include "sch16t.h"

static void gyro_data(SCH16T_HandleTypeDef *dev);     /* runs in the SPI interrupt */

static SCH16T_HandleTypeDef gyro = {
    .hspi         = &hspi1,
    .csPort       = GYRO_CS_GPIO_Port, .csPin = GYRO_CS_Pin,
    .dryPort      = NULL,                             /* not needed in timer mode */
    .resetPort    = NULL,                             /* soft reset */
    .gyroFilter   = SCH16T_FILTER_13HZ,               /* see "Filter for 100 Hz" */
    .accFilter    = SCH16T_FILTER_13HZ,
    .decimation   = SCH16T_DEC_738HZ,
    .dataCallback = gyro_data,
};   /* static: the driver keeps a pointer to it */

/* once, after MX_SPI1_Init() and MX_TIM6_Init() */
SCH16T_StartPeriodic(&gyro);             /* Init starts on the first tick */
HAL_TIM_Base_Start_IT(&htim6);           /* 100 Hz */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
        SCH16T_TimerTick(&gyro);         /* one read per tick */
}

static void gyro_data(SCH16T_HandleTypeDef *dev)      /* 100 times a second */
{
    SCH16T_Data d;
    if (SCH16T_GetData(dev, &d)) {
        float wx = SCH16T_RateToDps(d.rate[0]);       /* deg/s */
        float az = SCH16T_AccToMps2(d.acc[2]);        /* m/s^2 */
        float t  = SCH16T_TempToDegC(d.temp);         /* degC */
        /* d.tick: HAL tick of the reading; d.saturated: an output saturated.
           Keep this short (interrupt context): copy the values out, or set a flag. */
    }
}
```

The readings come exactly once per timer tick, so the timer sets the rate. Failed reads are counted (`SCH16T_GetStats`); ten in a row restart the sensor, and a failed start-up is retried every second.

**Why a timer, not the sensor's own rate?** The SCH16T can't output 100 Hz: its slowest decimated output is 23.6 kHz ÷ 32 ≈ 738 Hz (data sheet table 2). So it runs at 738 Hz with a low-pass filter, and the timer takes one filtered sample every 10 ms.

**Filter for 100 Hz:** sampling at 100 Hz, anything above 50 Hz that gets through the filter shows up as false low-frequency signal (aliasing). The data sheet's filters (table 9) give two sensible choices:

| Filter | Type | Delay (group delay) | Use when |
|---|---|---|---|
| `SCH16T_FILTER_13HZ` | 3rd-order Butterworth, 13 Hz | ~32 ms | Best rejection above 50 Hz; Murata's own bias-stability figure uses it |
| `SCH16T_FILTER_30HZ` | 4th-order Butterworth, 30 Hz | ~14 ms | You need less delay or more bandwidth |

Avoid 68 Hz and above at 100 Hz sampling.

### Manual mode

Start each operation yourself and call `SCH16T_Process()` from the main loop:

```c
SCH16T_Init(&gyro);                       /* about 760 ms, in the background */
while (1) {
    SCH16T_Process(&gyro);                /* every loop pass */
    if (SCH16T_IsReady(&gyro) && !SCH16T_IsBusy(&gyro) && it_is_time_to_read)
        SCH16T_StartRead(&gyro, 5);       /* waits for DRY first if wired */
    SCH16T_Data d;
    if (SCH16T_GetData(&gyro, &d)) { /* ... */ }
}
```

Check `SCH16T_GetResult()` once `SCH16T_IsBusy()` goes false. On a failure, `SCH16T_GetError(&gyro, &reg)` tells you why and which register was involved; calling `SCH16T_Init` again resets the chip and starts over. (Manual mode with DRY wired checks the pin from `SCH16T_Process`, which is polling; timer mode never does.)

### Functions

| Function | What it does |
|---|---|
| `SCH16T_StartPeriodic` | Timer mode on; Init starts on the next tick |
| `SCH16T_TimerTick` | Call from the timer interrupt: one read per tick, plus start-up and recovery |
| `SCH16T_StopPeriodic` | Timer mode off |
| `SCH16T_GetStats` | Timer-mode counters: samples, read errors, overruns, restarts |
| `.dataCallback` (handle field) | Your function, called from the SPI interrupt when a reading is ready |
| `SCH16T_Init` | Start-up: power-up wait, reset, read IDs, write settings, enable, clear status, End Of Initialization, then check status and read the settings back |
| `SCH16T_StartRead(dev, timeoutMs)` | Read gyro X/Y/Z, accel X/Y/Z and temperature. With DRY wired, waits up to `timeoutMs` for new data first |
| `SCH16T_ReadStatus` | Read the 10 status registers (`SCH16T_GetStatus`); 0xFFFF means all good |
| `SCH16T_Process` | Manual mode: call every loop pass; never waits |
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
| `decimation` | `SCH16T_DEC_738HZ`, `1475HZ`, `2950HZ`, `5900HZ`, `11800HZ` (sensor's internal output rate; use 738 Hz in timer mode) | 11.8 kHz |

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
- **Same TIM6:** the BMI088 project already has TIM6 at 100 Hz starting each BMI088 read. Add `SCH16T_TimerTick(&gyro);` to its `HAL_TIM_PeriodElapsedCallback` and both sensors are read on the same tick, the BMI088 over I2C and the SCH16T over SPI. Keep TIM6, I2C2 and the SPI at the same priority (all 0). That project's comment already requires it for TIM6 and I2C2; the SPI joins them.
- **Manual mode:** call `SCH16T_Process(&gyro)` next to `RM3100_Process(&mag)`. Neither waits, so their order doesn't matter.
- **Globals:** every bring-up test global starts with `sch16t_`. They don't collide with the RM3100 test's `test_status`, `single`, `cont` and `cmp`.
- **Interrupt time:** a read is 8 SPI frames. Each frame's completion interrupt checks the response (table CRC) and starts the next frame, including a 1 µs CS-high gap the sensor needs between frames. Your projects run the CPU at 4 MHz (MSI), so at 100 Hz this is a noticeable but small share of CPU time. I haven't measured it on the board; a faster system clock shrinks it.

## 7. How it works

- **Frames:** the SCH16T uses SafeSPI 48-bit frames with a CRC-8 on every frame. It answers each request during the *next* frame. The driver tracks what each frame asked for and checks every answer's CRC, its command-error bit and, for sensor data, the register echo and status bits.
- **Saturation:** reported in `SCH16T_Data.saturated`, not as an error.
- **Start-up sequence:** wait 250 ms → reset → 250 ms → read IDs → write filter/decimation (and DRY enable) → `EN_SENSOR` → 250 ms → read status to clear flags → `EOI` → 5 ms → read status twice (must all be 0xFFFF) → read settings back. This is the order in the data sheet and in the PX4 driver. It takes about 760 ms. With EXTRESN wired, the reset pulse replaces the first wait, so it takes about 510 ms. In timer mode the waits are checked once per tick, which adds a few tens of milliseconds.
- **One operation at a time per handle.** Several sensors can share one SPI bus with separate CS pins (up to `SCH16T_MAX_DEVICES` = 4). A frame that finds the SPI busy with another device keeps its CS high and is retried by the next timer tick (timer mode) or `SCH16T_Process` (manual mode). In timer mode a busy SPI can therefore delay a reading by one tick; give the gyro its own SPI if every reading counts.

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
- Timer mode:
  - exactly 100 readings in each second of a 10 s run, from a simulated 100 Hz TIM6;
  - the callback runs once per reading, with nothing in the main loop and no GPIO polling;
  - occasional bad reads don't restart the sensor, but losing it does;
  - a failed start-up is retried each second;
  - it recovers to 100 Hz when the sensor comes back;
  - the SPI being briefly busy is handled.
- The bring-up test itself (`sch16t_rate_hz` = 100).

They also check that no blocking HAL call is ever made.

## References

- Murata, *SCH16T-K01 data sheet*, doc. 11624 (short version rev. 6; full version rev. 2, January 2024)
- [PX4 SCH16T driver](https://github.com/PX4/PX4-Autopilot/tree/main/src/drivers/imu/murata/sch16t) (BSD-3-Clause)
