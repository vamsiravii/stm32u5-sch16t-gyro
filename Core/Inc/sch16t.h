/**
 * @file    sch16t.h
 * @brief   Murata SCH16T-K01 gyroscope + accelerometer driver for the STM32U5
 *          HAL — non-blocking, SPI (SafeSPI v2.0, 48-bit frames).
 *
 * Two ways to run it, neither of which waits:
 *   Timer mode (recommended): call SCH16T_TimerTick() from a timer
 *   interrupt, e.g. TIM6 at 100 Hz. Each tick starts one read, the SPI
 *   interrupts finish it and dataCallback hands over the sample. Start-up
 *   and recovery also run from the tick. The main loop does nothing.
 *   Manual mode: start operations yourself and call SCH16T_Process() from
 *   the main loop, as with the non-blocking RM3100 driver.
 * No function here calls HAL_Delay or a blocking SPI transfer.
 *
 * It uses only SPI and GPIO, and defines no I2C or EXTI callbacks, so it can
 * sit in the same project as the RM3100 and BMI088 drivers (I2C).
 *
 * Sources
 *   - Murata SCH16T data sheet, doc. 11624 (short version rev. 6, full
 *     version rev. 2): registers, frame format, CRC, timing.
 *   - PX4 SCH16T driver (BSD-3-Clause): start-up order and status checks,
 *     which run on SCH16T-K01 hardware.
 */

#ifndef SCH16T_H
#define SCH16T_H

#include "stm32u5xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* -----------------------------------------------------------------------
 * Register addresses (data sheet section 7)
 * ----------------------------------------------------------------------- */
/* Sensor data, 20-bit 2's complement (TEMP: 16-bit).
 * x1 = interpolated outputs, x2 = decimated outputs (rate set by
 * SCH16T_DEC_xxx), ACC_x3 = auxiliary accelerometer channel. */
#define SCH16T_REG_RATE_X1      0x01
#define SCH16T_REG_RATE_Y1      0x02
#define SCH16T_REG_RATE_Z1      0x03
#define SCH16T_REG_ACC_X1       0x04
#define SCH16T_REG_ACC_Y1       0x05
#define SCH16T_REG_ACC_Z1       0x06
#define SCH16T_REG_ACC_X3       0x07
#define SCH16T_REG_ACC_Y3       0x08
#define SCH16T_REG_ACC_Z3       0x09
#define SCH16T_REG_RATE_X2      0x0A
#define SCH16T_REG_RATE_Y2      0x0B
#define SCH16T_REG_RATE_Z2      0x0C
#define SCH16T_REG_ACC_X2       0x0D
#define SCH16T_REG_ACC_Y2       0x0E
#define SCH16T_REG_ACC_Z2       0x0F
#define SCH16T_REG_TEMP         0x10

/* Counters and status (16-bit). Every defined status bit is 1 in normal
 * operation, so a healthy sensor reads 0xFFFF from STAT_SUM..STAT_ACC_Z.
 * Reading a status register clears its latched flags. */
#define SCH16T_REG_RATE_DCNT    0x11
#define SCH16T_REG_ACC_DCNT     0x12
#define SCH16T_REG_FREQ_CNTR    0x13
#define SCH16T_REG_STAT_SUM     0x14
#define SCH16T_REG_STAT_SUM_SAT 0x15
#define SCH16T_REG_STAT_COM     0x16
#define SCH16T_REG_STAT_RATE_COM 0x17
#define SCH16T_REG_STAT_RATE_X  0x18
#define SCH16T_REG_STAT_RATE_Y  0x19
#define SCH16T_REG_STAT_RATE_Z  0x1A
#define SCH16T_REG_STAT_ACC_X   0x1B
#define SCH16T_REG_STAT_ACC_Y   0x1C
#define SCH16T_REG_STAT_ACC_Z   0x1D

/* Control (read/write until End Of Initialization locks them) */
#define SCH16T_REG_CTRL_FILT_RATE  0x25
#define SCH16T_REG_CTRL_FILT_ACC12 0x26
#define SCH16T_REG_CTRL_FILT_ACC3  0x27
#define SCH16T_REG_CTRL_RATE       0x28
#define SCH16T_REG_CTRL_ACC12      0x29
#define SCH16T_REG_CTRL_ACC3       0x2A
#define SCH16T_REG_CTRL_USER_IF    0x33
#define SCH16T_REG_CTRL_ST         0x34
#define SCH16T_REG_CTRL_MODE       0x35
#define SCH16T_REG_CTRL_RESET      0x36

/* Identification (read-only) */
#define SCH16T_REG_ASIC_ID      0x3B
#define SCH16T_REG_COMP_ID      0x3C
#define SCH16T_REG_SN_ID1       0x3D
#define SCH16T_REG_SN_ID2       0x3E
#define SCH16T_REG_SN_ID3       0x3F

#define SCH16T_NUM_REGS         0x40

/* Register values */
#define SCH16T_MODE_EN_SENSOR   0x0001U   /* CTRL_MODE bit 0: start measuring  */
#define SCH16T_MODE_EOI         0x0002U   /* CTRL_MODE bit 1: lock settings    */
#define SCH16T_USER_IF_DRY_EN   0x0020U   /* CTRL_USER_IF bit 5: drive DRY pin */
#define SCH16T_SOFT_RESET       0x000AU   /* CTRL_RESET: 1010b resets the chip */
#define SCH16T_DYN_RATE_300DPS  1U        /* CTRL_RATE range code: +/-300 deg/s */
#define SCH16T_DYN_ACC_80MPS2   1U        /* CTRL_ACC12 range code: +/-80 m/s^2 */
#define SCH16T_DYN_ACC3_DEFAULT 0U        /* CTRL_ACC3: +/-80 m/s^2, +/-260 headroom */

/* -----------------------------------------------------------------------
 * Settings
 * ----------------------------------------------------------------------- */
/* Low-pass filter, same for X, Y and Z (CTRL_FILT_RATE / CTRL_FILT_ACCx).
 * -3 dB cut-off of the gyro filter; the accelerometer is similar. */
#define SCH16T_FILTER_68HZ      0U   /* chip default */
#define SCH16T_FILTER_30HZ      1U
#define SCH16T_FILTER_13HZ      2U
#define SCH16T_FILTER_280HZ     3U
#define SCH16T_FILTER_370HZ     4U
#define SCH16T_FILTER_235HZ     5U
#define SCH16T_FILTER_BYPASS    7U   /* full MEMS bandwidth: needs fast reading */

/* Output rate of the decimated outputs the driver reads (RATE_x2, ACC_x2),
 * from the 23.6 kHz gyro primary frequency. It sets how often the DRY pin
 * pulses; the filter sets the bandwidth. */
#define SCH16T_DEC_11800HZ      0U   /* chip default */
#define SCH16T_DEC_5900HZ       1U
#define SCH16T_DEC_2950HZ       2U
#define SCH16T_DEC_1475HZ       3U
#define SCH16T_DEC_738HZ        4U

/* Measurement range is fixed at the defaults: +/-300 deg/s and +/-80 m/s^2.
 * The sensitivities below are for those ranges with 20-bit outputs (data
 * sheet tables 4 and 6). */
#define SCH16T_RATE_LSB_PER_DPS   1600.0f
#define SCH16T_ACC_LSB_PER_MPS2   3200.0f
#define SCH16T_TEMP_LSB_PER_DEGC  100.0f

/* -----------------------------------------------------------------------
 * Timing
 * ----------------------------------------------------------------------- */
#define SCH16T_POWERUP_MS        250  /* turn-on time after the supplies are good */
#define SCH16T_RESET_MS          2    /* no SPI after a soft reset; also the
                                         EXTRESN low pulse                    */
#define SCH16T_RESET_WAIT_MS     250  /* start-up after a reset               */
#define SCH16T_ENABLE_WAIT_MS    250  /* start-up after EN_SENSOR             */
#define SCH16T_EOI_WAIT_MS       5    /* settle after End Of Initialization   */
#define SCH16T_INIT_TIMEOUT_MS   2000 /* limit for the whole start-up (~760 ms) */
#define SCH16T_OP_TIMEOUT_MS     50   /* limit for a status read              */
#define SCH16T_XFER_TIMEOUT_MS   10   /* one 48-bit frame takes ~5 us; longer
                                         means the SPI is stuck               */
#define SCH16T_CS_GAP_US         1    /* CS high time between frames (data
                                         sheet: 750 ns after a write)         */

/* Timer mode */
#define SCH16T_TICK_READ_TIMEOUT_MS  5U   /* one read: ~50 us at 10 MHz      */
#define SCH16T_TICK_MAX_FAILS        10U  /* failed reads in a row before the
                                             driver runs Init again (as PX4) */
#define SCH16T_TICK_INIT_RETRY_MS    1000U /* wait before retrying a failed Init */

/* Check that each sensor-data response is for the register that was asked
 * for (catches a lost frame). The echo position comes from the data sheet's
 * example frames; set to 0 if StartRead fails with SCH16T_ERR_FRAME on a
 * sensor that otherwise works. */
#ifndef SCH16T_CHECK_ADDR_ECHO
#define SCH16T_CHECK_ADDR_ECHO   1
#endif

/* Most SCH16T handles the driver can track at once. */
#define SCH16T_MAX_DEVICES       4

/* -----------------------------------------------------------------------
 * Return codes
 * ----------------------------------------------------------------------- */
typedef enum {
    SCH16T_OK      =  0,
    SCH16T_ERROR   = -1,
    SCH16T_TIMEOUT = -2,
    SCH16T_BUSY    = -3,   /* an operation is still running */
} SCH16T_Status;

/* Why the last operation failed (SCH16T_GetError). */
typedef enum {
    SCH16T_ERR_NONE = 0,
    SCH16T_ERR_PARAM,        /* bad handle or setting                         */
    SCH16T_ERR_SPI_CONFIG,   /* SPI is not master, mode 0, 8-bit, MSB first   */
    SCH16T_ERR_NOT_READY,    /* read started before a successful Init         */
    SCH16T_ERR_SPI,          /* HAL refused the transfer or reported an error */
    SCH16T_ERR_NO_RESPONSE,  /* MISO all 0s or all 1s: sensor not answering   */
    SCH16T_ERR_CRC,          /* response failed its CRC                       */
    SCH16T_ERR_COMMAND,      /* sensor rejected the request (CE bit)          */
    SCH16T_ERR_FRAME,        /* response was for a different register         */
    SCH16T_ERR_SENSOR,       /* sensor flagged an error in a data response    */
    SCH16T_ERR_INIT_STATUS,  /* a status register was not 0xFFFF after start-up */
    SCH16T_ERR_READBACK,     /* a setting did not read back as written        */
    SCH16T_ERR_TIMEOUT,      /* transfer, data-ready or operation timed out   */
} SCH16T_Error;

/* -----------------------------------------------------------------------
 * Results
 * ----------------------------------------------------------------------- */
typedef struct {
    int32_t  rate[3];    /* gyro X, Y, Z: SCH16T_RATE_LSB_PER_DPS per deg/s   */
    int32_t  acc[3];     /* accel X, Y, Z: SCH16T_ACC_LSB_PER_MPS2 per m/s^2  */
    int16_t  temp;       /* SCH16T_TEMP_LSB_PER_DEGC per degC                 */
    bool     saturated;  /* the sensor flagged an output as saturated         */
    uint32_t tick;       /* HAL tick when the read finished                   */
} SCH16T_Data;

/* Timer-mode counters (SCH16T_GetStats). */
typedef struct {
    uint32_t samples;     /* reads completed since StartPeriodic            */
    uint32_t readErrors;  /* reads that failed                              */
    uint32_t overruns;    /* ticks that found the previous read still busy  */
    uint32_t restarts;    /* Init runs started by the tick (first one too)  */
} SCH16T_Stats;

/* Status registers, as read by SCH16T_ReadStatus (0xFFFF = all good). */
typedef struct {
    uint16_t sum;        /* STAT_SUM      */
    uint16_t sumSat;     /* STAT_SUM_SAT  */
    uint16_t com;        /* STAT_COM      */
    uint16_t rateCom;    /* STAT_RATE_COM */
    uint16_t rate[3];    /* STAT_RATE_X/Y/Z */
    uint16_t acc[3];     /* STAT_ACC_X/Y/Z  */
} SCH16T_StatusRegs;

struct SCH16T_Item;     /* internal */

/* -----------------------------------------------------------------------
 * Driver handle
 * Fill in the user fields before calling any API function. The rest
 * belongs to the driver: declare the handle static or initialise it with
 * = {0} so it starts cleared.
 * The driver remembers the handle (so the SPI callbacks can find it) from
 * its first operation until SCH16T_DeInit(): use a static or global
 * handle, not a local variable.
 * ----------------------------------------------------------------------- */
typedef struct SCH16T_Handle {
    SPI_HandleTypeDef  *hspi;       /* master, mode 0, 8-bit, MSB first,
                                       SCK <= 10 MHz, SPI interrupt enabled */
    GPIO_TypeDef       *csPort;     /* chip select (output, start high)     */
    uint16_t            csPin;

    /* DRY pin (sensor pin 20) — optional. With it, StartRead waits for new
     * data; without it (dryPort = NULL), StartRead reads at once.          */
    GPIO_TypeDef       *dryPort;
    uint16_t            dryPin;

    /* EXTRESN pin (sensor pin 6) — optional. With it, Init pulses it low;
     * without it (resetPort = NULL), Init sends a soft reset.              */
    GPIO_TypeDef       *resetPort;
    uint16_t            resetPin;

    uint8_t             gyroFilter;  /* SCH16T_FILTER_xxx (0 = 68 Hz)       */
    uint8_t             accFilter;   /* SCH16T_FILTER_xxx (0 = 68 Hz)       */
    uint8_t             decimation;  /* SCH16T_DEC_xxx (0 = 11.8 kHz)       */

    /* Called from the SPI interrupt each time a new measurement is ready
     * (optional, NULL = none). Collect it with SCH16T_GetData(). Keep it
     * short: it runs in interrupt context. */
    void (*dataCallback)(struct SCH16T_Handle *dev);

    /* ---- Driver state: do not modify ---- */
    volatile bool          busy;       /* operation running                   */
    volatile SCH16T_Status result;     /* outcome of the last operation       */
    volatile SCH16T_Error  error;      /* why it failed                       */
    volatile uint8_t       phase;      /* idle, waiting, frame in flight      */
    uint8_t                errorReg;   /* register involved in the failure    */
    uint8_t                op;         /* which operation                     */
    const struct SCH16T_Item *items;   /* steps of the operation              */
    uint8_t                nItems;
    uint8_t                item;       /* current step                        */
    uint8_t                prevKind;   /* what the last frame asked for: its  */
    uint8_t                prevReg;    /* response comes with the next frame  */
    uint8_t                prevFlags;
    bool                   initialized;/* Init succeeded                      */
    bool                   satSeen;    /* saturation flagged during this read */
    uint8_t                tx[6];      /* frame out (must outlive the transfer) */
    uint8_t                rx[6];      /* frame in                            */
    uint16_t               userIf;     /* CTRL_USER_IF value written          */
    uint32_t               opStart;    /* HAL tick at operation start         */
    uint32_t               opTimeout;  /* ms                                  */
    uint32_t               waitStart;  /* HAL tick at start of current wait   */
    uint32_t               xferStart;  /* HAL tick at start of current frame  */
    uint64_t               lastRx;     /* last response frame, for debugging  */
    uint32_t               reg[SCH16T_NUM_REGS]; /* last 20-bit field read
                                                    from each register      */
    SCH16T_Data            data;       /* last measurement                    */
    volatile bool          newData;    /* data not yet collected              */
    uint32_t               sampleCount;/* reads completed since Init          */
    SCH16T_StatusRegs      status;     /* last status read                    */
    volatile bool          periodic;   /* timer mode on                       */
    uint8_t                failStreak; /* failed reads in a row               */
    uint32_t               retryAt;    /* HAL tick for the next Init attempt  */
    SCH16T_Stats           stats;      /* timer-mode counters                 */
} SCH16T_HandleTypeDef;

/* -----------------------------------------------------------------------
 * Start an operation — all return immediately.
 *   SCH16T_OK    operation started; watch SCH16T_IsBusy()/SCH16T_GetResult()
 *   SCH16T_BUSY  another operation is still running; nothing was started
 *   SCH16T_ERROR bad handle or settings, or not initialised (see GetError)
 * ----------------------------------------------------------------------- */

/** Full start-up, about 760 ms: wait for power-up, reset (EXTRESN pulse or
 *  soft reset), read the IDs, write the filter and output-rate settings,
 *  enable the sensor, lock the settings (End Of Initialization), then check
 *  that every status register reads 0xFFFF and every setting reads back.
 *  Start this once after MX_SPIx_Init(); call it again to recover. */
SCH16T_Status SCH16T_Init(SCH16T_HandleTypeDef *dev);

/** Read gyro X/Y/Z, accel X/Y/Z and temperature (8 frames, ~50 us at
 *  10 MHz). With the DRY pin wired, first waits for new data (up to
 *  timeoutMs). Collect the result with SCH16T_GetData(). */
SCH16T_Status SCH16T_StartRead(SCH16T_HandleTypeDef *dev, uint32_t timeoutMs);

/** Read the status registers (clears their latched flags); collect them
 *  with SCH16T_GetStatus(). */
SCH16T_Status SCH16T_ReadStatus(SCH16T_HandleTypeDef *dev);

/** Make the driver forget the handle. SCH16T_BUSY if an operation is
 *  still running (nothing changed). */
SCH16T_Status SCH16T_DeInit(SCH16T_HandleTypeDef *dev);

/* -----------------------------------------------------------------------
 * Timer mode: a fixed sample rate, all from interrupts
 * ----------------------------------------------------------------------- */

/** Turn timer mode on (counters cleared). From the next SCH16T_TimerTick
 *  the driver starts Init by itself, then reads once per tick. Returns at
 *  once; SCH16T_ERROR for a bad handle or settings (see GetError). */
SCH16T_Status SCH16T_StartPeriodic(SCH16T_HandleTypeDef *dev);

/** Turn timer mode off; a read in progress still finishes. */
void SCH16T_StopPeriodic(SCH16T_HandleTypeDef *dev);

/** Call from your timer interrupt (e.g. HAL_TIM_PeriodElapsedCallback for
 *  a 100 Hz TIM6); the sample rate is the tick rate. Each tick:
 *    - moves start-up waits and timeouts on (as SCH16T_Process),
 *    - once ready, starts one read of gyro, accel and temperature
 *      (no DRY wait); dataCallback runs when it completes,
 *    - runs Init when needed: at the start, again SCH16T_TICK_INIT_RETRY_MS
 *      after a failed Init, and after SCH16T_TICK_MAX_FAILS failed reads.
 *  Give the timer and SPI interrupts the same NVIC priority. */
void SCH16T_TimerTick(SCH16T_HandleTypeDef *dev);

/** Copy the timer-mode counters. */
void SCH16T_GetStats(const SCH16T_HandleTypeDef *dev, SCH16T_Stats *out);

/* -----------------------------------------------------------------------
 * Keep operations moving (manual mode)
 * ----------------------------------------------------------------------- */

/** Manual mode: call regularly (main loop). Times the waits, watches the
 *  DRY pin, retries a frame the SPI was too busy to start, and enforces
 *  the timeouts. Never waits itself. Not needed in timer mode, where
 *  SCH16T_TimerTick does this. */
void SCH16T_Process(SCH16T_HandleTypeDef *dev);

/** Forward the HAL SPI callbacks here. Each returns true if the transfer
 *  belonged to an SCH16T handle, false otherwise (pass it on to other
 *  drivers on the same SPI). */
bool SCH16T_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi);
bool SCH16T_SPI_ErrorCallback(SPI_HandleTypeDef *hspi);

/* -----------------------------------------------------------------------
 * Results — all return immediately
 * ----------------------------------------------------------------------- */

/** true while an operation is running. */
bool SCH16T_IsBusy(const SCH16T_HandleTypeDef *dev);

/** Outcome of the last operation: SCH16T_OK, SCH16T_ERROR, SCH16T_TIMEOUT,
 *  or SCH16T_BUSY while it is still running.
 *  After a transfer timeout the SPI peripheral is stuck: re-initialise it
 *  (HAL_SPI_DeInit + HAL_SPI_Init) before the next operation. */
SCH16T_Status SCH16T_GetResult(const SCH16T_HandleTypeDef *dev);

/** Why the last operation failed (SCH16T_ERR_NONE after success), and the
 *  register involved (0 if none). */
SCH16T_Error SCH16T_GetError(const SCH16T_HandleTypeDef *dev, uint8_t *reg);

/** true once Init has succeeded (cleared when Init starts again). */
bool SCH16T_IsReady(const SCH16T_HandleTypeDef *dev);

/** true when a measurement is waiting to be collected with GetData(). */
bool SCH16T_DataReady(const SCH16T_HandleTypeDef *dev);

/** Copy the latest measurement into *out. Returns true if it is new since
 *  the last call, false if there is nothing new (*out is then unchanged). */
bool SCH16T_GetData(SCH16T_HandleTypeDef *dev, SCH16T_Data *out);

/** Copy the status registers from the last ReadStatus (or Init). */
void SCH16T_GetStatus(const SCH16T_HandleTypeDef *dev, SCH16T_StatusRegs *out);

/** Component and ASIC IDs read during Init. */
uint16_t SCH16T_GetCompId(const SCH16T_HandleTypeDef *dev);
uint16_t SCH16T_GetAsicId(const SCH16T_HandleTypeDef *dev);

/* Conversions */
float SCH16T_RateToDps(int32_t raw);    /* deg/s   */
float SCH16T_AccToMps2(int32_t raw);    /* m/s^2   */
float SCH16T_TempToDegC(int16_t raw);   /* degC    */

#endif /* SCH16T_H */
