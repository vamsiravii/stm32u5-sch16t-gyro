/**
 * @file    sch16t.c
 * @brief   Murata SCH16T-K01 driver — non-blocking SPI implementation for the
 *          STM32U5 HAL.
 *
 * How it works
 *   Each public start function picks a fixed list of steps (send a frame,
 *   wait some ms, wait for the DRY pin, pulse the reset pin) and starts the
 *   first one. Frames run as interrupt-driven HAL SPI transfers; the
 *   completion callback raises CS, checks the response and starts the next
 *   frame. Waits are checked by SCH16T_Process(). Nothing in this file loops
 *   waiting for the SPI, the sensor or the clock; the only spin is the
 *   ~1 us CS-high gap the sensor needs between frames.
 *
 * SafeSPI "off-frame" protocol
 *   The sensor answers each request during the NEXT frame. So the driver
 *   remembers what each frame asked for (prevKind/prevReg) and checks the
 *   response against it when the next frame completes. Every operation
 *   ends with one extra read whose own answer is never used, and the first
 *   answer of an operation (left over from the previous one) is ignored.
 *
 * 48-bit frame layout (data sheet 6.2, 6.6; CRC checked against its
 * example frames)
 *   request:  [45:38] register  [37] write  [35] 1 = 48-bit frame
 *             [27:8] data  [7:0] CRC-8
 *   response: [44:37] register echo (sensor data)  [36] IDS  [35] CE
 *             [34:33] status S1:S0  [27:8] data  [7:0] CRC-8
 *   CRC-8: polynomial 0x2F, register starts at 0xFF, shifted over bits
 *   47..8 followed by eight zero bits.
 *
 * Who touches the handle when:
 *   The start functions, SCH16T_Process and SCH16T_TimerTick run with
 *   interrupts off (a few us each), so they can be called from the main
 *   loop or a timer interrupt without interleaving. The SPI callbacks
 *   only act on a handle whose frame is in flight (phase XFER), which the
 *   others leave alone apart from the transfer watchdog.
 */

#include "sch16t.h"
#include <string.h>

/* =========================================================================
 * Internal definitions
 * ========================================================================= */

#define PHASE_IDLE      0U   /* no operation running                       */
#define PHASE_WAIT      1U   /* timed wait, DRY wait, or retry pending      */
#define PHASE_XFER      2U   /* a frame is in flight                        */

/* Step kinds */
#define K_WAIT_POWERUP  1U   /* wait arg ms, skipped when the reset pin is wired */
#define K_WAIT          2U   /* wait arg ms                                 */
#define K_WAIT_DRY      3U   /* wait for DRY high, skipped without the pin  */
#define K_RESET         4U   /* EXTRESN low, or soft-reset frame            */
#define K_RESET_RELEASE 5U   /* EXTRESN high (nothing for a soft reset)     */
#define K_READ          6U   /* read frame; arg = flags                     */
#define K_WRITE         7U   /* write frame; arg = value                    */
#define K_CFG           8U   /* write frame with the value from the settings */

/* K_READ flags */
#define F_DATA          0x01U  /* sensor data: check echo and status bits   */

/* What the previous frame asked for */
#define PREV_NONE       0U   /* nothing in this operation yet: ignore answer */
#define PREV_IGNORE     1U   /* soft reset: next answer is undefined         */
#define PREV_READ       2U
#define PREV_WRITE      3U

/* Operations */
#define OP_INIT         1U
#define OP_READ         2U
#define OP_STATUS       3U

/* Response fields */
#define MISO_ADDR_SHIFT 37U
#define MISO_IDS        (1ULL << 36)
#define MISO_CE         (1ULL << 35)
#define MISO_S_SHIFT    33U
#define S_NORMAL        0U
#define S_ERROR         1U
#define S_SATURATION    2U
#define S_INIT_RUNNING  3U
#define FRAME_MASK      0xFFFFFFFFFFFFULL

#define SCH16T_ENTER_CRITICAL(saved)  do { (saved) = __get_PRIMASK(); __disable_irq(); } while (0)
#define SCH16T_EXIT_CRITICAL(saved)   __set_PRIMASK(saved)

struct SCH16T_Item {
    uint8_t  kind;
    uint8_t  reg;
    uint16_t arg;
};

/* Handles with an operation started, so the callbacks (which only get the
 * SPI handle) can find which SCH16T a transfer belongs to. */
static SCH16T_HandleTypeDef *s_devices[SCH16T_MAX_DEVICES];

static void begin_item(SCH16T_HandleTypeDef *dev);

/* =========================================================================
 * Step lists
 * ========================================================================= */

#define RD(r)      { K_READ,  (r), 0U }
#define RD_DATA(r) { K_READ,  (r), F_DATA }
#define WR(r, v)   { K_WRITE, (r), (v) }
#define CFG(r)     { K_CFG,   (r), 0U }
#define WAIT(ms)   { K_WAIT,  0U,  (ms) }
#define READ_STATUS_REGS \
    RD(SCH16T_REG_STAT_SUM),    RD(SCH16T_REG_STAT_SUM_SAT), \
    RD(SCH16T_REG_STAT_COM),    RD(SCH16T_REG_STAT_RATE_COM), \
    RD(SCH16T_REG_STAT_RATE_X), RD(SCH16T_REG_STAT_RATE_Y), \
    RD(SCH16T_REG_STAT_RATE_Z), RD(SCH16T_REG_STAT_ACC_X), \
    RD(SCH16T_REG_STAT_ACC_Y),  RD(SCH16T_REG_STAT_ACC_Z)

/* Start-up: the data sheet order (reset, enable, wait, clear status, EOI)
 * with settings written while the sensor is still in low-power mode, as
 * the PX4 driver does. */
static const struct SCH16T_Item s_initItems[] = {
    { K_WAIT_POWERUP, 0U, SCH16T_POWERUP_MS },
    { K_RESET, 0U, 0U },
    WAIT(SCH16T_RESET_MS),
    { K_RESET_RELEASE, 0U, 0U },
    WAIT(SCH16T_RESET_WAIT_MS),
    /* IDs and the reset value of CTRL_USER_IF (first answer after a reset
     * is undefined and ignored; the last read only collects the answer) */
    RD(SCH16T_REG_COMP_ID),
    RD(SCH16T_REG_ASIC_ID),
    RD(SCH16T_REG_CTRL_USER_IF),
    RD(SCH16T_REG_TEMP),
    /* settings, then start measuring */
    CFG(SCH16T_REG_CTRL_FILT_RATE),
    CFG(SCH16T_REG_CTRL_FILT_ACC12),
    CFG(SCH16T_REG_CTRL_FILT_ACC3),
    CFG(SCH16T_REG_CTRL_RATE),
    CFG(SCH16T_REG_CTRL_ACC12),
    CFG(SCH16T_REG_CTRL_ACC3),
    CFG(SCH16T_REG_CTRL_USER_IF),           /* only with the DRY pin */
    WR(SCH16T_REG_CTRL_MODE, SCH16T_MODE_EN_SENSOR),
    WAIT(SCH16T_ENABLE_WAIT_MS),
    /* clear the start-up flags, then lock the settings */
    READ_STATUS_REGS,
    WR(SCH16T_REG_CTRL_MODE, SCH16T_MODE_EOI | SCH16T_MODE_EN_SENSOR),
    WAIT(SCH16T_EOI_WAIT_MS),
    /* read the status twice; the second set must be all 0xFFFF */
    READ_STATUS_REGS,
    READ_STATUS_REGS,
    /* read the settings back */
    RD(SCH16T_REG_CTRL_FILT_RATE),
    RD(SCH16T_REG_CTRL_FILT_ACC12),
    RD(SCH16T_REG_CTRL_FILT_ACC3),
    RD(SCH16T_REG_CTRL_RATE),
    RD(SCH16T_REG_CTRL_ACC12),
    RD(SCH16T_REG_CTRL_ACC3),
    RD(SCH16T_REG_CTRL_USER_IF),
    RD(SCH16T_REG_CTRL_MODE),
    RD(SCH16T_REG_TEMP),                   /* collects the last answer */
};

/* One measurement: decimated gyro and accel, then temperature. Reading
 * RATE_X2 also clears the DRY pin. */
static const struct SCH16T_Item s_readItems[] = {
    { K_WAIT_DRY, 0U, 0U },
    RD_DATA(SCH16T_REG_RATE_X2),
    RD_DATA(SCH16T_REG_RATE_Y2),
    RD_DATA(SCH16T_REG_RATE_Z2),
    RD_DATA(SCH16T_REG_ACC_X2),
    RD_DATA(SCH16T_REG_ACC_Y2),
    RD_DATA(SCH16T_REG_ACC_Z2),
    RD_DATA(SCH16T_REG_TEMP),
    RD(SCH16T_REG_TEMP),                   /* collects the last answer */
};

static const struct SCH16T_Item s_statusItems[] = {
    READ_STATUS_REGS,
    RD(SCH16T_REG_TEMP),                   /* collects the last answer */
};

#define N_ITEMS(a) ((uint8_t)(sizeof(a) / sizeof((a)[0])))

/* =========================================================================
 * Frame helpers
 * ========================================================================= */

/** CRC-8 of a 48-bit frame (bits 47..8): polynomial 0x2F, as the data
 *  sheet defines it (register 0xFF, message followed by eight zero bits).
 *  Done a byte at a time with a table; starting the table form at 0x42 is
 *  the same calculation. Matches the data sheet examples 0x0D68000001D3,
 *  0x0D680000038D and 0x80200FFE00AD. */
static uint8_t crc8(uint64_t frame)
{
    static const uint8_t t[256] = {
    0x00U, 0x2FU, 0x5EU, 0x71U, 0xBCU, 0x93U, 0xE2U, 0xCDU,
    0x57U, 0x78U, 0x09U, 0x26U, 0xEBU, 0xC4U, 0xB5U, 0x9AU,
    0xAEU, 0x81U, 0xF0U, 0xDFU, 0x12U, 0x3DU, 0x4CU, 0x63U,
    0xF9U, 0xD6U, 0xA7U, 0x88U, 0x45U, 0x6AU, 0x1BU, 0x34U,
    0x73U, 0x5CU, 0x2DU, 0x02U, 0xCFU, 0xE0U, 0x91U, 0xBEU,
    0x24U, 0x0BU, 0x7AU, 0x55U, 0x98U, 0xB7U, 0xC6U, 0xE9U,
    0xDDU, 0xF2U, 0x83U, 0xACU, 0x61U, 0x4EU, 0x3FU, 0x10U,
    0x8AU, 0xA5U, 0xD4U, 0xFBU, 0x36U, 0x19U, 0x68U, 0x47U,
    0xE6U, 0xC9U, 0xB8U, 0x97U, 0x5AU, 0x75U, 0x04U, 0x2BU,
    0xB1U, 0x9EU, 0xEFU, 0xC0U, 0x0DU, 0x22U, 0x53U, 0x7CU,
    0x48U, 0x67U, 0x16U, 0x39U, 0xF4U, 0xDBU, 0xAAU, 0x85U,
    0x1FU, 0x30U, 0x41U, 0x6EU, 0xA3U, 0x8CU, 0xFDU, 0xD2U,
    0x95U, 0xBAU, 0xCBU, 0xE4U, 0x29U, 0x06U, 0x77U, 0x58U,
    0xC2U, 0xEDU, 0x9CU, 0xB3U, 0x7EU, 0x51U, 0x20U, 0x0FU,
    0x3BU, 0x14U, 0x65U, 0x4AU, 0x87U, 0xA8U, 0xD9U, 0xF6U,
    0x6CU, 0x43U, 0x32U, 0x1DU, 0xD0U, 0xFFU, 0x8EU, 0xA1U,
    0xE3U, 0xCCU, 0xBDU, 0x92U, 0x5FU, 0x70U, 0x01U, 0x2EU,
    0xB4U, 0x9BU, 0xEAU, 0xC5U, 0x08U, 0x27U, 0x56U, 0x79U,
    0x4DU, 0x62U, 0x13U, 0x3CU, 0xF1U, 0xDEU, 0xAFU, 0x80U,
    0x1AU, 0x35U, 0x44U, 0x6BU, 0xA6U, 0x89U, 0xF8U, 0xD7U,
    0x90U, 0xBFU, 0xCEU, 0xE1U, 0x2CU, 0x03U, 0x72U, 0x5DU,
    0xC7U, 0xE8U, 0x99U, 0xB6U, 0x7BU, 0x54U, 0x25U, 0x0AU,
    0x3EU, 0x11U, 0x60U, 0x4FU, 0x82U, 0xADU, 0xDCU, 0xF3U,
    0x69U, 0x46U, 0x37U, 0x18U, 0xD5U, 0xFAU, 0x8BU, 0xA4U,
    0x05U, 0x2AU, 0x5BU, 0x74U, 0xB9U, 0x96U, 0xE7U, 0xC8U,
    0x52U, 0x7DU, 0x0CU, 0x23U, 0xEEU, 0xC1U, 0xB0U, 0x9FU,
    0xABU, 0x84U, 0xF5U, 0xDAU, 0x17U, 0x38U, 0x49U, 0x66U,
    0xFCU, 0xD3U, 0xA2U, 0x8DU, 0x40U, 0x6FU, 0x1EU, 0x31U,
    0x76U, 0x59U, 0x28U, 0x07U, 0xCAU, 0xE5U, 0x94U, 0xBBU,
    0x21U, 0x0EU, 0x7FU, 0x50U, 0x9DU, 0xB2U, 0xC3U, 0xECU,
    0xD8U, 0xF7U, 0x86U, 0xA9U, 0x64U, 0x4BU, 0x3AU, 0x15U,
    0x8FU, 0xA0U, 0xD1U, 0xFEU, 0x33U, 0x1CU, 0x6DU, 0x42U
    };
    uint8_t crc = 0x42U;

    for (unsigned i = 0U; i < 5U; i++)
        crc = t[crc ^ (uint8_t)(frame >> (40U - 8U * i))];
    return crc;
}

/** Build a 48-bit request in dev->tx. */
static void put_frame(SCH16T_HandleTypeDef *dev, uint8_t reg, bool write,
                      uint16_t value)
{
    uint64_t f = ((uint64_t)reg << 38) | (1ULL << 35) | ((uint64_t)value << 8);

    if (write)
        f |= 1ULL << 37;
    f |= crc8(f);
    for (unsigned i = 0U; i < 6U; i++)
        dev->tx[i] = (uint8_t)(f >> (40U - 8U * i));
}

static uint64_t get_frame(const uint8_t *b)
{
    uint64_t f = 0U;

    for (unsigned i = 0U; i < 6U; i++)
        f = (f << 8) | b[i];
    return f;
}

/** 20-bit 2's complement field to int32_t. */
static int32_t sign_extend20(uint32_t raw)
{
    int32_t v = (int32_t)(raw & 0xFFFFFU);
    if ((v & 0x80000) != 0)
        v -= 0x100000;
    return v;
}

/** Setting to write to a control register; false = skip this write. */
static bool cfg_value(SCH16T_HandleTypeDef *dev, uint8_t reg, uint16_t *value)
{
    uint16_t g = dev->gyroFilter;
    uint16_t a = dev->accFilter;
    uint16_t d = dev->decimation;

    switch (reg) {
    case SCH16T_REG_CTRL_FILT_RATE:
        *value = (uint16_t)((g << 6) | (g << 3) | g);           /* Z, Y, X */
        return true;
    case SCH16T_REG_CTRL_FILT_ACC12:
    case SCH16T_REG_CTRL_FILT_ACC3:
        *value = (uint16_t)((a << 6) | (a << 3) | a);
        return true;
    case SCH16T_REG_CTRL_RATE:      /* range XYZ1, range XYZ2, decimation Z2/Y2/X2 */
        *value = (uint16_t)((SCH16T_DYN_RATE_300DPS << 12) | (SCH16T_DYN_RATE_300DPS << 9) |
                            (d << 6) | (d << 3) | d);
        return true;
    case SCH16T_REG_CTRL_ACC12:
        *value = (uint16_t)((SCH16T_DYN_ACC_80MPS2 << 12) | (SCH16T_DYN_ACC_80MPS2 << 9) |
                            (d << 6) | (d << 3) | d);
        return true;
    case SCH16T_REG_CTRL_ACC3:
        *value = SCH16T_DYN_ACC3_DEFAULT;
        return true;
    case SCH16T_REG_CTRL_USER_IF:
        /* Only to drive the DRY pin; keep every other bit as it came out of
         * reset (read during Init). */
        if (dev->dryPort == NULL)
            return false;
        dev->userIf = (uint16_t)((dev->reg[SCH16T_REG_CTRL_USER_IF] & 0xFFFFU) |
                                 SCH16T_USER_IF_DRY_EN);
        *value = dev->userIf;
        return true;
    default:
        return false;
    }
}

/* =========================================================================
 * Handle bookkeeping
 * ========================================================================= */

static bool register_device(SCH16T_HandleTypeDef *dev)
{
    int freeSlot = -1;

    for (int i = 0; i < SCH16T_MAX_DEVICES; i++) {
        if (s_devices[i] == dev)
            return true;
        if (s_devices[i] == NULL && freeSlot < 0)
            freeSlot = i;
    }
    if (freeSlot < 0)
        return false;
    s_devices[freeSlot] = dev;
    return true;
}

/** Handle whose frame is in flight on this SPI, or NULL. */
static SCH16T_HandleTypeDef *find_active(SPI_HandleTypeDef *hspi)
{
    for (int i = 0; i < SCH16T_MAX_DEVICES; i++) {
        SCH16T_HandleTypeDef *dev = s_devices[i];
        if (dev != NULL && dev->hspi == hspi && dev->phase == PHASE_XFER)
            return dev;
    }
    return NULL;
}

static void cs_high(const SCH16T_HandleTypeDef *dev)
{
    HAL_GPIO_WritePin(dev->csPort, dev->csPin, GPIO_PIN_SET);
}

/** Keep CS high for at least SCH16T_CS_GAP_US between frames. Each pass of
 *  the loop takes at least 4 core cycles, so this never comes out short. */
static void cs_gap(void)
{
    volatile uint32_t n = (SystemCoreClock / 4000000U) * SCH16T_CS_GAP_US + 1U;

    while (n > 0U)
        n--;
}

/** End the running operation. */
static void finish(SCH16T_HandleTypeDef *dev, SCH16T_Status status,
                   SCH16T_Error err, uint8_t reg)
{
    cs_high(dev);
    dev->phase    = PHASE_IDLE;
    dev->error    = err;
    dev->errorReg = reg;
    dev->result   = status;
    dev->busy     = false;

    /* bookkeeping for timer mode */
    if (dev->op == OP_READ) {
        if (status == SCH16T_OK) {
            dev->failStreak = 0U;
            dev->stats.samples++;
        } else {
            dev->stats.readErrors++;
            if (dev->failStreak < 255U)
                dev->failStreak++;
        }
    } else if (dev->op == OP_INIT && status != SCH16T_OK) {
        dev->retryAt = HAL_GetTick() + SCH16T_TICK_INIT_RETRY_MS;
    }
}

/* =========================================================================
 * Running the steps
 * ========================================================================= */

/**
 * Start the frame in dev->tx and return at once. The SPI state check, CS
 * low and the HAL start happen with interrupts off, so no completion (ours
 * or another driver's on the same SPI) can arrive in between. If the SPI is
 * busy with another device, CS stays high and SCH16T_Process() retries.
 */
static void start_frame(SCH16T_HandleTypeDef *dev)
{
    HAL_StatusTypeDef hs = HAL_BUSY;
    uint32_t saved;

    cs_gap();

    SCH16T_ENTER_CRITICAL(saved);
    dev->phase = PHASE_WAIT;
    if (HAL_SPI_GetState(dev->hspi) == HAL_SPI_STATE_READY) {
        HAL_GPIO_WritePin(dev->csPort, dev->csPin, GPIO_PIN_RESET);
        dev->phase     = PHASE_XFER;
        dev->xferStart = HAL_GetTick();
        hs = HAL_SPI_TransmitReceive_IT(dev->hspi, dev->tx, dev->rx, 6U);
        if (hs != HAL_OK) {
            cs_high(dev);
            dev->phase = PHASE_WAIT;
        }
    }
    SCH16T_EXIT_CRITICAL(saved);

    if (hs != HAL_OK && hs != HAL_BUSY)
        finish(dev, SCH16T_ERROR, SCH16T_ERR_SPI, dev->items[dev->item].reg);
}

static bool dry_high(const SCH16T_HandleTypeDef *dev)
{
    return (dev->dryPort != NULL) &&
           (HAL_GPIO_ReadPin(dev->dryPort, dev->dryPin) == GPIO_PIN_SET);
}

/** Checks at the end of Init. */
static void finish_init(SCH16T_HandleTypeDef *dev)
{
    static const uint8_t cfgRegs[] = {
        SCH16T_REG_CTRL_FILT_RATE, SCH16T_REG_CTRL_FILT_ACC12,
        SCH16T_REG_CTRL_FILT_ACC3, SCH16T_REG_CTRL_RATE,
        SCH16T_REG_CTRL_ACC12,     SCH16T_REG_CTRL_ACC3,
    };
    uint16_t want;

    for (uint8_t r = SCH16T_REG_STAT_SUM; r <= SCH16T_REG_STAT_ACC_Z; r++) {
        if ((dev->reg[r] & 0xFFFFU) != 0xFFFFU) {
            finish(dev, SCH16T_ERROR, SCH16T_ERR_INIT_STATUS, r);
            return;
        }
    }
    for (unsigned i = 0U; i < sizeof(cfgRegs); i++) {
        (void)cfg_value(dev, cfgRegs[i], &want);
        if ((dev->reg[cfgRegs[i]] & 0xFFFFU) != want) {
            finish(dev, SCH16T_ERROR, SCH16T_ERR_READBACK, cfgRegs[i]);
            return;
        }
    }
    if (dev->dryPort != NULL &&
        (dev->reg[SCH16T_REG_CTRL_USER_IF] & 0xFFFFU) != dev->userIf) {
        finish(dev, SCH16T_ERROR, SCH16T_ERR_READBACK, SCH16T_REG_CTRL_USER_IF);
        return;
    }
    if ((dev->reg[SCH16T_REG_CTRL_MODE] & 0x3U) !=
        (SCH16T_MODE_EOI | SCH16T_MODE_EN_SENSOR)) {
        finish(dev, SCH16T_ERROR, SCH16T_ERR_READBACK, SCH16T_REG_CTRL_MODE);
        return;
    }
    dev->initialized = true;
    finish(dev, SCH16T_OK, SCH16T_ERR_NONE, 0U);
}

static void copy_status(SCH16T_HandleTypeDef *dev)
{
    const uint32_t *r = dev->reg;

    dev->status.sum     = (uint16_t)r[SCH16T_REG_STAT_SUM];
    dev->status.sumSat  = (uint16_t)r[SCH16T_REG_STAT_SUM_SAT];
    dev->status.com     = (uint16_t)r[SCH16T_REG_STAT_COM];
    dev->status.rateCom = (uint16_t)r[SCH16T_REG_STAT_RATE_COM];
    for (unsigned i = 0U; i < 3U; i++) {
        dev->status.rate[i] = (uint16_t)r[SCH16T_REG_STAT_RATE_X + i];
        dev->status.acc[i]  = (uint16_t)r[SCH16T_REG_STAT_ACC_X + i];
    }
}

/** All steps done. */
static void op_complete(SCH16T_HandleTypeDef *dev)
{
    switch (dev->op) {
    case OP_INIT:
        copy_status(dev);
        finish_init(dev);
        break;

    case OP_READ:
        for (unsigned i = 0U; i < 3U; i++) {
            dev->data.rate[i] = sign_extend20(dev->reg[SCH16T_REG_RATE_X2 + i]);
            dev->data.acc[i]  = sign_extend20(dev->reg[SCH16T_REG_ACC_X2 + i]);
        }
        /* TEMP is 16 bits in the top of the 20-bit field */
        dev->data.temp      = (int16_t)(sign_extend20(dev->reg[SCH16T_REG_TEMP]) / 16);
        dev->data.saturated = dev->satSeen;
        dev->data.tick      = HAL_GetTick();
        dev->sampleCount++;
        dev->newData = true;
        finish(dev, SCH16T_OK, SCH16T_ERR_NONE, 0U);
        if (dev->dataCallback != NULL)
            dev->dataCallback(dev);                /* interrupt context */
        break;

    case OP_STATUS:
        copy_status(dev);
        finish(dev, SCH16T_OK, SCH16T_ERR_NONE, 0U);
        break;

    default:
        finish(dev, SCH16T_ERROR, SCH16T_ERR_PARAM, 0U);
        break;
    }
}

/** Start the current step; complete the operation after the last one.
 *  Steps that need no frame and no wait are done here at once. */
static void begin_item(SCH16T_HandleTypeDef *dev)
{
    while (dev->item < dev->nItems) {
        const struct SCH16T_Item *it = &dev->items[dev->item];
        uint16_t value;

        switch (it->kind) {
        case K_WAIT_POWERUP:
            if (dev->resetPort != NULL) {     /* the reset pulse restarts it anyway */
                dev->item++;
                continue;
            }
            dev->waitStart = HAL_GetTick();
            dev->phase     = PHASE_WAIT;
            return;

        case K_WAIT:
            dev->waitStart = HAL_GetTick();
            dev->phase     = PHASE_WAIT;
            return;

        case K_WAIT_DRY:
            if (dev->dryPort == NULL || dry_high(dev)) {
                dev->item++;
                continue;
            }
            dev->waitStart = HAL_GetTick();
            dev->phase     = PHASE_WAIT;
            return;

        case K_RESET:
            if (dev->resetPort != NULL) {
                HAL_GPIO_WritePin(dev->resetPort, dev->resetPin, GPIO_PIN_RESET);
                dev->item++;
                continue;
            }
            put_frame(dev, SCH16T_REG_CTRL_RESET, true, SCH16T_SOFT_RESET);
            start_frame(dev);
            return;

        case K_RESET_RELEASE:
            if (dev->resetPort != NULL)
                HAL_GPIO_WritePin(dev->resetPort, dev->resetPin, GPIO_PIN_SET);
            dev->item++;
            continue;

        case K_READ:
            put_frame(dev, it->reg, false, 0U);
            start_frame(dev);
            return;

        case K_WRITE:
            put_frame(dev, it->reg, true, it->arg);
            start_frame(dev);
            return;

        case K_CFG:
            if (!cfg_value(dev, it->reg, &value)) {
                dev->item++;
                continue;
            }
            put_frame(dev, it->reg, true, value);
            start_frame(dev);
            return;

        default:
            finish(dev, SCH16T_ERROR, SCH16T_ERR_PARAM, 0U);
            return;
        }
    }

    op_complete(dev);
}

static void advance(SCH16T_HandleTypeDef *dev)
{
    dev->item++;
    begin_item(dev);
}

/**
 * Check the response that just arrived; it answers the PREVIOUS frame.
 * Store read data in dev->reg[]. Returns false (and ends the operation) on
 * an error.
 */
static bool check_response(SCH16T_HandleTypeDef *dev)
{
    uint64_t f = get_frame(dev->rx);
    uint8_t  reg = dev->prevReg;

    dev->lastRx = f;

    if (dev->prevKind == PREV_NONE || dev->prevKind == PREV_IGNORE)
        return true;

    if (f == 0U || f == FRAME_MASK) {
        finish(dev, SCH16T_ERROR, SCH16T_ERR_NO_RESPONSE, reg);
        return false;
    }
    if (crc8(f) != (uint8_t)(f & 0xFFU)) {
        finish(dev, SCH16T_ERROR, SCH16T_ERR_CRC, reg);
        return false;
    }
    if ((f & MISO_CE) != 0U) {
        finish(dev, SCH16T_ERROR, SCH16T_ERR_COMMAND, reg);
        return false;
    }
    if (dev->prevKind != PREV_READ)
        return true;                           /* answer to a write: nothing to keep */

    if ((dev->prevFlags & F_DATA) != 0U) {
        uint32_t s = (uint32_t)(f >> MISO_S_SHIFT) & 0x3U;

#if SCH16T_CHECK_ADDR_ECHO
        if ((uint8_t)(f >> MISO_ADDR_SHIFT) != reg) {
            finish(dev, SCH16T_ERROR, SCH16T_ERR_FRAME, reg);
            return false;
        }
#endif
        if ((f & MISO_IDS) != 0U || s == S_ERROR || s == S_INIT_RUNNING) {
            finish(dev, SCH16T_ERROR, SCH16T_ERR_SENSOR, reg);
            return false;
        }
        if (s == S_SATURATION)
            dev->satSeen = true;               /* reported, not an error */
    }
    dev->reg[reg] = (uint32_t)(f >> 8) & 0xFFFFFU;
    return true;
}

/** Common start: refuse if busy, then start the first step. */
static SCH16T_Status begin_op(SCH16T_HandleTypeDef *dev, uint8_t op,
                              const struct SCH16T_Item *items, uint8_t nItems,
                              uint32_t timeoutMs)
{
    if (!register_device(dev)) {
        dev->error  = SCH16T_ERR_PARAM;
        dev->result = SCH16T_ERROR;
        return SCH16T_ERROR;
    }

    dev->op        = op;
    dev->items     = items;
    dev->nItems    = nItems;
    dev->item      = 0U;
    dev->prevKind  = PREV_NONE;
    dev->satSeen   = false;
    dev->opStart   = HAL_GetTick();
    dev->opTimeout = timeoutMs;
    dev->error     = SCH16T_ERR_NONE;
    dev->errorReg  = 0U;
    dev->result    = SCH16T_BUSY;
    dev->busy      = true;

    begin_item(dev);

    return dev->busy ? SCH16T_OK : dev->result;
}

/** Common argument check; sets the error for a refused start. */
static SCH16T_Status check_start(SCH16T_HandleTypeDef *dev)
{
    if (dev == NULL)
        return SCH16T_ERROR;
    if (dev->busy)
        return SCH16T_BUSY;
    if (dev->hspi == NULL || dev->csPort == NULL) {
        dev->error  = SCH16T_ERR_PARAM;
        dev->result = SCH16T_ERROR;
        return SCH16T_ERROR;
    }
    return SCH16T_OK;
}

static bool filter_ok(uint8_t f)
{
    return f <= SCH16T_FILTER_235HZ || f == SCH16T_FILTER_BYPASS;
}

/* =========================================================================
 * Public API — start operations
 * ========================================================================= */

/** Settings and SPI configuration check; sets the error if refused. */
static SCH16T_Status validate(SCH16T_HandleTypeDef *dev)
{
    const SPI_InitTypeDef *s;

    if (!filter_ok(dev->gyroFilter) || !filter_ok(dev->accFilter) ||
        dev->decimation > SCH16T_DEC_738HZ) {
        dev->error  = SCH16T_ERR_PARAM;
        dev->result = SCH16T_ERROR;
        return SCH16T_ERROR;
    }

    s = &dev->hspi->Init;
    if (s->Mode != SPI_MODE_MASTER || s->DataSize != SPI_DATASIZE_8BIT ||
        s->CLKPolarity != SPI_POLARITY_LOW || s->CLKPhase != SPI_PHASE_1EDGE ||
        s->FirstBit != SPI_FIRSTBIT_MSB) {
        dev->error  = SCH16T_ERR_SPI_CONFIG;
        dev->result = SCH16T_ERROR;
        return SCH16T_ERROR;
    }
    return SCH16T_OK;
}

/* The start functions below run with interrupts off (a few us), so they
 * may be called from the main loop and from a timer interrupt alike. */

static SCH16T_Status do_init(SCH16T_HandleTypeDef *dev)
{
    SCH16T_Status st = check_start(dev);

    if (st != SCH16T_OK)
        return st;
    if (validate(dev) != SCH16T_OK)
        return SCH16T_ERROR;

    cs_high(dev);
    if (dev->resetPort != NULL)
        HAL_GPIO_WritePin(dev->resetPort, dev->resetPin, GPIO_PIN_SET);

    dev->initialized = false;
    dev->newData     = false;
    dev->sampleCount = 0U;
    dev->userIf      = 0U;
    memset(dev->reg, 0, sizeof(dev->reg));
    memset(&dev->status, 0, sizeof(dev->status));

    return begin_op(dev, OP_INIT, s_initItems, N_ITEMS(s_initItems),
                    SCH16T_INIT_TIMEOUT_MS);
}

/** waitDry: wait for the DRY pin first (manual mode, if wired). */
static SCH16T_Status do_read(SCH16T_HandleTypeDef *dev, uint32_t timeoutMs, bool waitDry)
{
    SCH16T_Status st = check_start(dev);

    if (st != SCH16T_OK)
        return st;
    if (!dev->initialized) {
        dev->error  = SCH16T_ERR_NOT_READY;
        dev->result = SCH16T_ERROR;
        return SCH16T_ERROR;
    }
    if (timeoutMs == 0U)
        timeoutMs = 1U;
    if (waitDry)
        return begin_op(dev, OP_READ, s_readItems, N_ITEMS(s_readItems), timeoutMs);
    return begin_op(dev, OP_READ, &s_readItems[1], (uint8_t)(N_ITEMS(s_readItems) - 1U), timeoutMs);
}

SCH16T_Status SCH16T_Init(SCH16T_HandleTypeDef *dev)
{
    SCH16T_Status st;
    uint32_t saved;

    SCH16T_ENTER_CRITICAL(saved);
    st = do_init(dev);
    SCH16T_EXIT_CRITICAL(saved);
    return st;
}

SCH16T_Status SCH16T_StartRead(SCH16T_HandleTypeDef *dev, uint32_t timeoutMs)
{
    SCH16T_Status st;
    uint32_t saved;

    SCH16T_ENTER_CRITICAL(saved);
    st = do_read(dev, timeoutMs, true);
    SCH16T_EXIT_CRITICAL(saved);
    return st;
}

SCH16T_Status SCH16T_ReadStatus(SCH16T_HandleTypeDef *dev)
{
    SCH16T_Status st;
    uint32_t saved;

    SCH16T_ENTER_CRITICAL(saved);
    st = check_start(dev);
    if (st == SCH16T_OK)
        st = begin_op(dev, OP_STATUS, s_statusItems, N_ITEMS(s_statusItems),
                      SCH16T_OP_TIMEOUT_MS);
    SCH16T_EXIT_CRITICAL(saved);
    return st;
}

SCH16T_Status SCH16T_DeInit(SCH16T_HandleTypeDef *dev)
{
    uint32_t saved;

    if (dev == NULL)
        return SCH16T_ERROR;
    SCH16T_ENTER_CRITICAL(saved);
    if (dev->busy) {
        SCH16T_EXIT_CRITICAL(saved);
        return SCH16T_BUSY;
    }
    for (int i = 0; i < SCH16T_MAX_DEVICES; i++) {
        if (s_devices[i] == dev)
            s_devices[i] = NULL;
    }
    dev->periodic    = false;
    dev->initialized = false;
    SCH16T_EXIT_CRITICAL(saved);
    return SCH16T_OK;
}

/* =========================================================================
 * Public API — keep operations moving
 * ========================================================================= */

/** Body of SCH16T_Process; runs with interrupts off. */
static void process(SCH16T_HandleTypeDef *dev)
{
    uint32_t now;
    uint8_t  phase;

    if (!dev->busy)
        return;

    now = HAL_GetTick();

    /* Watchdog for a frame that never completes; a completion arriving
     * later finds the handle idle and is ignored. */
    phase = dev->phase;
    if (phase == PHASE_XFER && (now - dev->xferStart) > SCH16T_XFER_TIMEOUT_MS) {
        finish(dev, SCH16T_TIMEOUT, SCH16T_ERR_TIMEOUT, dev->items[dev->item].reg);
        return;
    }
    if (phase != PHASE_WAIT)
        return;                                /* frame in flight, or finished */

    if ((now - dev->opStart) > dev->opTimeout) {
        finish(dev, SCH16T_TIMEOUT, SCH16T_ERR_TIMEOUT, 0U);
        return;
    }

    const struct SCH16T_Item *it = &dev->items[dev->item];

    switch (it->kind) {
    case K_WAIT_POWERUP:
    case K_WAIT:
        if ((now - dev->waitStart) > it->arg)  /* '>' guarantees at least arg ms */
            advance(dev);
        break;

    case K_WAIT_DRY:
        if (dry_high(dev))
            advance(dev);
        break;

    default:                                   /* frame refused with HAL_BUSY */
        start_frame(dev);
        break;
    }
}

void SCH16T_Process(SCH16T_HandleTypeDef *dev)
{
    uint32_t saved;

    if (dev == NULL)
        return;
    /* Interrupts off for the whole step (a few us), so it can't interleave
     * with SCH16T_TimerTick or the SPI callbacks. */
    SCH16T_ENTER_CRITICAL(saved);
    process(dev);
    SCH16T_EXIT_CRITICAL(saved);
}

/* =========================================================================
 * Public API — timer mode
 * ========================================================================= */

SCH16T_Status SCH16T_StartPeriodic(SCH16T_HandleTypeDef *dev)
{
    uint32_t saved;
    SCH16T_Status st = SCH16T_OK;

    if (dev == NULL)
        return SCH16T_ERROR;
    SCH16T_ENTER_CRITICAL(saved);
    if (dev->hspi == NULL || dev->csPort == NULL || !register_device(dev)) {
        dev->error  = SCH16T_ERR_PARAM;
        dev->result = SCH16T_ERROR;
        st = SCH16T_ERROR;
    } else if (validate(dev) != SCH16T_OK) {
        st = SCH16T_ERROR;
    } else {
        memset(&dev->stats, 0, sizeof(dev->stats));
        dev->failStreak = 0U;
        dev->retryAt    = HAL_GetTick();       /* first tick starts Init */
        dev->periodic   = true;
    }
    SCH16T_EXIT_CRITICAL(saved);
    return st;
}

void SCH16T_StopPeriodic(SCH16T_HandleTypeDef *dev)
{
    if (dev != NULL)
        dev->periodic = false;
}

void SCH16T_TimerTick(SCH16T_HandleTypeDef *dev)
{
    uint32_t saved;

    if (dev == NULL)
        return;
    SCH16T_ENTER_CRITICAL(saved);
    process(dev);
    if (dev->periodic) {
        if (dev->busy) {
            if (dev->op == OP_READ)
                dev->stats.overruns++;         /* last read still running */
        } else if (!dev->initialized) {
            if ((int32_t)(HAL_GetTick() - dev->retryAt) >= 0) {
                dev->stats.restarts++;
                (void)do_init(dev);
            }
        } else if (dev->failStreak >= SCH16T_TICK_MAX_FAILS) {
            dev->failStreak = 0U;
            dev->stats.restarts++;
            (void)do_init(dev);
        } else {
            (void)do_read(dev, SCH16T_TICK_READ_TIMEOUT_MS, false);
        }
    }
    SCH16T_EXIT_CRITICAL(saved);
}

void SCH16T_GetStats(const SCH16T_HandleTypeDef *dev, SCH16T_Stats *out)
{
    uint32_t saved;

    if (dev == NULL || out == NULL)
        return;
    SCH16T_ENTER_CRITICAL(saved);
    *out = dev->stats;
    SCH16T_EXIT_CRITICAL(saved);
}

bool SCH16T_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    SCH16T_HandleTypeDef *dev = find_active(hspi);
    const struct SCH16T_Item *it;

    if (dev == NULL)
        return false;

    cs_high(dev);
    if (!check_response(dev))
        return true;

    /* Remember what this frame asked for: its answer comes with the next. */
    it = &dev->items[dev->item];
    dev->prevReg   = it->reg;
    dev->prevFlags = (uint8_t)it->arg;
    if (it->kind == K_READ)
        dev->prevKind = PREV_READ;
    else if (it->kind == K_RESET)
        dev->prevKind = PREV_IGNORE;           /* first answer after reset is undefined */
    else
        dev->prevKind = PREV_WRITE;

    advance(dev);
    return true;
}

bool SCH16T_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    SCH16T_HandleTypeDef *dev = find_active(hspi);

    if (dev == NULL)
        return false;
    finish(dev, SCH16T_ERROR, SCH16T_ERR_SPI, dev->items[dev->item].reg);
    return true;
}

/* =========================================================================
 * Public API — results
 * ========================================================================= */

bool SCH16T_IsBusy(const SCH16T_HandleTypeDef *dev)
{
    return (dev != NULL) && dev->busy;
}

SCH16T_Status SCH16T_GetResult(const SCH16T_HandleTypeDef *dev)
{
    return (dev != NULL) ? dev->result : SCH16T_ERROR;
}

SCH16T_Error SCH16T_GetError(const SCH16T_HandleTypeDef *dev, uint8_t *reg)
{
    if (dev == NULL)
        return SCH16T_ERR_PARAM;
    if (reg != NULL)
        *reg = dev->errorReg;
    return dev->error;
}

bool SCH16T_IsReady(const SCH16T_HandleTypeDef *dev)
{
    return (dev != NULL) && dev->initialized;
}

bool SCH16T_DataReady(const SCH16T_HandleTypeDef *dev)
{
    return (dev != NULL) && dev->newData;
}

bool SCH16T_GetData(SCH16T_HandleTypeDef *dev, SCH16T_Data *out)
{
    uint32_t saved;
    bool fresh;

    if (dev == NULL || out == NULL)
        return false;

    SCH16T_ENTER_CRITICAL(saved);              /* data is written by the SPI callback */
    fresh = dev->newData;
    if (fresh) {
        *out = dev->data;
        dev->newData = false;
    }
    SCH16T_EXIT_CRITICAL(saved);

    return fresh;
}

void SCH16T_GetStatus(const SCH16T_HandleTypeDef *dev, SCH16T_StatusRegs *out)
{
    uint32_t saved;

    if (dev == NULL || out == NULL)
        return;
    SCH16T_ENTER_CRITICAL(saved);
    *out = dev->status;
    SCH16T_EXIT_CRITICAL(saved);
}

uint16_t SCH16T_GetCompId(const SCH16T_HandleTypeDef *dev)
{
    return (dev != NULL) ? (uint16_t)dev->reg[SCH16T_REG_COMP_ID] : 0U;
}

uint16_t SCH16T_GetAsicId(const SCH16T_HandleTypeDef *dev)
{
    return (dev != NULL) ? (uint16_t)dev->reg[SCH16T_REG_ASIC_ID] : 0U;
}

float SCH16T_RateToDps(int32_t raw)
{
    return (float)raw / SCH16T_RATE_LSB_PER_DPS;
}

float SCH16T_AccToMps2(int32_t raw)
{
    return (float)raw / SCH16T_ACC_LSB_PER_MPS2;
}

float SCH16T_TempToDegC(int16_t raw)
{
    return (float)raw / SCH16T_TEMP_LSB_PER_DEGC;
}
