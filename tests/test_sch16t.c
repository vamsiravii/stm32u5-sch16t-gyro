/*
 * Host tests for the non-blocking SCH16T driver.
 *
 * The real driver, HAL callback forwarding and bring-up test are compiled
 * against a fake HAL (tests/mock) and a simulated SCH16T that follows the
 * data sheet: 48-bit SafeSPI off-frame responses with CRC-8, start-up in
 * low-power mode, EN_SENSOR / 250 ms / clear status / EOI, settings locked
 * after EOI, status flags cleared by reading, DRY pin, EXTRESN pin, soft
 * reset, and injected faults.
 *
 * Run:  sh tests/run.sh
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "stm32u5xx_hal.h"
#include "sch16t.h"
#include "sch16t_test.h"

/* ------------------------------------------------------------------------
 * Test bookkeeping
 * ------------------------------------------------------------------------ */
static int g_checks, g_fails;
#define CHECK(cond, ...) do { g_checks++; if (!(cond)) { g_fails++; \
    printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

uint32_t SystemCoreClock = 160000000U;
uint32_t mock_primask;
static uint32_t g_tick;
static int g_blocking;

#define FRAME_MASK 0xFFFFFFFFFFFFULL

/* ------------------------------------------------------------------------
 * Reference CRC-8 (checked against the data sheet examples in main)
 * ------------------------------------------------------------------------ */
static uint8_t crc_ref(uint64_t frame)
{
    /* message = bits 47..8, then 8 zero bits; poly 0x2F, register 0xFF */
    uint64_t msg = (frame >> 8) << 8;
    uint8_t crc = 0xFF;
    for (int i = 47; i >= 0; i--) {
        int top = (crc >> 7) & 1;
        crc = (uint8_t)((crc << 1) | ((msg >> i) & 1U));
        if (top)
            crc ^= 0x2F;
    }
    return crc;
}

/* ------------------------------------------------------------------------
 * GPIO
 * ------------------------------------------------------------------------ */
static GPIO_TypeDef PORTA = {0}, PORTB = {1}, PORTC = {2};
static uint8_t g_pin[3][16];

static int pin_no(uint16_t pin)
{
    for (int i = 0; i < 16; i++)
        if (pin == (1U << i))
            return i;
    return 0;
}

static void set_pin(GPIO_TypeDef *p, uint16_t pin, int v) { g_pin[p->port][pin_no(pin)] = (uint8_t)v; }
static int  get_pin(GPIO_TypeDef *p, uint16_t pin)        { return g_pin[p->port][pin_no(pin)]; }

/* ------------------------------------------------------------------------
 * Simulated SCH16T
 * ------------------------------------------------------------------------ */
enum { M_LPM = 0, M_ENABLED, M_EOI };

typedef struct {
    int bus;
    GPIO_TypeDef *csPort;  uint16_t csPin;
    GPIO_TypeDef *dryPort; uint16_t dryPin;
    GPIO_TypeDef *rstPort; uint16_t rstPin;
    bool present;
    uint32_t respondAfter;          /* frames before this tick are not answered */
    int mode;
    uint32_t enabledAt;
    uint16_t ctrl[0x40];
    bool latched[0x40];
    int32_t rate[3], acc[3];
    int16_t temp;
    uint64_t pending;
    bool pendingValid;
    bool dry, dryStopped;
    bool rstLow;
    uint32_t rstLowAt;
    bool csWentHigh;
    /* injected faults (each "Next" one applies once) */
    int corruptNextCrc, wrongEchoNext, ceNextWrite, satNext, errNext, idsNext;
    int stuckStatusReg, ignoreWriteReg;
    /* counters */
    int frames, ignored, badCrcIn, badFt, softResets, hwResets, eoiRejected;
    uint64_t log[512];
    int nlog;
} SimDev;

static SimDev *g_sims[4];
static int g_nsims;

static void sim_defaults(SimDev *d)
{
    memset(d->ctrl, 0, sizeof(d->ctrl));
    memset(d->latched, 0, sizeof(d->latched));
    d->ctrl[SCH16T_REG_CTRL_USER_IF] = 0x200C;   /* reset value */
    d->ctrl[SCH16T_REG_CTRL_RATE]    = 0x1200;   /* range 001, 001 */
    d->ctrl[SCH16T_REG_CTRL_ACC12]   = 0x1200;
    d->mode = M_LPM;
    d->dry  = false;
    if (d->dryPort)
        set_pin(d->dryPort, d->dryPin, 0);
}

static void sim_power_on(SimDev *d, int bus, GPIO_TypeDef *cs, uint16_t csPin)
{
    memset(d, 0, sizeof(*d));
    d->bus = bus;
    d->csPort = cs;
    d->csPin = csPin;
    d->present = true;
    d->respondAfter = g_tick + 100;              /* boots within the 250 ms */
    d->csWentHigh = true;
    sim_defaults(d);
    d->rate[0] = 2400;  d->rate[1] = -800;  d->rate[2] = 3200;  /* 1.5, -0.5, 2 deg/s */
    d->acc[0]  = 320;   d->acc[1]  = -640;  d->acc[2]  = 31392; /* 0.1, -0.2, 9.81 */
    d->temp    = 2550;                                          /* 25.5 degC */
    set_pin(cs, csPin, 1);
    g_sims[g_nsims++] = d;
}

static bool is_status(uint8_t a) { return a >= SCH16T_REG_STAT_SUM && a <= SCH16T_REG_STAT_ACC_Z; }
static bool is_data(uint8_t a)   { return a >= SCH16T_REG_RATE_X1 && a <= SCH16T_REG_TEMP; }
static bool is_ctrl(uint8_t a)
{
    return (a >= SCH16T_REG_CTRL_FILT_RATE && a <= SCH16T_REG_CTRL_ACC3) ||
           (a >= SCH16T_REG_CTRL_USER_IF && a <= SCH16T_REG_CTRL_RESET);
}
static bool is_id(uint8_t a)     { return a >= SCH16T_REG_ASIC_ID && a <= SCH16T_REG_SN_ID3; }
static bool is_counter(uint8_t a){ return a >= SCH16T_REG_RATE_DCNT && a <= SCH16T_REG_FREQ_CNTR; }

static uint64_t make_resp(SimDev *d, uint8_t addr, uint32_t data20, unsigned s, int ce, int ids, bool sensor)
{
    if (d->wrongEchoNext) { d->wrongEchoNext = 0; addr = (uint8_t)(addr + 1); }
    uint64_t f = ((uint64_t)(sensor ? 1 : 0) << 47) | ((uint64_t)addr << 37) |
                 ((uint64_t)(ids & 1) << 36) | ((uint64_t)(ce & 1) << 35) |
                 ((uint64_t)(s & 3) << 33) | ((uint64_t)(data20 & 0xFFFFF) << 8);
    f |= crc_ref(f);
    if (d->corruptNextCrc) { d->corruptNextCrc = 0; f ^= 0x01; }
    return f;
}

static void sim_reset(SimDev *d, uint32_t quietMs)
{
    sim_defaults(d);
    d->respondAfter = g_tick + quietMs;
    d->pendingValid = false;
}

static uint32_t sim_value(SimDev *d, uint8_t a)
{
    switch (a) {
    case SCH16T_REG_RATE_X1: case SCH16T_REG_RATE_X2: return (uint32_t)d->rate[0];
    case SCH16T_REG_RATE_Y1: case SCH16T_REG_RATE_Y2: return (uint32_t)d->rate[1];
    case SCH16T_REG_RATE_Z1: case SCH16T_REG_RATE_Z2: return (uint32_t)d->rate[2];
    case SCH16T_REG_ACC_X1: case SCH16T_REG_ACC_X2: case SCH16T_REG_ACC_X3: return (uint32_t)d->acc[0];
    case SCH16T_REG_ACC_Y1: case SCH16T_REG_ACC_Y2: case SCH16T_REG_ACC_Y3: return (uint32_t)d->acc[1];
    case SCH16T_REG_ACC_Z1: case SCH16T_REG_ACC_Z2: case SCH16T_REG_ACC_Z3: return (uint32_t)d->acc[2];
    case SCH16T_REG_TEMP: return (uint32_t)((int32_t)d->temp * 16);   /* 16 bits in the top of 20 */
    default: return 0;
    }
}

static uint64_t sim_read(SimDev *d, uint8_t a)
{
    if (is_data(a)) {
        unsigned s = (d->mode != M_EOI) ? 3U : 0U;
        int ids = 0;
        if (d->mode == M_EOI) {
            if (d->satNext) { d->satNext = 0; s = 2; }
            if (d->errNext) { d->errNext = 0; s = 1; }
            if (d->idsNext) { d->idsNext = 0; ids = 1; }
        }
        if (a == SCH16T_REG_RATE_X2 && d->dry) {     /* first decimated read clears DRY */
            d->dry = false;
            if (d->dryPort) set_pin(d->dryPort, d->dryPin, 0);
        }
        return make_resp(d, a, sim_value(d, a), s, 0, ids, true);
    }
    unsigned s = (d->mode != M_EOI) ? 3U : 0U;
    if (is_status(a)) {
        uint16_t v;
        bool settled = d->mode != M_LPM && (g_tick - d->enabledAt) >= 250;
        if (!settled) {
            v = 0x0000;                               /* undefined while starting */
        } else if (d->latched[a]) {
            v = 0xFFFE;
            d->latched[a] = false;                    /* read clears the flag */
        } else {
            v = 0xFFFF;
        }
        if (d->stuckStatusReg == a)
            v = 0xFFF0;
        return make_resp(d, a, v, s, 0, 0, false);
    }
    if (is_ctrl(a) || is_counter(a))
        return make_resp(d, a, d->ctrl[a], s, 0, 0, false);
    if (a == SCH16T_REG_ASIC_ID)
        return make_resp(d, a, 0x0021, s, 0, 0, false);
    if (a == SCH16T_REG_COMP_ID)
        return make_resp(d, a, 0x0023, s, 0, 0, false);
    if (is_id(a))
        return make_resp(d, a, 0x1234, s, 0, 0, false);
    return make_resp(d, a, 0, s, 1, 0, false);       /* unused address */
}

static bool no_latched(const SimDev *d)
{
    for (int a = SCH16T_REG_STAT_SUM; a <= SCH16T_REG_STAT_ACC_Z; a++)
        if (d->latched[a])
            return false;
    return true;
}

static uint64_t sim_write(SimDev *d, uint8_t a, uint16_t v)
{
    if (a == SCH16T_REG_CTRL_RESET) {                 /* allowed even after EOI */
        if ((v & 0xF) == 0xA) {
            d->softResets++;
            sim_reset(d, SCH16T_RESET_MS);
            return 0;
        }
        return make_resp(d, a, 0, 0, 0, 0, false);
    }
    if (d->mode == M_EOI || !is_ctrl(a))              /* locked, read-only or unused */
        return make_resp(d, a, 0, 0, 1, 0, false);
    if (d->ceNextWrite) {
        d->ceNextWrite = 0;
        return make_resp(d, a, 0, 0, 1, 0, false);
    }
    if (d->ignoreWriteReg == a)
        return make_resp(d, a, 0, 0, 0, 0, false);

    if (a == SCH16T_REG_CTRL_MODE) {
        if ((v & SCH16T_MODE_EN_SENSOR) && d->mode == M_LPM) {
            d->mode = M_ENABLED;
            d->enabledAt = g_tick;
            for (int r = SCH16T_REG_STAT_SUM; r <= SCH16T_REG_STAT_ACC_Z; r++)
                d->latched[r] = true;                 /* start-up flags */
        }
        if (v & SCH16T_MODE_EOI) {
            /* data sheet: EOI only when common status shows no errors */
            if (d->mode == M_ENABLED && (g_tick - d->enabledAt) >= 250 && no_latched(d))
                d->mode = M_EOI;
            else
                d->eoiRejected++;
        }
        d->ctrl[a] = (uint16_t)(d->mode == M_EOI ? 3 : (d->mode == M_ENABLED ? 1 : 0));
    } else {
        d->ctrl[a] = v;
    }
    return make_resp(d, a, 0, 0, 0, 0, false);
}

/** One 48-bit frame with this device selected. */
static uint64_t sim_frame(SimDev *d, uint64_t mosi)
{
    if (d->nlog < (int)(sizeof(d->log) / sizeof(d->log[0])))
        d->log[d->nlog++] = mosi;
    d->frames++;
    if (!d->present)
        return FRAME_MASK;                            /* MISO pulled up */
    if (d->rstLow || (int32_t)(g_tick - d->respondAfter) < 0) {
        d->ignored++;
        return FRAME_MASK;                            /* not listening: High-Z */
    }
    if (crc_ref(mosi) != (uint8_t)(mosi & 0xFF)) { d->badCrcIn++; return FRAME_MASK; }
    if (((mosi >> 35) & 1U) != 1U)               { d->badFt++;    return FRAME_MASK; }

    uint64_t out = d->pendingValid ? d->pending : 0x123456789ABCULL;  /* undefined */
    uint8_t a = (uint8_t)(mosi >> 38);
    bool wr = ((mosi >> 37) & 1U) != 0U;
    uint16_t v = (uint16_t)(mosi >> 8);

    d->pending = wr ? sim_write(d, a, v) : sim_read(d, a);
    if (!(wr && a == SCH16T_REG_CTRL_RESET && (v & 0xF) == 0xA))
        d->pendingValid = true;
    return out;
}

static void sim_tick_all(void)
{
    for (int i = 0; i < g_nsims; i++) {
        SimDev *d = g_sims[i];
        bool dryOn = (d->ctrl[SCH16T_REG_CTRL_USER_IF] & SCH16T_USER_IF_DRY_EN) && d->mode == M_EOI;
        if (dryOn && !d->dryStopped) {
            d->dry = true;                            /* new decimated sample */
            if (d->dryPort) set_pin(d->dryPort, d->dryPin, 1);
        }
    }
}

/* ------------------------------------------------------------------------
 * Fake HAL
 * ------------------------------------------------------------------------ */
typedef struct {
    SPI_HandleTypeDef *hspi;
    const uint8_t *tx;
    uint8_t *rx;
    bool active;
} Xfer;

static Xfer g_xfer[2];
static bool g_stuck, g_spiErrorNext;
static int g_csViolations, g_starts, g_sizeErrors;

static SimDev *selected(int bus, int *count)
{
    SimDev *sel = NULL;
    *count = 0;
    for (int i = 0; i < g_nsims; i++) {
        if (g_sims[i]->bus == bus && get_pin(g_sims[i]->csPort, g_sims[i]->csPin) == 0) {
            sel = g_sims[i];
            (*count)++;
        }
    }
    return sel;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive_IT(SPI_HandleTypeDef *hspi, const uint8_t *pTxData,
                                             uint8_t *pRxData, uint16_t Size)
{
    int n;
    if (hspi->State != HAL_SPI_STATE_READY)
        return HAL_BUSY;
    if (Size != 6)
        g_sizeErrors++;
    SimDev *d = selected(hspi->bus, &n);
    if (n != 1)
        g_csViolations++;                            /* exactly one CS must be low */
    else if (!d->csWentHigh)
        g_csViolations++;                            /* CS must rise between frames */
    else
        d->csWentHigh = false;
    hspi->State = HAL_SPI_STATE_BUSY_TX_RX;
    g_xfer[hspi->bus] = (Xfer){ hspi, pTxData, pRxData, true };
    g_starts++;
    return HAL_OK;
}

HAL_SPI_StateTypeDef HAL_SPI_GetState(const SPI_HandleTypeDef *hspi) { return hspi->State; }

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState)
{
    int old = get_pin(GPIOx, GPIO_Pin);
    set_pin(GPIOx, GPIO_Pin, PinState == GPIO_PIN_SET);

    for (int i = 0; i < g_nsims; i++) {
        SimDev *d = g_sims[i];
        if (d->csPort == GPIOx && d->csPin == GPIO_Pin && PinState == GPIO_PIN_SET) {
            if (g_xfer[d->bus].active && old == 0)
                g_csViolations++;                    /* CS raised mid-frame */
            d->csWentHigh = true;
        }
        if (d->rstPort == GPIOx && d->rstPin == GPIO_Pin) {
            if (PinState == GPIO_PIN_RESET && !d->rstLow) {
                d->rstLow = true;
                d->rstLowAt = g_tick;
            } else if (PinState == GPIO_PIN_SET && d->rstLow) {
                d->rstLow = false;
                if (g_tick - d->rstLowAt >= SCH16T_RESET_MS) {  /* long enough: chip resets */
                    d->hwResets++;
                    sim_reset(d, 10);
                }
            }
        }
    }
}

static int g_pinReads;                               /* GPIO polls by the driver */

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    g_pinReads++;
    return get_pin(GPIOx, GPIO_Pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

uint32_t HAL_GetTick(void) { return g_tick; }

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, const uint8_t *pTxData,
                                          uint8_t *pRxData, uint16_t Size, uint32_t Timeout)
{
    (void)hspi; (void)pTxData; (void)pRxData; (void)Size; (void)Timeout;
    g_blocking++;
    return HAL_ERROR;
}

void HAL_Delay(uint32_t Delay) { (void)Delay; g_blocking++; }

/** Deliver finished transfers (the SPI interrupt), unless interrupts are off. */
static void sim_irq(void)
{
    for (int guard = 0; guard < 1000; guard++) {
        bool any = false;
        for (int b = 0; b < 2; b++) {
            Xfer *x = &g_xfer[b];
            if (!x->active || mock_primask != 0U || g_stuck)
                continue;
            int n;
            SimDev *d = selected(b, &n);
            uint64_t mosi = 0, miso = FRAME_MASK;
            for (int i = 0; i < 6; i++)
                mosi = (mosi << 8) | x->tx[i];
            if (n == 1)
                miso = sim_frame(d, mosi);
            else
                g_csViolations++;
            for (int i = 0; i < 6; i++)
                x->rx[i] = (uint8_t)(miso >> (40 - 8 * i));
            x->active = false;
            x->hspi->State = HAL_SPI_STATE_READY;
            if (g_spiErrorNext) {
                g_spiErrorNext = false;
                HAL_SPI_ErrorCallback(x->hspi);
            } else {
                HAL_SPI_TxRxCpltCallback(x->hspi);
            }
            any = true;
        }
        if (!any)
            return;
    }
}

/* ------------------------------------------------------------------------
 * Main-loop simulation
 * ------------------------------------------------------------------------ */
static SCH16T_HandleTypeDef *g_loop[4];      /* handles the "main loop" processes */
static int g_nloop;
static SCH16T_HandleTypeDef *g_tickers[4];   /* handles on the 100 Hz "TIM6" */
static int g_ntickers;
static bool g_harness;                       /* bring-up test on the 100 Hz timer */
static int g_timerIrqs;

static void step_ms(void)
{
    if (g_tick % 10U == 0U && (g_ntickers > 0 || g_harness)) {   /* TIM6, 100 Hz */
        g_timerIrqs++;
        for (int i = 0; i < g_ntickers; i++)
            SCH16T_TimerTick(g_tickers[i]);
        if (g_harness)
            (void)SCH16T_Test_TimerTick();
        sim_irq();
    }
    for (int rep = 0; rep < 3; rep++) {
        sim_irq();
        for (int i = 0; i < g_nloop; i++)
            SCH16T_Process(g_loop[i]);
        sim_irq();
    }
    g_tick++;
    sim_tick_all();
}

static uint32_t run_until_idle(SCH16T_HandleTypeDef *h, uint32_t maxMs)
{
    uint32_t t0 = g_tick;
    sim_irq();
    while (SCH16T_IsBusy(h) && g_tick - t0 < maxMs)
        step_ms();
    return g_tick - t0;
}

static void run_ms(uint32_t ms) { while (ms--) step_ms(); }

/* ------------------------------------------------------------------------
 * Fixtures
 * ------------------------------------------------------------------------ */
static SPI_HandleTypeDef hspi1, hspi2;
static SCH16T_HandleTypeDef hA, hB;
static SimDev simA, simB;

static void spi_setup(SPI_HandleTypeDef *h, int bus)
{
    memset(h, 0, sizeof(*h));
    h->bus = bus;
    h->State = HAL_SPI_STATE_READY;
    h->Init.Mode = SPI_MODE_MASTER;
    h->Init.DataSize = SPI_DATASIZE_8BIT;
    h->Init.CLKPolarity = SPI_POLARITY_LOW;
    h->Init.CLKPhase = SPI_PHASE_1EDGE;
    h->Init.FirstBit = SPI_FIRSTBIT_MSB;
}

static void fresh_world(void)
{
    if (SCH16T_IsBusy(&hA) || SCH16T_IsBusy(&hB))
        printf("  (fixture: handle still busy)\n");
    (void)SCH16T_DeInit(&hA);
    (void)SCH16T_DeInit(&hB);
    memset(&hA, 0, sizeof(hA));
    memset(&hB, 0, sizeof(hB));
    memset(g_xfer, 0, sizeof(g_xfer));
    memset(g_pin, 0, sizeof(g_pin));
    g_nsims = 0;
    g_nloop = 0;
    g_ntickers = 0;
    g_harness = false;
    g_stuck = g_spiErrorNext = false;
    g_csViolations = g_sizeErrors = 0;
    spi_setup(&hspi1, 0);
    spi_setup(&hspi2, 1);
}

static void handle_setup(SCH16T_HandleTypeDef *h, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs, uint16_t csPin)
{
    h->hspi = spi;
    h->csPort = cs;
    h->csPin = csPin;
    h->gyroFilter = SCH16T_FILTER_30HZ;
    h->accFilter = SCH16T_FILTER_13HZ;
    h->decimation = SCH16T_DEC_738HZ;
    g_loop[g_nloop++] = h;
}

static bool log_has(const SimDev *d, uint64_t frame)
{
    for (int i = 0; i < d->nlog; i++)
        if (d->log[i] == frame)
            return true;
    return false;
}

static SCH16T_Error err_of(SCH16T_HandleTypeDef *h, uint8_t *reg)
{
    uint8_t r = 0;
    SCH16T_Error e = SCH16T_GetError(h, &r);
    if (reg) *reg = r;
    return e;
}

/** Standard setup: one sensor on SPI1, initialised. */
static void init_one(void)
{
    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    handle_setup(&hA, &hspi1, &PORTA, 1U << 4);
    (void)SCH16T_Init(&hA);
    (void)run_until_idle(&hA, 1500);
}

/* ------------------------------------------------------------------------
 * Tests
 * ------------------------------------------------------------------------ */
static void test_crc_reference(void)
{
    printf("CRC reference vs data sheet examples\n");
    CHECK(crc_ref(0x0D68000001D3ULL) == 0xD3, "EN_SENSOR frame");
    CHECK(crc_ref(0x0D680000038DULL) == 0x8D, "EOI frame");
    CHECK(crc_ref(0x80200FFE00ADULL) == 0xAD, "rate response frame");
}

static void test_init_ok(void)
{
    printf("Init: soft reset, settings, EN_SENSOR, EOI, checks\n");
    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    handle_setup(&hA, &hspi1, &PORTA, 1U << 4);

    uint32_t t0 = g_tick;
    CHECK(SCH16T_Init(&hA) == SCH16T_OK, "Init start");
    CHECK(SCH16T_IsBusy(&hA), "busy after start");
    CHECK(simA.frames == 0, "no frame before the power-up wait");
    CHECK(SCH16T_Init(&hA) == SCH16T_BUSY, "second start refused while busy");
    uint32_t ms = run_until_idle(&hA, 1500);
    uint8_t reg;
    SCH16T_Error e = err_of(&hA, &reg);

    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK, "result %d err %d reg 0x%02X", SCH16T_GetResult(&hA), e, reg);
    CHECK(SCH16T_IsReady(&hA), "ready");
    CHECK(ms >= 755 && ms <= 780, "took %u ms (expected ~760)", (unsigned)ms);
    CHECK(simA.mode == M_EOI, "sensor in EOI (mode %d)", simA.mode);
    CHECK(simA.softResets == 1, "one soft reset (%d)", simA.softResets);
    CHECK(simA.eoiRejected == 0, "EOI accepted first time (%d rejections)", simA.eoiRejected);
    CHECK(simA.ignored == 0, "no frame sent while the sensor was not listening (%d)", simA.ignored);
    CHECK(simA.badCrcIn == 0 && simA.badFt == 0, "all requests had good CRC and 48-bit type");
    CHECK(log_has(&simA, 0x0D68000001D3ULL), "EN_SENSOR frame matches the data sheet");
    CHECK(log_has(&simA, 0x0D680000038DULL), "EOI frame matches the data sheet");
    CHECK(simA.ctrl[SCH16T_REG_CTRL_FILT_RATE] == 0x049, "gyro filter 30 Hz on X/Y/Z (0x%03X)", simA.ctrl[0x25]);
    CHECK(simA.ctrl[SCH16T_REG_CTRL_FILT_ACC12] == 0x092, "acc filter 13 Hz (0x%03X)", simA.ctrl[0x26]);
    CHECK(simA.ctrl[SCH16T_REG_CTRL_FILT_ACC3] == 0x092, "acc3 filter 13 Hz");
    CHECK(simA.ctrl[SCH16T_REG_CTRL_RATE] == 0x1324, "rate range 300 + 738 Hz decimation (0x%04X)", simA.ctrl[0x28]);
    CHECK(simA.ctrl[SCH16T_REG_CTRL_ACC12] == 0x1324, "acc range 80 + 738 Hz decimation");
    CHECK(simA.ctrl[SCH16T_REG_CTRL_USER_IF] == 0x200C, "CTRL_USER_IF untouched without DRY pin");
    CHECK(SCH16T_GetCompId(&hA) == 0x23 && SCH16T_GetAsicId(&hA) == 0x21, "IDs 0x%X 0x%X",
          SCH16T_GetCompId(&hA), SCH16T_GetAsicId(&hA));
    SCH16T_StatusRegs st;
    SCH16T_GetStatus(&hA, &st);
    CHECK(st.sum == 0xFFFF && st.acc[2] == 0xFFFF, "status after Init all 0xFFFF");
    CHECK(get_pin(&PORTA, 1U << 4) == 1, "CS high when idle");
    CHECK(g_csViolations == 0 && g_sizeErrors == 0, "CS discipline (%d) and frame size", g_csViolations);
    (void)t0;
}

static void test_read(void)
{
    printf("StartRead: values, conversion, sample count\n");
    init_one();
    SCH16T_Data d;
    int before = simA.frames;
    CHECK(SCH16T_StartRead(&hA, 5) == SCH16T_OK, "start");
    (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK, "result %d err %d", SCH16T_GetResult(&hA), err_of(&hA, NULL));
    CHECK(simA.frames - before == 8, "8 frames per read (%d)", simA.frames - before);
    CHECK(SCH16T_DataReady(&hA), "data ready");
    CHECK(SCH16T_GetData(&hA, &d), "got data");
    CHECK(!SCH16T_GetData(&hA, &d), "no second copy of the same sample");
    CHECK(d.rate[0] == 2400 && d.rate[1] == -800 && d.rate[2] == 3200, "rate %ld %ld %ld",
          (long)d.rate[0], (long)d.rate[1], (long)d.rate[2]);
    CHECK(d.acc[0] == 320 && d.acc[1] == -640 && d.acc[2] == 31392, "acc");
    CHECK(d.temp == 2550, "temp %d", d.temp);
    CHECK(fabsf(SCH16T_RateToDps(d.rate[0]) - 1.5f) < 1e-6f, "1.5 deg/s");
    CHECK(fabsf(SCH16T_RateToDps(d.rate[1]) + 0.5f) < 1e-6f, "-0.5 deg/s");
    CHECK(fabsf(SCH16T_AccToMps2(d.acc[2]) - 9.81f) < 1e-4f, "9.81 m/s^2");
    CHECK(fabsf(SCH16T_TempToDegC(d.temp) - 25.5f) < 1e-4f, "25.5 degC");
    CHECK(!d.saturated, "not saturated");

    /* negative full-scale-ish and extreme values */
    simA.rate[0] = -524288; simA.rate[1] = 524287; simA.temp = -1234;
    (void)SCH16T_StartRead(&hA, 5);
    (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetData(&hA, &d) && d.rate[0] == -524288 && d.rate[1] == 524287 && d.temp == -1234,
          "20-bit limits and negative temperature");
    CHECK(hA.sampleCount == 2, "sample count %lu", (unsigned long)hA.sampleCount);

    /* status read */
    CHECK(SCH16T_ReadStatus(&hA) == SCH16T_OK, "status start");
    (void)run_until_idle(&hA, 20);
    SCH16T_StatusRegs st;
    SCH16T_GetStatus(&hA, &st);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK && st.com == 0xFFFF && st.rate[1] == 0xFFFF, "status read");
    CHECK(simA.badCrcIn == 0 && g_csViolations == 0, "clean frames");
}

static void test_faults_in_reads(void)
{
    printf("Read faults: CRC, echo, sensor error, IDS, saturation\n");
    init_one();
    SCH16T_Data d;
    uint8_t reg;

    simA.corruptNextCrc = 1;
    (void)SCH16T_StartRead(&hA, 5); (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_ERROR && err_of(&hA, &reg) == SCH16T_ERR_CRC &&
          reg == SCH16T_REG_RATE_X2, "CRC error on RATE_X2 (err %d reg 0x%02X)", err_of(&hA, NULL), reg);
    CHECK(!SCH16T_DataReady(&hA), "no data from a failed read");
    CHECK(get_pin(&PORTA, 1U << 4) == 1, "CS high after error");

    (void)SCH16T_StartRead(&hA, 5); (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK, "next read OK after a CRC error");

    simA.wrongEchoNext = 1;
    (void)SCH16T_StartRead(&hA, 5); (void)run_until_idle(&hA, 20);
    CHECK(err_of(&hA, &reg) == SCH16T_ERR_FRAME, "wrong register echo -> FRAME (%d)", err_of(&hA, NULL));

    simA.errNext = 1;
    (void)SCH16T_StartRead(&hA, 5); (void)run_until_idle(&hA, 20);
    CHECK(err_of(&hA, &reg) == SCH16T_ERR_SENSOR, "S=01 -> SENSOR error");

    simA.idsNext = 1;
    (void)SCH16T_StartRead(&hA, 5); (void)run_until_idle(&hA, 20);
    CHECK(err_of(&hA, &reg) == SCH16T_ERR_SENSOR, "IDS -> SENSOR error");

    simA.satNext = 1;
    (void)SCH16T_StartRead(&hA, 5); (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK && SCH16T_GetData(&hA, &d) && d.saturated,
          "saturation reported in data, not an error");
    (void)SCH16T_StartRead(&hA, 5); (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetData(&hA, &d) && !d.saturated, "saturation flag clears on the next read");
}

static void test_init_faults(void)
{
    uint8_t reg;
    uint32_t ms;

    printf("Init faults: no sensor, stuck status, readback, rejected write\n");
    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    simA.present = false;
    handle_setup(&hA, &hspi1, &PORTA, 1U << 4);
    (void)SCH16T_Init(&hA);
    ms = run_until_idle(&hA, 1500);
    CHECK(err_of(&hA, &reg) == SCH16T_ERR_NO_RESPONSE && reg == SCH16T_REG_COMP_ID,
          "no sensor -> NO_RESPONSE on COMP_ID (err %d reg 0x%02X)", err_of(&hA, NULL), reg);
    CHECK(ms < 520, "found out after %u ms, before the long waits", (unsigned)ms);
    CHECK(!SCH16T_IsReady(&hA), "not ready");
    CHECK(SCH16T_StartRead(&hA, 5) == SCH16T_ERROR && err_of(&hA, NULL) == SCH16T_ERR_NOT_READY,
          "StartRead refused before a good Init");

    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    simA.stuckStatusReg = SCH16T_REG_STAT_RATE_Y;
    handle_setup(&hA, &hspi1, &PORTA, 1U << 4);
    (void)SCH16T_Init(&hA);
    (void)run_until_idle(&hA, 1500);
    CHECK(err_of(&hA, &reg) == SCH16T_ERR_INIT_STATUS && reg == SCH16T_REG_STAT_RATE_Y,
          "bad status register -> INIT_STATUS 0x%02X", reg);

    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    simA.ignoreWriteReg = SCH16T_REG_CTRL_FILT_RATE;
    handle_setup(&hA, &hspi1, &PORTA, 1U << 4);
    (void)SCH16T_Init(&hA);
    (void)run_until_idle(&hA, 1500);
    CHECK(err_of(&hA, &reg) == SCH16T_ERR_READBACK && reg == SCH16T_REG_CTRL_FILT_RATE,
          "lost write -> READBACK 0x%02X", reg);

    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    simA.ceNextWrite = 1;
    handle_setup(&hA, &hspi1, &PORTA, 1U << 4);
    (void)SCH16T_Init(&hA);
    (void)run_until_idle(&hA, 1500);
    CHECK(err_of(&hA, &reg) == SCH16T_ERR_COMMAND && reg == SCH16T_REG_CTRL_FILT_RATE,
          "rejected write -> COMMAND 0x%02X (err %d)", reg, err_of(&hA, NULL));

    printf("Init refused: bad settings, wrong SPI mode\n");
    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    handle_setup(&hA, &hspi1, &PORTA, 1U << 4);
    hA.gyroFilter = 6;
    CHECK(SCH16T_Init(&hA) == SCH16T_ERROR && err_of(&hA, NULL) == SCH16T_ERR_PARAM, "reserved filter code");
    hA.gyroFilter = SCH16T_FILTER_BYPASS;
    hA.decimation = 5;
    CHECK(SCH16T_Init(&hA) == SCH16T_ERROR && err_of(&hA, NULL) == SCH16T_ERR_PARAM, "bad decimation");
    hA.decimation = 0;
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    CHECK(SCH16T_Init(&hA) == SCH16T_ERROR && err_of(&hA, NULL) == SCH16T_ERR_SPI_CONFIG, "SPI mode 1");
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.DataSize = SPI_DATASIZE_16BIT;
    CHECK(SCH16T_Init(&hA) == SCH16T_ERROR && err_of(&hA, NULL) == SCH16T_ERR_SPI_CONFIG, "16-bit SPI");
    CHECK(simA.frames == 0 && !SCH16T_IsBusy(&hA), "nothing sent");
    SCH16T_HandleTypeDef empty = {0};
    CHECK(SCH16T_Init(&empty) == SCH16T_ERROR && err_of(&empty, NULL) == SCH16T_ERR_PARAM, "no SPI handle");
    CHECK(SCH16T_Init(NULL) == SCH16T_ERROR, "NULL handle");
}

static void test_dry_and_reset_pin(void)
{
    SCH16T_Data d;
    uint8_t reg;

    printf("DRY pin: enabled at Init, StartRead waits for it, timeout\n");
    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    simA.dryPort = &PORTB; simA.dryPin = 1U << 2;
    handle_setup(&hA, &hspi1, &PORTA, 1U << 4);
    hA.dryPort = &PORTB; hA.dryPin = 1U << 2;
    (void)SCH16T_Init(&hA);
    (void)run_until_idle(&hA, 1500);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK, "Init with DRY (err %d)", err_of(&hA, NULL));
    CHECK(simA.ctrl[SCH16T_REG_CTRL_USER_IF] == 0x202C, "DRY enabled, other bits kept (0x%04X)",
          simA.ctrl[SCH16T_REG_CTRL_USER_IF]);

    run_ms(2);
    CHECK(get_pin(&PORTB, 1U << 2) == 1, "DRY high with new data");
    (void)SCH16T_StartRead(&hA, 5);
    (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK && SCH16T_GetData(&hA, &d), "read with DRY");

    simA.dryStopped = true;
    simA.dry = false;
    set_pin(&PORTB, 1U << 2, 0);
    int before = simA.frames;
    CHECK(SCH16T_StartRead(&hA, 5) == SCH16T_OK, "start waits for DRY");
    uint32_t ms = run_until_idle(&hA, 50);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_TIMEOUT && err_of(&hA, &reg) == SCH16T_ERR_TIMEOUT,
          "no DRY -> TIMEOUT");
    CHECK(ms >= 6 && ms <= 8, "after %u ms", (unsigned)ms);
    CHECK(simA.frames == before, "no frame sent while waiting for DRY");

    simA.dryStopped = false;
    run_ms(1);
    (void)SCH16T_StartRead(&hA, 5);
    run_ms(0);
    (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK, "DRY back: read OK");

    printf("EXTRESN pin instead of soft reset\n");
    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    simA.rstPort = &PORTC; simA.rstPin = 1U << 0;
    handle_setup(&hA, &hspi1, &PORTA, 1U << 4);
    hA.resetPort = &PORTC; hA.resetPin = 1U << 0;
    (void)SCH16T_Init(&hA);
    CHECK(get_pin(&PORTC, 1U << 0) == 0, "reset pin pulled low at once");
    ms = run_until_idle(&hA, 1500);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK, "Init with reset pin (err %d)", err_of(&hA, NULL));
    CHECK(simA.hwResets == 1 && simA.softResets == 0, "pin reset used (%d hw, %d soft)",
          simA.hwResets, simA.softResets);
    CHECK(get_pin(&PORTC, 1U << 0) == 1, "reset pin released");
    CHECK(ms >= 505 && ms <= 530, "no separate power-up wait: %u ms", (unsigned)ms);

    printf("Init again on a running sensor (soft reset is allowed after EOI)\n");
    init_one();
    (void)SCH16T_StartRead(&hA, 5); (void)run_until_idle(&hA, 20);
    (void)SCH16T_Init(&hA);
    (void)run_until_idle(&hA, 1500);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK && simA.softResets == 2, "re-Init OK (err %d)",
          err_of(&hA, NULL));
    (void)SCH16T_StartRead(&hA, 5); (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK, "reads after re-Init");
}

static void test_bus_sharing(void)
{
    SCH16T_Data a, b;

    printf("Two sensors on one SPI, separate CS\n");
    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    sim_power_on(&simB, 0, &PORTA, 1U << 5);
    simB.rate[0] = -1600; simB.rate[1] = 7; simB.rate[2] = 0; simB.temp = 3000;
    handle_setup(&hA, &hspi1, &PORTA, 1U << 4);
    handle_setup(&hB, &hspi1, &PORTA, 1U << 5);
    (void)SCH16T_Init(&hA);
    (void)SCH16T_Init(&hB);
    for (int i = 0; i < 1500 && (SCH16T_IsBusy(&hA) || SCH16T_IsBusy(&hB)); i++)
        step_ms();
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK && SCH16T_GetResult(&hB) == SCH16T_OK, "both Init OK (%d %d)",
          err_of(&hA, NULL), err_of(&hB, NULL));
    for (int k = 0; k < 20; k++) {
        (void)SCH16T_StartRead(&hA, 5);
        (void)SCH16T_StartRead(&hB, 5);
        for (int i = 0; i < 20 && (SCH16T_IsBusy(&hA) || SCH16T_IsBusy(&hB)); i++)
            step_ms();
    }
    CHECK(SCH16T_GetData(&hA, &a) && SCH16T_GetData(&hB, &b), "both read");
    CHECK(a.rate[0] == 2400 && b.rate[0] == -1600 && b.rate[1] == 7 && b.temp == 3000 && a.temp == 2550,
          "each handle got its own sensor's data");
    CHECK(hA.sampleCount == 20 && hB.sampleCount == 20, "20 reads each (%lu, %lu)",
          (unsigned long)hA.sampleCount, (unsigned long)hB.sampleCount);
    CHECK(g_csViolations == 0, "never two CS low, never a frame without CS (%d)", g_csViolations);

    printf("SPI busy with another device; its completion is not taken\n");
    init_one();
    hspi1.State = HAL_SPI_STATE_BUSY_TX_RX;          /* someone else's transfer */
    CHECK(SCH16T_StartRead(&hA, 10) == SCH16T_OK, "start while SPI busy");
    run_ms(3);
    CHECK(SCH16T_IsBusy(&hA) && get_pin(&PORTA, 1U << 4) == 1, "waiting, CS kept high");
    hspi1.State = HAL_SPI_STATE_READY;
    CHECK(!SCH16T_SPI_TxRxCpltCallback(&hspi1), "other device's completion: not ours");
    CHECK(!SCH16T_SPI_ErrorCallback(&hspi1), "other device's error: not ours");
    CHECK(!SCH16T_SPI_TxRxCpltCallback(&hspi2), "other SPI: not ours");
    (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK, "read done once the SPI was free");

    printf("Stuck transfer, SPI error, busy, DeInit\n");
    init_one();
    g_stuck = true;
    (void)SCH16T_StartRead(&hA, 100);
    uint32_t ms = run_until_idle(&hA, 200);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_TIMEOUT && err_of(&hA, NULL) == SCH16T_ERR_TIMEOUT,
          "stuck transfer -> TIMEOUT");
    CHECK(ms >= 11 && ms <= 13, "watchdog after %u ms", (unsigned)ms);
    CHECK(get_pin(&PORTA, 1U << 4) == 1, "CS released");
    g_stuck = false;                                  /* "re-initialise the SPI" */
    g_xfer[0].active = false;
    hspi1.State = HAL_SPI_STATE_READY;

    g_spiErrorNext = true;
    (void)SCH16T_StartRead(&hA, 5); (void)run_until_idle(&hA, 20);
    CHECK(err_of(&hA, NULL) == SCH16T_ERR_SPI && SCH16T_GetResult(&hA) == SCH16T_ERROR, "SPI error");

    hspi1.State = HAL_SPI_STATE_BUSY_TX_RX;
    (void)SCH16T_StartRead(&hA, 5);
    CHECK(SCH16T_StartRead(&hA, 5) == SCH16T_BUSY && SCH16T_ReadStatus(&hA) == SCH16T_BUSY,
          "second start refused");
    CHECK(SCH16T_DeInit(&hA) == SCH16T_BUSY, "DeInit refused while busy");
    hspi1.State = HAL_SPI_STATE_READY;
    (void)run_until_idle(&hA, 20);
    CHECK(SCH16T_GetResult(&hA) == SCH16T_OK, "read OK");
    CHECK(SCH16T_DeInit(&hA) == SCH16T_OK && !SCH16T_IsReady(&hA), "DeInit");
    CHECK(SCH16T_StartRead(&hA, 5) == SCH16T_ERROR, "needs Init again after DeInit");
}

/* ------------------------------------------------------------------------
 * Timer mode: 100 readings per second, all from interrupts
 * ------------------------------------------------------------------------ */
static int g_cbCount;
static uint32_t g_cbTicks[4096];
static SCH16T_Data g_cbLast;
static int g_cbBad;

static void count_cb(SCH16T_HandleTypeDef *dev)
{
    SCH16T_Data d;
    if (mock_primask != 0U)
        g_cbBad++;                                     /* must not run with IRQs masked */
    if (!SCH16T_GetData(dev, &d)) {
        g_cbBad++;
        return;
    }
    if (g_cbCount < 4096)
        g_cbTicks[g_cbCount] = d.tick;
    g_cbCount++;
    g_cbLast = d;
}

static int samples_between(uint32_t from, uint32_t to)
{
    int n = 0;
    for (int i = 0; i < g_cbCount && i < 4096; i++)
        if (g_cbTicks[i] >= from && g_cbTicks[i] < to)
            n++;
    return n;
}

static void test_periodic(void)
{
    SCH16T_Stats st;

    printf("Timer mode: 100 Hz from TIM6, nothing in the main loop\n");
    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    simA.dryPort = &PORTB; simA.dryPin = 1U << 2;       /* DRY wired, but not needed */
    hA.hspi = &hspi1; hA.csPort = &PORTA; hA.csPin = 1U << 4;
    hA.dryPort = &PORTB; hA.dryPin = 1U << 2;
    hA.gyroFilter = SCH16T_FILTER_13HZ; hA.accFilter = SCH16T_FILTER_13HZ;
    hA.decimation = SCH16T_DEC_738HZ;
    hA.dataCallback = count_cb;
    g_cbCount = 0; g_cbBad = 0;

    CHECK(SCH16T_StartPeriodic(&hA) == SCH16T_OK, "StartPeriodic");
    CHECK(simA.frames == 0 && !SCH16T_IsBusy(&hA), "nothing happens before the first tick");
    g_tickers[g_ntickers++] = &hA;
    uint32_t t0 = g_tick;
    int pinReads0 = g_pinReads;
    run_ms(12000);

    CHECK(SCH16T_IsReady(&hA) && simA.softResets == 1, "Init ran by itself from the ticks");
    int n = samples_between(t0 + 2000, t0 + 12000);
    CHECK(n == 1000, "exactly 100 readings per second: %d in 10 s", n);
    for (uint32_t sec = 2; sec < 12; sec++) {
        int k = samples_between(t0 + sec * 1000, t0 + (sec + 1) * 1000);
        if (k != 100) { CHECK(k == 100, "second %u: %d readings", (unsigned)sec, k); break; }
    }
    SCH16T_GetStats(&hA, &st);
    CHECK(st.overruns == 0 && st.readErrors == 0 && st.restarts == 1, "no overruns/errors (%lu %lu %lu)",
          (unsigned long)st.overruns, (unsigned long)st.readErrors, (unsigned long)st.restarts);
    CHECK((int)st.samples == g_cbCount && g_cbBad == 0, "callback once per sample, in interrupt context");
    CHECK(g_cbLast.rate[0] == 2400 && g_cbLast.acc[2] == 31392 && g_cbLast.temp == 2550, "callback data correct");
    CHECK(g_pinReads == pinReads0, "no GPIO polling (%d pin reads)", g_pinReads - pinReads0);
    CHECK(g_nloop == 0, "main loop never called the driver");
    CHECK(simA.ctrl[SCH16T_REG_CTRL_FILT_RATE] == 0x092, "13 Hz filter set (0x%03X)", simA.ctrl[SCH16T_REG_CTRL_FILT_RATE]);
    CHECK(g_csViolations == 0, "clean SPI framing");

    printf("Timer mode: occasional bad reads don't restart the sensor\n");
    SCH16T_GetStats(&hA, &st);
    uint32_t r0 = st.restarts, e0 = st.readErrors;
    for (int k = 0; k < 20; k++) {
        simA.corruptNextCrc = 1;                         /* one bad read every 300 ms */
        run_ms(300);
    }
    SCH16T_GetStats(&hA, &st);
    CHECK(st.readErrors - e0 == 20 && st.restarts == r0, "20 single errors, no restart (%lu errors, %lu restarts)",
          (unsigned long)(st.readErrors - e0), (unsigned long)(st.restarts - r0));

    printf("Timer mode: sensor lost and back\n");
    simA.present = false;
    run_ms(200);
    SCH16T_GetStats(&hA, &st);
    CHECK(st.readErrors >= 10 && st.restarts == 2, "ten failed reads -> Init again (%lu errors, %lu restarts)",
          (unsigned long)st.readErrors, (unsigned long)st.restarts);
    run_ms(3500);
    SCH16T_GetStats(&hA, &st);
    CHECK(st.restarts >= 4 && st.restarts <= 6, "failed Init retried about once a second (%lu)",
          (unsigned long)st.restarts);
    simA.present = true;
    simA.respondAfter = g_tick;
    run_ms(3000);
    uint32_t t1 = g_tick;
    run_ms(2000);
    n = samples_between(t1, t1 + 2000);
    CHECK(SCH16T_IsReady(&hA) && n == 200, "back to 100 Hz (%d in 2 s)", n);

    printf("Timer mode: main loop calling Process too, and SPI briefly busy\n");
    g_loop[g_nloop++] = &hA;                            /* also from the main loop */
    hspi1.State = HAL_SPI_STATE_BUSY_TX_RX;             /* another device for 25 ms */
    run_ms(25);
    hspi1.State = HAL_SPI_STATE_READY;
    uint32_t t2 = g_tick;
    run_ms(3000);
    n = samples_between(t2 + 1000, t2 + 3000);
    CHECK(n == 200 && g_csViolations == 0, "still 100 Hz and clean (%d, %d)", n, g_csViolations);

    printf("Timer mode: stop, bad settings\n");
    SCH16T_StopPeriodic(&hA);
    run_ms(50);
    int c = g_cbCount;
    run_ms(500);
    CHECK(g_cbCount == c, "no reads after StopPeriodic");
    g_ntickers = 0;
    g_nloop = 0;

    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    hA.hspi = &hspi1; hA.csPort = &PORTA; hA.csPin = 1U << 4;
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    CHECK(SCH16T_StartPeriodic(&hA) == SCH16T_ERROR && SCH16T_GetError(&hA, NULL) == SCH16T_ERR_SPI_CONFIG,
          "wrong SPI mode refused");
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    g_tickers[g_ntickers++] = &hA;
    run_ms(100);
    CHECK(simA.frames == 0, "nothing sent after a refused start");
    g_ntickers = 0;
}

static void test_harness(void)
{
    extern volatile char sch16t_test_status[32];
    extern volatile float sch16t_gyro_bias_dps[3];
    extern volatile float sch16t_g_mps2;
    extern volatile uint32_t sch16t_errors, sch16t_restarts, sch16t_rate_hz, sch16t_overruns;
    extern volatile uint16_t sch16t_comp_id;

    printf("Bring-up test (sch16t_test.c) on the 100 Hz timer\n");
    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    simA.rate[0] = 80; simA.rate[1] = -32; simA.rate[2] = 16;     /* 0.05, -0.02, 0.01 deg/s */
    simA.acc[0] = 320; simA.acc[1] = -640; simA.acc[2] = 31328;   /* |g| ~ 9.80 */
    SCH16T_Test_Start(&hspi1, &PORTA, 1U << 4, NULL, 0);
    g_harness = true;
    int pinReads0 = g_pinReads;
    for (int i = 0; i < 3000 && strcmp((const char *)sch16t_test_status, "PASS (running)") != 0; i++)
        step_ms();
    CHECK(strcmp((const char *)sch16t_test_status, "PASS (running)") == 0, "status '%s'",
          (const char *)sch16t_test_status);
    CHECK(fabsf(sch16t_gyro_bias_dps[0] - 0.05f) < 1e-4f, "bias X %f", (double)sch16t_gyro_bias_dps[0]);
    CHECK(fabsf(sch16t_g_mps2 - 9.8f) < 0.01f, "|g| %f", (double)sch16t_g_mps2);
    CHECK(sch16t_comp_id == 0x23 && sch16t_errors == 0, "IDs shown, no errors");
    run_ms(3000);
    CHECK(sch16t_rate_hz == 100 && sch16t_overruns == 0, "sch16t_rate_hz shows %lu", (unsigned long)sch16t_rate_hz);
    CHECK(g_pinReads == pinReads0, "no polling");

    simA.present = false;                              /* unplugged */
    run_ms(150);
    CHECK(sch16t_restarts >= 2, "restarts Init after ten failed reads");
    run_ms(600);
    CHECK(strncmp((const char *)sch16t_test_status, "INIT FAIL e=05 r=0x3C", 21) == 0, "status '%s'",
          (const char *)sch16t_test_status);
    simA.present = true;
    simA.respondAfter = g_tick;
    for (int i = 0; i < 4000 && strcmp((const char *)sch16t_test_status, "PASS (running)") != 0; i++)
        step_ms();
    CHECK(strcmp((const char *)sch16t_test_status, "PASS (running)") == 0, "recovers when the sensor is back ('%s')",
          (const char *)sch16t_test_status);

    printf("Bring-up test flags a large gyro offset\n");
    g_harness = false;
    SCH16T_HandleTypeDef *th = SCH16T_Test_Handle();
    SCH16T_StopPeriodic(th);
    for (int i = 0; i < 100 && SCH16T_IsBusy(th); i++)
        step_ms();
    fresh_world();
    sim_power_on(&simA, 0, &PORTA, 1U << 4);
    simA.rate[1] = 3200;                               /* 2 deg/s at rest */
    SCH16T_Test_Start(&hspi1, &PORTA, 1U << 4, NULL, 0);
    g_harness = true;
    bool done = false;
    for (int i = 0; i < 3000 && !done; i++) {
        step_ms();
        done = strncmp((const char *)sch16t_test_status, "CHECK", 5) == 0 ||
               strncmp((const char *)sch16t_test_status, "PASS", 4) == 0;
    }
    CHECK(strcmp((const char *)sch16t_test_status, "CHECK: gyro offset") == 0, "status '%s'",
          (const char *)sch16t_test_status);
    g_harness = false;
    SCH16T_StopPeriodic(th);
    for (int i = 0; i < 100 && SCH16T_IsBusy(th); i++)
        step_ms();
    CHECK(SCH16T_DeInit(th) == SCH16T_OK, "harness handle released");
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    test_crc_reference();
    test_init_ok();
    test_read();
    test_faults_in_reads();
    test_init_faults();
    test_dry_and_reset_pin();
    test_bus_sharing();
    test_periodic();
    test_harness();

    CHECK(g_blocking == 0, "blocking HAL calls: %d", g_blocking);
    printf("  blocking HAL calls made by the driver and harness: %d\n", g_blocking);
    printf("%d checks, %d failures\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
