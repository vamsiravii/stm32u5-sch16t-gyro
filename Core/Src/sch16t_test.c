/**
 * @file    sch16t_test.c
 * @brief   SCH16T bring-up test at 100 Hz, all from interrupts — output via
 *          STM32CubeIDE Live Expressions
 *
 * Nothing runs in the main loop. A 100 Hz timer interrupt calls
 * SCH16T_Test_TimerTick(); each tick starts one read, the SPI interrupts
 * finish it, and the driver's data callback updates the values below.
 *
 *     SCH16T_Test_Start(&hspi1, GYRO_CS_GPIO_Port, GYRO_CS_Pin, NULL, 0);
 *     HAL_TIM_Base_Start_IT(&htim6);           // 100 Hz
 *
 *     void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
 *     {
 *         if (htim->Instance == TIM6)
 *             SCH16T_Test_TimerTick();
 *     }
 *
 * What it does
 *   1. Init (about 0.8 s), started by the first tick. On failure it shows
 *      the reason and tries again every second.
 *   2. Reads gyro, accel and temperature on every tick (100 per second
 *      with a 100 Hz timer); sch16t_rate_hz counts them each second.
 *      Ten failed reads in a row start Init again.
 *   3. Averages the first SCH16T_TEST_AVG samples: keep the board still for
 *      that second. PASS means the gyro offsets are small and the
 *      accelerometer sees 1 g.
 *
 * Live Expressions (Window -> Show View -> Live Expressions), add:
 *   sch16t_test_status     sch16t_rate_hz
 *   sch16t_gyro_dps        sch16t_acc_mps2        sch16t_temp_c
 *   sch16t_gyro_bias_dps   sch16t_g_mps2
 *   sch16t_samples         sch16t_errors          sch16t_restarts
 *   sch16t_overruns        sch16t_comp_id         sch16t_asic_id
 *   sch16t_last_error      sch16t_last_error_reg  sch16t_saturated
 * All names start with sch16t_ so they do not clash with other test
 * globals (e.g. the RM3100 test's test_status, single, cont, cmp).
 */

#include "sch16t_test.h"
#include <math.h>

/* Stationary-check settings (engineering choices) */
#define SCH16T_TEST_AVG            100U    /* samples: 1 s at 100 Hz          */
#define SCH16T_TEST_MAX_BIAS_DPS   1.0f    /* gyro offset limit (spec +/-0.3) */
#define SCH16T_TEST_G_MPS2         9.81f
#define SCH16T_TEST_G_TOL_MPS2     0.8f

/* =========================================================================
 * Live Expressions
 * ========================================================================= */
volatile char     sch16t_test_status[32] = "NOT STARTED";
volatile float    sch16t_gyro_dps[3];
volatile float    sch16t_acc_mps2[3];
volatile float    sch16t_temp_c;
volatile float    sch16t_gyro_bias_dps[3];
volatile float    sch16t_g_mps2;
volatile uint32_t sch16t_rate_hz;          /* readings in the last full second */
volatile uint32_t sch16t_samples;
volatile uint32_t sch16t_errors;
volatile uint32_t sch16t_restarts;
volatile uint32_t sch16t_overruns;
volatile uint16_t sch16t_comp_id;
volatile uint16_t sch16t_asic_id;
volatile int      sch16t_last_error;      /* SCH16T_Error value             */
volatile uint8_t  sch16t_last_error_reg;
volatile bool     sch16t_saturated;

/* =========================================================================
 * Internal state (touched only from the timer and SPI interrupts, which
 * share one priority)
 * ========================================================================= */
static SCH16T_HandleTypeDef s_dev;
static bool     s_started;
static bool     s_wasReady;
static bool     s_checkDone;
static uint32_t s_avgCount;
static float    s_sumRate[3];
static float    s_sumAcc[3];
static uint32_t s_windowStart;
static uint32_t s_windowCount;

static void set_status(const char *text)
{
    unsigned i = 0U;

    while (text[i] != '\0' && i < sizeof(sch16t_test_status) - 1U) {
        sch16t_test_status[i] = text[i];
        i++;
    }
    sch16t_test_status[i] = '\0';
}

/** "INIT FAIL e=NN r=0xRR" style text without printf. */
static void set_error_status(const char *prefix, SCH16T_Error err, uint8_t reg)
{
    static const char hex[] = "0123456789ABCDEF";
    char buf[32];
    unsigned i = 0U;

    while (prefix[i] != '\0' && i < 16U) {
        buf[i] = prefix[i];
        i++;
    }
    buf[i++] = ' '; buf[i++] = 'e'; buf[i++] = '=';
    buf[i++] = (char)('0' + ((unsigned)err / 10U) % 10U);
    buf[i++] = (char)('0' + (unsigned)err % 10U);
    buf[i++] = ' '; buf[i++] = 'r'; buf[i++] = '=';
    buf[i++] = '0'; buf[i++] = 'x';
    buf[i++] = hex[(reg >> 4) & 0xFU];
    buf[i++] = hex[reg & 0xFU];
    buf[i] = '\0';
    set_status(buf);

    sch16t_last_error     = (int)err;
    sch16t_last_error_reg = reg;
}

static void reset_check(void)
{
    s_checkDone = false;
    s_avgCount  = 0U;
    for (unsigned i = 0U; i < 3U; i++) {
        s_sumRate[i] = 0.0f;
        s_sumAcc[i]  = 0.0f;
    }
}

/** Add a sample to the stationary check; judge it when complete. */
static void stationary_check(const SCH16T_Data *d)
{
    if (s_checkDone)
        return;

    for (unsigned i = 0U; i < 3U; i++) {
        s_sumRate[i] += SCH16T_RateToDps(d->rate[i]);
        s_sumAcc[i]  += SCH16T_AccToMps2(d->acc[i]);
    }
    if (++s_avgCount < SCH16T_TEST_AVG)
        return;

    bool biasOk = true;
    float g2 = 0.0f;
    for (unsigned i = 0U; i < 3U; i++) {
        float bias = s_sumRate[i] / (float)SCH16T_TEST_AVG;
        float acc  = s_sumAcc[i] / (float)SCH16T_TEST_AVG;
        sch16t_gyro_bias_dps[i] = bias;
        if (fabsf(bias) > SCH16T_TEST_MAX_BIAS_DPS)
            biasOk = false;
        g2 += acc * acc;
    }
    sch16t_g_mps2 = sqrtf(g2);

    if (!biasOk)
        set_status("CHECK: gyro offset");
    else if (fabsf(sch16t_g_mps2 - SCH16T_TEST_G_MPS2) > SCH16T_TEST_G_TOL_MPS2)
        set_status("CHECK: accel not 1 g");
    else
        set_status("PASS (running)");
    s_checkDone = true;
}

/** Driver data callback: runs in the SPI interrupt after each read. */
static void on_data(SCH16T_HandleTypeDef *dev)
{
    SCH16T_Data d;

    if (!SCH16T_GetData(dev, &d))
        return;
    for (unsigned i = 0U; i < 3U; i++) {
        sch16t_gyro_dps[i] = SCH16T_RateToDps(d.rate[i]);
        sch16t_acc_mps2[i] = SCH16T_AccToMps2(d.acc[i]);
    }
    sch16t_temp_c    = SCH16T_TempToDegC(d.temp);
    sch16t_saturated = d.saturated;
    sch16t_samples++;

    /* readings per second, counted over whole seconds */
    if ((d.tick - s_windowStart) >= 1000U) {
        sch16t_rate_hz = s_windowCount;
        s_windowStart  = d.tick;
        s_windowCount  = 0U;
    }
    s_windowCount++;

    stationary_check(&d);
}

/* =========================================================================
 * Public
 * ========================================================================= */

void SCH16T_Test_Start(SPI_HandleTypeDef *hspi,
                       GPIO_TypeDef *csPort, uint16_t csPin,
                       GPIO_TypeDef *dryPort, uint16_t dryPin)
{
    SCH16T_StopPeriodic(&s_dev);
    if (SCH16T_IsBusy(&s_dev)) {                /* started twice: let it finish */
        set_status("BUSY - start again");
        return;
    }
    s_dev.hspi         = hspi;
    s_dev.csPort       = csPort;
    s_dev.csPin        = csPin;
    s_dev.dryPort      = dryPort;
    s_dev.dryPin       = dryPin;
    s_dev.resetPort    = NULL;                 /* soft reset */
    s_dev.gyroFilter   = SCH16T_FILTER_13HZ;   /* anti-alias for 100 Hz sampling */
    s_dev.accFilter    = SCH16T_FILTER_13HZ;
    s_dev.decimation   = SCH16T_DEC_738HZ;
    s_dev.dataCallback = on_data;

    sch16t_samples = 0U;
    sch16t_rate_hz = 0U;
    s_wasReady     = false;
    reset_check();

    if (SCH16T_StartPeriodic(&s_dev) != SCH16T_OK) {
        uint8_t reg;
        SCH16T_Error err = SCH16T_GetError(&s_dev, &reg);
        set_error_status("INIT REFUSED", err, reg);   /* wrong settings / SPI */
        s_started = false;
        return;
    }
    set_status("INIT...");
    s_started = true;
}

bool SCH16T_Test_TimerTick(void)
{
    SCH16T_Stats st;
    SCH16T_Status res;
    uint8_t reg;
    SCH16T_Error err;
    bool ready;

    if (!s_started)
        return false;

    /* Outcome of the previous operation, before this tick starts the next
     * one (starting clears the error). */
    if (!SCH16T_IsBusy(&s_dev)) {
        res = SCH16T_GetResult(&s_dev);
        if (res == SCH16T_ERROR || res == SCH16T_TIMEOUT) {
            err = SCH16T_GetError(&s_dev, &reg);
            if (!SCH16T_IsReady(&s_dev)) {
                set_error_status("INIT FAIL", err, reg);   /* retried after 1 s */
            } else {
                sch16t_last_error     = (int)err;          /* a read failed */
                sch16t_last_error_reg = reg;
            }
        }
    }

    SCH16T_TimerTick(&s_dev);                   /* starts Init or one read */

    SCH16T_GetStats(&s_dev, &st);
    sch16t_errors   = st.readErrors;
    sch16t_restarts = st.restarts;
    sch16t_overruns = st.overruns;

    ready = SCH16T_IsReady(&s_dev);
    if (ready && !s_wasReady) {                 /* Init just succeeded */
        sch16t_comp_id = SCH16T_GetCompId(&s_dev);
        sch16t_asic_id = SCH16T_GetAsicId(&s_dev);
        reset_check();
        set_status("RUNNING - keep still");
    } else if (!ready && s_wasReady) {          /* ten failed reads: Init again */
        set_status("INIT...");
    }
    s_wasReady = ready;

    return s_checkDone;
}

SCH16T_HandleTypeDef *SCH16T_Test_Handle(void)
{
    return &s_dev;
}
