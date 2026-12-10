/**
 * @file    sch16t_test.c
 * @brief   SCH16T bring-up test — output via STM32CubeIDE Live Expressions
 *
 * Runs as a small state machine, so it shares the main loop with other
 * work (for example the RM3100 and BMI088 code):
 *
 *     SCH16T_Test_Start(&hspi1, GYRO_CS_GPIO_Port, GYRO_CS_Pin, NULL, 0);
 *     while (1) {
 *         SCH16T_Test_Process();     // every pass, returns at once
 *         ... other work ...
 *     }
 *
 * What it does
 *   1. Init (about 0.8 s). On failure it shows the reason and tries again
 *      every second.
 *   2. Reads the status registers once.
 *   3. Reads gyro, accel and temperature every SCH16T_TEST_PERIOD_MS and
 *      shows them. Ten failed reads in a row start Init again.
 *   4. Averages the first SCH16T_TEST_AVG samples: keep the board still
 *      for that second. PASS means the gyro offsets are small and the
 *      accelerometer sees 1 g.
 *
 * Live Expressions (Window -> Show View -> Live Expressions), add:
 *   sch16t_test_status
 *   sch16t_gyro_dps        sch16t_acc_mps2        sch16t_temp_c
 *   sch16t_gyro_bias_dps   sch16t_g_mps2
 *   sch16t_samples         sch16t_errors          sch16t_restarts
 *   sch16t_comp_id         sch16t_asic_id
 *   sch16t_last_error      sch16t_last_error_reg  sch16t_saturated
 * All names start with sch16t_ so they do not clash with the RM3100 test
 * globals (test_status, single, cont, cmp).
 */

#include "sch16t_test.h"
#include <math.h>

/* Read period and stationary-check settings (engineering choices) */
#define SCH16T_TEST_PERIOD_MS      10U     /* 100 Hz                          */
#define SCH16T_TEST_READ_TIMEOUT   10U     /* ms to wait for DRY              */
#define SCH16T_TEST_AVG            100U    /* samples in the stationary check */
#define SCH16T_TEST_MAX_BIAS_DPS   1.0f    /* gyro offset limit (spec +/-0.3) */
#define SCH16T_TEST_G_MPS2         9.81f
#define SCH16T_TEST_G_TOL_MPS2     0.8f
#define SCH16T_TEST_RETRY_MS       1000U
#define SCH16T_TEST_MAX_FAILS      10U

/* =========================================================================
 * Live Expressions
 * ========================================================================= */
volatile char     sch16t_test_status[32] = "NOT STARTED";
volatile float    sch16t_gyro_dps[3];
volatile float    sch16t_acc_mps2[3];
volatile float    sch16t_temp_c;
volatile float    sch16t_gyro_bias_dps[3];
volatile float    sch16t_g_mps2;
volatile uint32_t sch16t_samples;
volatile uint32_t sch16t_errors;
volatile uint32_t sch16t_restarts;
volatile uint16_t sch16t_comp_id;
volatile uint16_t sch16t_asic_id;
volatile int      sch16t_last_error;      /* SCH16T_Error value             */
volatile uint8_t  sch16t_last_error_reg;
volatile bool     sch16t_saturated;

/* =========================================================================
 * Internal state
 * ========================================================================= */
typedef enum {
    T_IDLE = 0,
    T_INIT,
    T_INIT_RETRY,
    T_STATUS,
    T_WAIT_PERIOD,
    T_READ,
} TestState;

static SCH16T_HandleTypeDef s_dev;
static TestState s_state = T_IDLE;
static uint32_t  s_tick;
static uint32_t  s_fails;
static uint32_t  s_avgCount;
static float     s_sumRate[3];
static float     s_sumAcc[3];
static bool      s_checkDone;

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

static void start_init(void);

/** Count a failed read; ten in a row start Init again. */
static void read_failed(void)
{
    uint8_t reg;
    SCH16T_Error err = SCH16T_GetError(&s_dev, &reg);

    sch16t_errors++;
    sch16t_last_error     = (int)err;
    sch16t_last_error_reg = reg;
    if (++s_fails >= SCH16T_TEST_MAX_FAILS) {
        sch16t_restarts++;
        s_checkDone = false;
        start_init();                          /* PX4 does the same */
    } else {
        s_state = T_WAIT_PERIOD;
    }
}

static void start_init(void)
{
    s_avgCount = 0U;
    s_fails    = 0U;
    for (unsigned i = 0U; i < 3U; i++) {
        s_sumRate[i] = 0.0f;
        s_sumAcc[i]  = 0.0f;
    }
    set_status("INIT...");
    if (SCH16T_Init(&s_dev) == SCH16T_ERROR) {
        uint8_t reg;
        SCH16T_Error err = SCH16T_GetError(&s_dev, &reg);
        set_error_status("INIT REFUSED", err, reg);
        s_state = T_IDLE;                 /* wrong settings: nothing to retry */
        return;
    }
    s_state = T_INIT;
}

/** Add a sample to the stationary check; judge it when complete. */
static void stationary_check(const SCH16T_Data *d)
{
    if (s_checkDone || s_avgCount >= SCH16T_TEST_AVG)
        return;

    for (unsigned i = 0U; i < 3U; i++) {
        s_sumRate[i] += SCH16T_RateToDps(d->rate[i]);
        s_sumAcc[i]  += SCH16T_AccToMps2(d->acc[i]);
    }
    s_avgCount++;
    if (s_avgCount < SCH16T_TEST_AVG)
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

/* =========================================================================
 * Public
 * ========================================================================= */

void SCH16T_Test_Start(SPI_HandleTypeDef *hspi,
                       GPIO_TypeDef *csPort, uint16_t csPin,
                       GPIO_TypeDef *dryPort, uint16_t dryPin)
{
    if (SCH16T_IsBusy(&s_dev))
        return;

    s_dev.hspi       = hspi;
    s_dev.csPort     = csPort;
    s_dev.csPin      = csPin;
    s_dev.dryPort    = dryPort;
    s_dev.dryPin     = dryPin;
    s_dev.resetPort  = NULL;                    /* soft reset */
    s_dev.gyroFilter = SCH16T_FILTER_30HZ;
    s_dev.accFilter  = SCH16T_FILTER_30HZ;
    s_dev.decimation = SCH16T_DEC_738HZ;

    sch16t_samples  = 0U;
    sch16t_errors   = 0U;
    sch16t_restarts = 0U;
    s_checkDone     = false;
    start_init();
}

bool SCH16T_Test_Process(void)
{
    SCH16T_Data d;
    uint8_t reg;
    SCH16T_Error err;

    SCH16T_Process(&s_dev);

    switch (s_state) {
    case T_INIT:
        if (SCH16T_IsBusy(&s_dev))
            break;
        if (SCH16T_GetResult(&s_dev) != SCH16T_OK) {
            err = SCH16T_GetError(&s_dev, &reg);
            set_error_status("INIT FAIL", err, reg);
            s_tick  = HAL_GetTick();
            s_state = T_INIT_RETRY;
            break;
        }
        sch16t_comp_id = SCH16T_GetCompId(&s_dev);
        sch16t_asic_id = SCH16T_GetAsicId(&s_dev);
        (void)SCH16T_ReadStatus(&s_dev);
        s_state = T_STATUS;
        break;

    case T_INIT_RETRY:
        if ((HAL_GetTick() - s_tick) >= SCH16T_TEST_RETRY_MS) {
            sch16t_restarts++;
            start_init();
        }
        break;

    case T_STATUS:
        if (SCH16T_IsBusy(&s_dev))
            break;
        if (!s_checkDone)
            set_status("RUNNING - keep still");
        s_tick  = HAL_GetTick();
        s_state = T_WAIT_PERIOD;
        break;

    case T_WAIT_PERIOD:
        if ((HAL_GetTick() - s_tick) < SCH16T_TEST_PERIOD_MS)
            break;
        s_tick += SCH16T_TEST_PERIOD_MS;
        if ((HAL_GetTick() - s_tick) >= SCH16T_TEST_PERIOD_MS)
            s_tick = HAL_GetTick();           /* fell behind: don't burst */
        if (SCH16T_StartRead(&s_dev, SCH16T_TEST_READ_TIMEOUT) == SCH16T_OK)
            s_state = T_READ;
        else
            read_failed();
        break;

    case T_READ:
        if (SCH16T_IsBusy(&s_dev))
            break;
        if (SCH16T_GetData(&s_dev, &d)) {
            for (unsigned i = 0U; i < 3U; i++) {
                sch16t_gyro_dps[i] = SCH16T_RateToDps(d.rate[i]);
                sch16t_acc_mps2[i] = SCH16T_AccToMps2(d.acc[i]);
            }
            sch16t_temp_c    = SCH16T_TempToDegC(d.temp);
            sch16t_saturated = d.saturated;
            sch16t_samples++;
            s_fails = 0U;
            stationary_check(&d);
            s_state = T_WAIT_PERIOD;
        } else {
            read_failed();
        }
        break;

    case T_IDLE:
    default:
        break;
    }

    return s_checkDone;
}

SCH16T_HandleTypeDef *SCH16T_Test_Handle(void)
{
    return &s_dev;
}
