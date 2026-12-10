/* Minimal STM32U5 HAL stand-in for host tests of the SCH16T driver.
 * Interrupt-driven SPI transfers are queued and completed by the simulator
 * in tests/test_sch16t.c; blocking HAL calls are counted as test failures. */
#ifndef MOCK_STM32U5XX_HAL_H
#define MOCK_STM32U5XX_HAL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
typedef struct { int port; } GPIO_TypeDef;

typedef enum {
    HAL_SPI_STATE_RESET = 0, HAL_SPI_STATE_READY = 1, HAL_SPI_STATE_BUSY_TX_RX = 5
} HAL_SPI_StateTypeDef;

typedef struct {
    uint32_t Mode, DataSize, CLKPolarity, CLKPhase, FirstBit;
} SPI_InitTypeDef;

typedef struct {
    int bus;
    SPI_InitTypeDef Init;
    volatile HAL_SPI_StateTypeDef State;
} SPI_HandleTypeDef;

/* Same values as the STM32U5 HAL */
#define SPI_MODE_SLAVE     (0x00000000UL)
#define SPI_MODE_MASTER    (0x00400000UL)
#define SPI_DATASIZE_8BIT  (0x00000007UL)
#define SPI_DATASIZE_16BIT (0x0000000FUL)
#define SPI_POLARITY_LOW   (0x00000000UL)
#define SPI_POLARITY_HIGH  (0x02000000UL)
#define SPI_PHASE_1EDGE    (0x00000000UL)
#define SPI_PHASE_2EDGE    (0x01000000UL)
#define SPI_FIRSTBIT_MSB   (0x00000000UL)
#define SPI_FIRSTBIT_LSB   (0x00800000UL)

extern uint32_t SystemCoreClock;

/* Non-blocking API the driver may use */
HAL_StatusTypeDef HAL_SPI_TransmitReceive_IT(SPI_HandleTypeDef *hspi, const uint8_t *pTxData,
                                             uint8_t *pRxData, uint16_t Size);
HAL_SPI_StateTypeDef HAL_SPI_GetState(const SPI_HandleTypeDef *hspi);
void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
uint32_t HAL_GetTick(void);

/* Blocking API: must never be called by the driver (counted as failures) */
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, const uint8_t *pTxData,
                                          uint8_t *pRxData, uint16_t Size, uint32_t Timeout);
void HAL_Delay(uint32_t Delay);

/* HAL callbacks (defined in Core/Src/sch16t_hal_callbacks.c) */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi);
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi);

/* CMSIS interrupt masking, simulated */
extern uint32_t mock_primask;
static inline uint32_t __get_PRIMASK(void) { return mock_primask; }
static inline void __disable_irq(void) { mock_primask = 1U; }
static inline void __set_PRIMASK(uint32_t v) { mock_primask = v; }

#endif
