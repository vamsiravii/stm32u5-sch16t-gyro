/**
 * @file    sch16t_test.h
 * @brief   SCH16T bring-up test — results in STM32CubeIDE Live Expressions.
 */

#ifndef SCH16T_TEST_H
#define SCH16T_TEST_H

#include "stm32u5xx_hal.h"
#include "sch16t.h"
#include <stdbool.h>

/**
 * @brief  Start the test; returns at once.
 * @param  hspi    Your CubeMX SPI handle, e.g. &hspi1
 * @param  csPort  Chip-select GPIO port and pin
 * @param  dryPort DRY GPIO port and pin, or NULL / 0 if not wired
 */
void SCH16T_Test_Start(SPI_HandleTypeDef *hspi,
                       GPIO_TypeDef *csPort, uint16_t csPin,
                       GPIO_TypeDef *dryPort, uint16_t dryPin);

/**
 * @brief  Advance the test; call on every main-loop pass. Never waits.
 *         After start-up it keeps reading every SCH16T_TEST_PERIOD_MS.
 * @retval true once the start-up and the stationary check have finished
 *         (see sch16t_test_status).
 */
bool SCH16T_Test_Process(void);

/** The handle the test uses, e.g. to read data elsewhere once it runs. */
SCH16T_HandleTypeDef *SCH16T_Test_Handle(void);

#endif /* SCH16T_TEST_H */
