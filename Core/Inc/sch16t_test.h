/**
 * @file    sch16t_test.h
 * @brief   SCH16T bring-up test at 100 Hz, all from interrupts — results in
 *          STM32CubeIDE Live Expressions.
 */

#ifndef SCH16T_TEST_H
#define SCH16T_TEST_H

#include "stm32u5xx_hal.h"
#include "sch16t.h"
#include <stdbool.h>

/**
 * @brief  Set the test up; returns at once. Then start your 100 Hz timer.
 * @param  hspi    Your CubeMX SPI handle, e.g. &hspi1
 * @param  csPort  Chip-select GPIO port and pin
 * @param  dryPort DRY GPIO port and pin, or NULL / 0 (not needed)
 */
void SCH16T_Test_Start(SPI_HandleTypeDef *hspi,
                       GPIO_TypeDef *csPort, uint16_t csPin,
                       GPIO_TypeDef *dryPort, uint16_t dryPin);

/**
 * @brief  Call from the 100 Hz timer interrupt (HAL_TIM_PeriodElapsedCallback).
 *         Each call reads the sensor once; nothing is needed in the main loop.
 * @retval true once the start-up and the stationary check have finished
 *         (see sch16t_test_status).
 */
bool SCH16T_Test_TimerTick(void);

/** The handle the test uses, e.g. to read data elsewhere once it runs. */
SCH16T_HandleTypeDef *SCH16T_Test_Handle(void);

#endif /* SCH16T_TEST_H */
