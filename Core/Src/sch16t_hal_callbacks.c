/**
 * @file    sch16t_hal_callbacks.c
 * @brief   Forwards the HAL SPI completion and error callbacks to the
 *          non-blocking SCH16T driver.
 *
 * The HAL calls these when an interrupt-driven SPI transfer ends. Each
 * forwarding call returns true if the transfer belonged to an SCH16T.
 *
 * These are SPI callbacks, so they do not clash with the I2C callbacks of
 * the RM3100 and BMI088 code. Only one definition of each HAL callback may
 * exist in a project, though: if another driver also needs the SPI
 * callbacks, delete this file and call SCH16T_SPI_xxxCallback() from your
 * own HAL callbacks, passing the transfer on when they return false.
 */

#include "sch16t.h"

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    (void)SCH16T_SPI_TxRxCpltCallback(hspi);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    (void)SCH16T_SPI_ErrorCallback(hspi);
}
