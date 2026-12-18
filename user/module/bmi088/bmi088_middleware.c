#include "bmi088_middleware.h"

#include "main.h"
#include "user_dwt.h"

/* 10 ms 超时：兼顾 328 kHz 与 5.25 MHz 两种分频下整帧传输并避免 1 ms tick 边界误超时。 */
#define BMI088_SPI_TIMEOUT_MS 10U

extern SPI_HandleTypeDef hspi1;

static bool spi_transfer_frame(GPIO_TypeDef *cs_port, uint16_t cs_pin,
                               const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    HAL_StatusTypeDef status;

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)tx, rx, len, BMI088_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    return status == HAL_OK;
}

bool bmi088_bus_accel_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    return spi_transfer_frame(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, tx, rx, len);
}

bool bmi088_bus_gyro_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    return spi_transfer_frame(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, tx, rx, len);
}

void bmi088_delay_us(uint32_t us)
{
    while (us > 1000000U)
    {
        (void)dwt_delay_us(1000000U);
        us -= 1000000U;
    }
    if (us > 0U)
    {
        (void)dwt_delay_us(us);
    }
}
