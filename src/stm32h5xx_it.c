#include "main.h"

/* Các handler ngắt lõi Cortex-M33. Thêm handler ngoại vi (USARTx_IRQHandler, ...) tại đây. */

void NMI_Handler(void)
{
    while (1)
    {
    }
}

void HardFault_Handler(void)
{
    while (1)
    {
    }
}

void MemManage_Handler(void)
{
    while (1)
    {
    }
}

void BusFault_Handler(void)
{
    while (1)
    {
    }
}

void UsageFault_Handler(void)
{
    while (1)
    {
    }
}

void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

/* Bắt buộc: HAL_Delay() / HAL_GetTick() dựa vào ngắt này */
void SysTick_Handler(void)
{
    HAL_IncTick();
}

#include "config.h"

/* IMU: SPI1 + GPDMA CH2 (RX) / CH3 (TX) + INT1 (Breadboard: PA0/EXTI0 | Rev A: PC4/EXTI4) */
void SPI1_IRQHandler(void)             { HAL_SPI_IRQHandler(&hspi1); }
void GPDMA1_Channel2_IRQHandler(void)  { HAL_DMA_IRQHandler(&hdma_spi1_rx); }
void GPDMA1_Channel3_IRQHandler(void)  { HAL_DMA_IRQHandler(&hdma_spi1_tx); }
void IMU_INT1_EXTI_IRQHandler(void)    { HAL_GPIO_EXTI_IRQHandler(IMU_INT1_PIN); }

#if defined(USE_MAG) || defined(USE_BARO)
void GPDMA1_Channel0_IRQHandler(void)  { HAL_DMA_IRQHandler(&hdma_i2c1_rx); }
void I2C1_EV_IRQHandler(void)          { HAL_I2C_EV_IRQHandler(&hi2c1); }
void I2C1_ER_IRQHandler(void)          { HAL_I2C_ER_IRQHandler(&hi2c1); }
#endif

#if defined(BOARD_REV_A) && defined(USE_MAG)
void GPDMA1_Channel6_IRQHandler(void)  { HAL_DMA_IRQHandler(&hdma_i2c4_rx); }
void I2C4_EV_IRQHandler(void)          { HAL_I2C_EV_IRQHandler(&hi2c4); }
void I2C4_ER_IRQHandler(void)          { HAL_I2C_ER_IRQHandler(&hi2c4); }
#endif

#ifdef USE_GPS
void GPDMA1_Channel1_IRQHandler(void)  { HAL_DMA_IRQHandler(&hdma_gps_rx); }
void GPS_UART_IRQHandler(void)         { HAL_UART_IRQHandler(&huart_gps); }
#endif

void TELEM_UART_IRQHandler(void)       { HAL_UART_IRQHandler(&huart_telem); }
void GPDMA1_Channel4_IRQHandler(void)  { HAL_DMA_IRQHandler(&hdma_telem_tx); }
void GPDMA1_Channel5_IRQHandler(void)  { HAL_DMA_IRQHandler(&hdma_telem_rx); }
void RC_UART_IRQHandler(void)          { HAL_UART_IRQHandler(&huart_rc); }
void GPDMA1_Channel7_IRQHandler(void)  { HAL_DMA_IRQHandler(&hdma_rc_rx); }