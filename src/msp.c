#include "stm32h5xx_hal.h"
#include "main.h"

#include "config.h"

/* Cấu hình chung cho kênh GPDMA ngoại vi -> RAM, byte, normal mode */
static void dma_rx_init(DMA_HandleTypeDef *h, DMA_Channel_TypeDef *ch, uint32_t request, IRQn_Type irq)
{
    __HAL_RCC_GPDMA1_CLK_ENABLE();
    h->Instance                   = ch;
    h->Init.Request               = request;
    h->Init.BlkHWRequest          = DMA_BREQ_SINGLE_BURST;
    h->Init.Direction             = DMA_PERIPH_TO_MEMORY;
    h->Init.SrcInc                = DMA_SINC_FIXED;
    h->Init.DestInc               = DMA_DINC_INCREMENTED;
    h->Init.SrcDataWidth          = DMA_SRC_DATAWIDTH_BYTE;
    h->Init.DestDataWidth         = DMA_DEST_DATAWIDTH_BYTE;
    h->Init.Priority              = DMA_LOW_PRIORITY_LOW_WEIGHT;
    h->Init.SrcBurstLength        = 1;
    h->Init.DestBurstLength       = 1;
    h->Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT1;
    h->Init.TransferEventMode     = DMA_TCEM_BLOCK_TRANSFER;
    h->Init.Mode                  = DMA_NORMAL;
    if (HAL_DMA_Init(h) != HAL_OK)
    {
        Error_Handler();
    }
    HAL_NVIC_SetPriority(irq, 5, 0);
    HAL_NVIC_EnableIRQ(irq);
}

static void dma_tx_init(DMA_HandleTypeDef *h, DMA_Channel_TypeDef *ch, uint32_t request, IRQn_Type irq)
{
    __HAL_RCC_GPDMA1_CLK_ENABLE();
    h->Instance                   = ch;
    h->Init.Request               = request;
    h->Init.BlkHWRequest          = DMA_BREQ_SINGLE_BURST;
    h->Init.Direction             = DMA_MEMORY_TO_PERIPH;
    h->Init.SrcInc                = DMA_SINC_INCREMENTED;
    h->Init.DestInc               = DMA_DINC_FIXED;
    h->Init.SrcDataWidth          = DMA_SRC_DATAWIDTH_BYTE;
    h->Init.DestDataWidth         = DMA_DEST_DATAWIDTH_BYTE;
    h->Init.Priority              = DMA_LOW_PRIORITY_LOW_WEIGHT;
    h->Init.SrcBurstLength        = 1;
    h->Init.DestBurstLength       = 1;
    h->Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT1 | DMA_DEST_ALLOCATED_PORT0;
    h->Init.TransferEventMode     = DMA_TCEM_BLOCK_TRANSFER;
    h->Init.Mode                  = DMA_NORMAL;
    if (HAL_DMA_Init(h) != HAL_OK)
    {
        Error_Handler();
    }
    HAL_NVIC_SetPriority(irq, 5, 0);
    HAL_NVIC_EnableIRQ(irq);
}

DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;
void HAL_SPI_MspInit(SPI_HandleTypeDef *hspi)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if (hspi->Instance == SPI1)
    {
        __HAL_RCC_SPI1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        /**SPI1 GPIO Configuration
        PA5     ------> SPI1_SCK
        PA6     ------> SPI1_MISO
        PA7     ------> SPI1_MOSI
        */
        GPIO_InitStruct.Pin       = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
        GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull      = GPIO_NOPULL;
        GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
        HAL_NVIC_SetPriority(SPI1_IRQn, 2, 0);
        HAL_NVIC_EnableIRQ(SPI1_IRQn);

        dma_rx_init(&hdma_spi1_rx, GPDMA1_Channel2, GPDMA1_REQUEST_SPI1_RX, GPDMA1_Channel2_IRQn);
        __HAL_LINKDMA(hspi, hdmarx, hdma_spi1_rx);
        dma_tx_init(&hdma_spi1_tx, GPDMA1_Channel3, GPDMA1_REQUEST_SPI1_TX, GPDMA1_Channel3_IRQn);
        __HAL_LINKDMA(hspi, hdmatx, hdma_spi1_tx);
    }
}

DMA_HandleTypeDef hdma_i2c1_rx;
#if defined(BOARD_REV_A) && defined(USE_MAG)
DMA_HandleTypeDef hdma_i2c4_rx;
#endif

void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef g = {0};

    if (hi2c->Instance == I2C1)
    {
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_I2C1_CLK_ENABLE();
        /* PB6 SCL, PB7 SDA */
        g.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
        g.Mode      = GPIO_MODE_AF_OD;
        g.Pull      = GPIO_PULLUP;
        g.Speed     = GPIO_SPEED_FREQ_HIGH;
        g.Alternate = GPIO_AF4_I2C1;
        HAL_GPIO_Init(GPIOB, &g);

        dma_rx_init(&hdma_i2c1_rx, GPDMA1_Channel0, GPDMA1_REQUEST_I2C1_RX, GPDMA1_Channel0_IRQn);
        __HAL_LINKDMA(hi2c, hdmarx, hdma_i2c1_rx);

        HAL_NVIC_SetPriority(I2C1_EV_IRQn, 4, 0);
        HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
        HAL_NVIC_SetPriority(I2C1_ER_IRQn, 3, 0);
        HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
    }
#if defined(BOARD_REV_A) && defined(USE_MAG)
    else if (hi2c->Instance == I2C4)
    {
        __HAL_RCC_GPIOD_CLK_ENABLE();
        __HAL_RCC_I2C4_CLK_ENABLE();
        /* PD12 SCL, PD13 SDA */
        g.Pin       = GPIO_PIN_12 | GPIO_PIN_13;
        g.Mode      = GPIO_MODE_AF_OD;
        g.Pull      = GPIO_PULLUP;
        g.Speed     = GPIO_SPEED_FREQ_HIGH;
        g.Alternate = GPIO_AF4_I2C4;
        HAL_GPIO_Init(GPIOD, &g);

        dma_rx_init(&hdma_i2c4_rx, GPDMA1_Channel6, GPDMA1_REQUEST_I2C4_RX, GPDMA1_Channel6_IRQn);
        __HAL_LINKDMA(hi2c, hdmarx, hdma_i2c4_rx);

        HAL_NVIC_SetPriority(I2C4_EV_IRQn, 4, 0);
        HAL_NVIC_EnableIRQ(I2C4_EV_IRQn);
        HAL_NVIC_SetPriority(I2C4_ER_IRQn, 3, 0);
        HAL_NVIC_EnableIRQ(I2C4_ER_IRQn);
    }
#endif
}

#ifdef USE_GPS
DMA_HandleTypeDef hdma_gps_rx;
#endif
DMA_HandleTypeDef hdma_telem_tx;
DMA_HandleTypeDef hdma_telem_rx;
DMA_HandleTypeDef hdma_rc_rx;
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef g = {0};
    if (huart->Instance == TELEM_UART_INSTANCE)
    {
        TELEM_UART_GPIO_CLK_ENABLE();
        TELEM_UART_CLK_ENABLE();
        g.Pin       = TELEM_UART_TX_PIN | TELEM_UART_RX_PIN;
        g.Mode      = GPIO_MODE_AF_PP;
        g.Pull      = GPIO_PULLUP;
        g.Speed     = GPIO_SPEED_FREQ_HIGH;
        g.Alternate = TELEM_UART_AF;
        HAL_GPIO_Init(TELEM_UART_GPIO_PORT, &g);

        dma_tx_init(&hdma_telem_tx, GPDMA1_Channel4, TELEM_DMA_TX_REQ, GPDMA1_Channel4_IRQn);
        __HAL_LINKDMA(huart, hdmatx, hdma_telem_tx);
        dma_rx_init(&hdma_telem_rx, GPDMA1_Channel5, TELEM_DMA_RX_REQ, GPDMA1_Channel5_IRQn);
        __HAL_LINKDMA(huart, hdmarx, hdma_telem_rx);

        HAL_NVIC_SetPriority(TELEM_UART_IRQn, 6, 0);
        HAL_NVIC_EnableIRQ(TELEM_UART_IRQn);
    }else if (huart->Instance == RC_UART_INSTANCE)
    {
        RC_UART_GPIO_CLK_ENABLE();
        RC_UART_CLK_ENABLE();
        g.Pin       = RC_UART_RX_PIN;
        g.Mode      = GPIO_MODE_AF_PP;
        g.Pull      = GPIO_PULLUP;
        g.Speed     = GPIO_SPEED_FREQ_HIGH;
        g.Alternate = RC_UART_AF;
        HAL_GPIO_Init(RC_UART_GPIO_PORT, &g);

        dma_rx_init(&hdma_rc_rx, GPDMA1_Channel7, RC_DMA_RX_REQ, GPDMA1_Channel7_IRQn);
        __HAL_LINKDMA(huart, hdmarx, hdma_rc_rx);

        HAL_NVIC_SetPriority(RC_UART_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(RC_UART_IRQn);
    }

#ifdef USE_GPS
    else if (huart->Instance == GPS_UART_INSTANCE)
    {
        GPS_UART_GPIO_CLK_ENABLE();
        GPS_UART_CLK_ENABLE();
        g.Pin       = GPS_UART_TX_PIN | GPS_UART_RX_PIN;
        g.Mode      = GPIO_MODE_AF_PP;
        g.Pull      = GPIO_PULLUP;
        g.Speed     = GPIO_SPEED_FREQ_HIGH;
        g.Alternate = GPS_UART_AF;
        HAL_GPIO_Init(GPS_UART_GPIO_PORT, &g);

        dma_rx_init(&hdma_gps_rx, GPDMA1_Channel1, GPS_DMA_RX_REQ, GPDMA1_Channel1_IRQn);
        __HAL_LINKDMA(huart, hdmarx, hdma_gps_rx);

        HAL_NVIC_SetPriority(GPS_UART_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(GPS_UART_IRQn);
    }
#endif
}
