#include "board.h"
#include "main.h"

SPI_HandleTypeDef hspi1;
icm45686_t imu;
bmp388_t bmp;

void GPIOS_Init(void)
{
    GPIO_InitTypeDef g = {0};

    /* Status LED(s) */
    STATUS_LED_CLK_ENABLE();
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
#if defined(BOARD_REV_A)
    g.Pin = LED1_PIN | LED2_PIN | LED4_PIN;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = LED3_PIN;
    HAL_GPIO_Init(LED3_PORT, &g);

    /* Buzzer (PE10, active-high qua NMOS Q1 2N7002 — giữ LOW lúc boot) */
    BUZZER_CLK_ENABLE();
    g.Pin = BUZZER_PIN;
    HAL_GPIO_Init(BUZZER_PORT, &g);
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
#else
    g.Pin = STATUS_LED_PIN;
    HAL_GPIO_Init(STATUS_LED_PORT, &g);
#endif

    /* IMU CS (active-low -> kéo HIGH trước khi bật SPI) */
    IMU_CS_CLK_ENABLE();
    g.Pin   = IMU_CS_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(IMU_CS_PORT, &g);
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);

    /* IMU INT1 -> EXTI cạnh lên */
    IMU_INT1_CLK_ENABLE();
    g.Pin   = IMU_INT1_PIN;
    g.Mode  = GPIO_MODE_IT_RISING;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(IMU_INT1_PORT, &g);
    HAL_NVIC_SetPriority(IMU_INT1_EXTI_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(IMU_INT1_EXTI_IRQn);
}

void SPI1_Init(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();
    hspi1.Instance               = SPI1;
    hspi1.Init.Mode              = SPI_MODE_MASTER;
    hspi1.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi1.Init.NSS               = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    /* Giữ SCK/MOSI ổn định khi HAL tắt/bật SPI giữa các lần truyền lúc CS đang thấp */
    hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
}

int ICM45686_Init(void)
{
    icm45686_config_t cfg;
    icm45686_default_config(&cfg);
    cfg.hspi      = &hspi1;
    cfg.cs_port   = IMU_CS_PORT;
    cfg.cs_pin    = IMU_CS_PIN;
    cfg.int1_irqn = IMU_INT1_EXTI_IRQn;
    cfg.gyro_odr  = GYRO_CONFIG0_GYRO_ODR_1600_HZ;
    cfg.gyro_fsr  = GYRO_CONFIG0_GYRO_UI_FS_SEL_500_DPS;
    cfg.accel_fsr = ACCEL_CONFIG0_ACCEL_UI_FS_SEL_4_G;
    cfg.spi_prescaler_init = SPI_BAUDRATEPRESCALER_256;
    cfg.spi_prescaler_run  = SPI_BAUDRATEPRESCALER_16;
    return icm45686_init(&imu, &cfg);
}

I2C_HandleTypeDef hi2c1;
void I2C1_Init(void)
{
    hi2c1.Instance              = I2C1;
    hi2c1.Init.Timing           = 0xF0310F15;   /* ~400 kHz @ I2C kernel clk 250 MHz (PCLK1) */
    hi2c1.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
    HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE);
}

int BMP388_Init(void)
{
    bmp388_config_t bcfg;
    bmp388_default_config(&bcfg);
    bcfg.bus      = BMP388_BUS_I2C;
    bcfg.hi2c     = &hi2c1;
    bcfg.i2c_addr = BMP388_I2C_ADDR_SDO_LOW; /* 0x76 (SDO nối GND); đổi thành HIGH nếu nối VCC */
    return (int)bmp388_init(&bmp, &bcfg);
}

#if defined(BOARD_REV_A) && defined(USE_MAG)
I2C_HandleTypeDef hi2c4;
void I2C4_Init(void)
{
    hi2c4.Instance              = I2C4;
    hi2c4.Init.Timing           = 0xF0310F15;   /* ~400 kHz @ I2C kernel clk 250 MHz (PCLK3) */
    hi2c4.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    hi2c4.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    hi2c4.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    hi2c4.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c4) != HAL_OK) Error_Handler();
    HAL_I2CEx_ConfigAnalogFilter(&hi2c4, I2C_ANALOGFILTER_ENABLE);
}
#endif

#ifdef USE_GPS
UART_HandleTypeDef huart_gps;
void GPS_UART_Init(void)
{
    huart_gps.Instance            = GPS_UART_INSTANCE;
    huart_gps.Init.BaudRate       = 9600;          /* GPS_Init tự dò baud rồi chuyển sang GPS_BAUD */
    huart_gps.Init.WordLength     = UART_WORDLENGTH_8B;
    huart_gps.Init.StopBits       = UART_STOPBITS_1;
    huart_gps.Init.Parity         = UART_PARITY_NONE;
    huart_gps.Init.Mode           = UART_MODE_TX_RX;
    huart_gps.Init.HwFlowCtl      = UART_HWCONTROL_NONE;
    huart_gps.Init.OverSampling   = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart_gps) != HAL_OK) Error_Handler();
}
#endif

TIM_HandleTypeDef htim5;
void TIMER5_Init(void)
{
    /* TIM5 32-bit free-running, 250MHz / 250 = 1MHz (1 tick = 1us) */
    __HAL_RCC_TIM5_CLK_ENABLE();
    htim5.Instance         = TIM5;
    htim5.Init.Prescaler   = 249;
    htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim5.Init.Period      = 0xFFFFFFFF;
    if (HAL_TIM_Base_Init(&htim5) != HAL_OK) Error_Handler();
    HAL_TIM_Base_Start(&htim5);
}

UART_HandleTypeDef huart_telem;
void TELEM_UART_Init(void)
{
    huart_telem.Instance            = TELEM_UART_INSTANCE;
    huart_telem.Init.BaudRate       = 115200;
    huart_telem.Init.WordLength     = UART_WORDLENGTH_8B;
    huart_telem.Init.StopBits       = UART_STOPBITS_1;
    huart_telem.Init.Parity         = UART_PARITY_NONE;
    huart_telem.Init.Mode           = UART_MODE_TX_RX;
    huart_telem.Init.HwFlowCtl      = UART_HWCONTROL_NONE;
    huart_telem.Init.OverSampling   = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart_telem) != HAL_OK) Error_Handler();
}
UART_HandleTypeDef huart_rc;
void RC_UART_Init(void){
    huart_rc.Instance            = RC_UART_INSTANCE;
    huart_rc.Init.BaudRate       = 420000;
    huart_rc.Init.WordLength     = UART_WORDLENGTH_8B;
    huart_rc.Init.StopBits       = UART_STOPBITS_1;
    huart_rc.Init.Parity         = UART_PARITY_NONE;
    huart_rc.Init.Mode           = UART_MODE_TX_RX;
    huart_rc.Init.HwFlowCtl      = UART_HWCONTROL_NONE;
    huart_rc.Init.OverSampling   = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart_rc) != HAL_OK) Error_Handler();
}
mavlink_tx_t mav;
int MAVLINK_Init(void)
{
    mavlink_config_t cfg;
    mavlink_default_config(&cfg);
    cfg.huart    = &huart_telem;
    cfg.sys_id   = 1u;
    cfg.mav_type = MAV_TYPE_FIXED_WING;
    cfg.use_dma  = true;  /* Dùng GPDMA1_Channel4 cấu hình cho TELEM TX trong msp.c */
    return (int)mavlink_init(&mav, &cfg);
}