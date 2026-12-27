#ifndef BOARD_H
#define BOARD_H

#include "stm32h5xx_hal.h"
#include "icm45686_fc.h"
#include "bmp388.h"
#include "mavlink_send.h"
#include "config.h"

/* ============================================================================
 * Ánh xạ chân & ngoại vi theo board (đối chiếu kicad/MachCanhBang.kicad_sch)
 *
 * Phân bổ GPDMA1 (không trùng kênh trên cả 2 board):
 *   CH0 : I2C1 RX   (BMP388; + QMC5883L trên breadboard)
 *   CH1 : GPS RX    (Breadboard: USART3 | Rev A: USART2)
 *   CH2 : SPI1 RX   (ICM-45686)
 *   CH3 : SPI1 TX   (ICM-45686)
 *   CH4 : TELEM TX  (Breadboard: USART1 | Rev A: USART3)
 *   CH5 : TELEM RX  (Breadboard: USART1 | Rev A: USART3)
 *   CH6 : I2C4 RX   (Rev A: QMC5883L / Airspeed)
 *   CH7 : RC RX     (Rev A: UART4 RX — dự phòng Step 1)
 * ============================================================================ */

#if defined(BOARD_BREADBOARD)

/* Status LED (WeAct onboard LED trên PB2) */
#define STATUS_LED_PORT             GPIOB
#define STATUS_LED_PIN              GPIO_PIN_2
#define STATUS_LED_CLK_ENABLE()     __HAL_RCC_GPIOB_CLK_ENABLE()

/* IMU ICM-45686 (SPI1: PA5/PA6/PA7) */
#define IMU_CS_PORT                 GPIOA
#define IMU_CS_PIN                  GPIO_PIN_2
#define IMU_CS_CLK_ENABLE()         __HAL_RCC_GPIOA_CLK_ENABLE()
#define IMU_INT1_PORT               GPIOA
#define IMU_INT1_PIN                GPIO_PIN_0
#define IMU_INT1_CLK_ENABLE()       __HAL_RCC_GPIOA_CLK_ENABLE()
#define IMU_INT1_EXTI_IRQn          EXTI0_IRQn
#define IMU_INT1_EXTI_IRQHandler    EXTI0_IRQHandler

/* Magnetometer QMC5883L (dùng chung I2C1 PB6/PB7 với BMP388) */
#define MAG_SHARES_I2C1             1
#define MAG_I2C_HANDLE              hi2c1

/* Telemetry MAVLink (USART1: PA9 TX / PA10 RX) */
#define TELEM_UART_INSTANCE         USART1
#define TELEM_UART_CLK_ENABLE()     __HAL_RCC_USART1_CLK_ENABLE()
#define TELEM_UART_GPIO_PORT        GPIOA
#define TELEM_UART_GPIO_CLK_ENABLE() __HAL_RCC_GPIOA_CLK_ENABLE()
#define TELEM_UART_TX_PIN           GPIO_PIN_9
#define TELEM_UART_RX_PIN           GPIO_PIN_10
#define TELEM_UART_AF               GPIO_AF7_USART1
#define TELEM_UART_IRQn             USART1_IRQn
#define TELEM_UART_IRQHandler       USART1_IRQHandler
#define TELEM_DMA_TX_REQ            GPDMA1_REQUEST_USART1_TX
#define TELEM_DMA_RX_REQ            GPDMA1_REQUEST_USART1_RX

/* GPS u-blox UBX (USART3: PB10 TX / PB11 RX) */
#define GPS_UART_INSTANCE           USART3
#define GPS_UART_CLK_ENABLE()       __HAL_RCC_USART3_CLK_ENABLE()
#define GPS_UART_GPIO_PORT          GPIOB
#define GPS_UART_GPIO_CLK_ENABLE()  __HAL_RCC_GPIOB_CLK_ENABLE()
#define GPS_UART_TX_PIN             GPIO_PIN_10
#define GPS_UART_RX_PIN             GPIO_PIN_11
#define GPS_UART_AF                 GPIO_AF7_USART3
#define GPS_UART_IRQn               USART3_IRQn
#define GPS_UART_IRQHandler         USART3_IRQHandler
#define GPS_DMA_RX_REQ              GPDMA1_REQUEST_USART3_RX

/* RC Receiver (UART4: PA0 TX / PA1 RX, AF8) — Step 1 */
#define RC_UART_INSTANCE            UART4
#define RC_UART_GPIO_PORT           GPIOA
#define RC_UART_CLK_ENABLE()         __HAL_RCC_UART4_CLK_ENABLE()
#define RC_UART_GPIO_CLK_ENABLE()  __HAL_RCC_GPIOA_CLK_ENABLE()
#define RC_UART_TX_PIN              GPIO_PIN_0
#define RC_UART_RX_PIN              GPIO_PIN_1
#define RC_UART_AF                  GPIO_AF8_UART4
#define RC_UART_IRQn                UART4_IRQn
#define RC_UART_IRQHandler          UART4_IRQHandler 
#define RC_DMA_RX_REQ               GPDMA1_REQUEST_UART4_RX

#elif defined(BOARD_REV_A)

/* Status LEDs (D3..D6: LED1=PB4, LED2=PB5, LED3=PD7, LED4=PB3) & Buzzer (PE10) */
#define LED1_PORT                   GPIOB
#define LED1_PIN                    GPIO_PIN_4
#define LED2_PORT                   GPIOB
#define LED2_PIN                    GPIO_PIN_5
#define LED3_PORT                   GPIOD
#define LED3_PIN                    GPIO_PIN_7
#define LED4_PORT                   GPIOB
#define LED4_PIN                    GPIO_PIN_3
#define STATUS_LED_PORT             LED1_PORT
#define STATUS_LED_PIN              LED1_PIN
#define STATUS_LED_CLK_ENABLE()     do { __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOD_CLK_ENABLE(); } while (0)

#define BUZZER_PORT                 GPIOE
#define BUZZER_PIN                  GPIO_PIN_10
#define BUZZER_CLK_ENABLE()         __HAL_RCC_GPIOE_CLK_ENABLE()

/* IMU ICM-45686 (SPI1: PA5/PA6/PA7, CS=PA4, INT1=PC4, INT2=PC5) */
#define IMU_CS_PORT                 GPIOA
#define IMU_CS_PIN                  GPIO_PIN_4
#define IMU_CS_CLK_ENABLE()         __HAL_RCC_GPIOA_CLK_ENABLE()
#define IMU_INT1_PORT               GPIOC
#define IMU_INT1_PIN                GPIO_PIN_4
#define IMU_INT1_CLK_ENABLE()       __HAL_RCC_GPIOC_CLK_ENABLE()
#define IMU_INT1_EXTI_IRQn          EXTI4_IRQn
#define IMU_INT1_EXTI_IRQHandler    EXTI4_IRQHandler
#define IMU_INT2_PORT               GPIOC
#define IMU_INT2_PIN                GPIO_PIN_5

/* Baro BMP388 (I2C1: PB6/PB7, BARO_INT=PD10) */
#define BARO_INT_PORT               GPIOD
#define BARO_INT_PIN                GPIO_PIN_10

/* Magnetometer QMC5883L & Airspeed (J5/J8 -> I2C4: PD12 SCL / PD13 SDA) */
#define MAG_SHARES_I2C1             0
#define MAG_I2C_HANDLE              hi2c4

/* Telemetry MAVLink (J6 -> USART3: PD8 TX / PD9 RX) */
#define TELEM_UART_INSTANCE         USART3
#define TELEM_UART_CLK_ENABLE()     __HAL_RCC_USART3_CLK_ENABLE()
#define TELEM_UART_GPIO_PORT        GPIOD
#define TELEM_UART_GPIO_CLK_ENABLE() __HAL_RCC_GPIOD_CLK_ENABLE()
#define TELEM_UART_TX_PIN           GPIO_PIN_8
#define TELEM_UART_RX_PIN           GPIO_PIN_9
#define TELEM_UART_AF               GPIO_AF7_USART3
#define TELEM_UART_IRQn             USART3_IRQn
#define TELEM_UART_IRQHandler       USART3_IRQHandler
#define TELEM_DMA_TX_REQ            GPDMA1_REQUEST_USART3_TX
#define TELEM_DMA_RX_REQ            GPDMA1_REQUEST_USART3_RX

/* GPS u-blox UBX (J5 -> USART2: PA2 TX / PA3 RX) */
#define GPS_UART_INSTANCE           USART2
#define GPS_UART_CLK_ENABLE()       __HAL_RCC_USART2_CLK_ENABLE()
#define GPS_UART_GPIO_PORT          GPIOA
#define GPS_UART_GPIO_CLK_ENABLE()  __HAL_RCC_GPIOA_CLK_ENABLE()
#define GPS_UART_TX_PIN             GPIO_PIN_2
#define GPS_UART_RX_PIN             GPIO_PIN_3
#define GPS_UART_AF                 GPIO_AF7_USART2
#define GPS_UART_IRQn               USART2_IRQn
#define GPS_UART_IRQHandler         USART2_IRQHandler
#define GPS_DMA_RX_REQ              GPDMA1_REQUEST_USART2_RX

/* RC Receiver (UART4: PA0 TX / PA1 RX, AF8) — Step 1 */
#define RC_UART_INSTANCE            UART4
#define RC_UART_GPIO_PORT           GPIOA
#define RC_UART_CLK_ENABLE()         __HAL_RCC_UART4_CLK_ENABLE()
#define RC_UART_GPIO_CLK_ENABLE()  __HAL_RCC_GPIOA_CLK_ENABLE()
#define RC_UART_TX_PIN              GPIO_PIN_0
#define RC_UART_RX_PIN              GPIO_PIN_1
#define RC_UART_AF                  GPIO_AF8_UART4
#define RC_UART_IRQn                UART4_IRQn
#define RC_UART_IRQHandler          UART4_IRQHandler 
#define RC_DMA_RX_REQ               GPDMA1_REQUEST_UART4_RX

/* Aux / Companion Jetson (J9 -> UART7: PE8 TX / PE7 RX, AF7) — Step 4 */
#define AUX_UART_INSTANCE           UART7
#define AUX_UART_GPIO_PORT          GPIOE
#define AUX_UART_TX_PIN             GPIO_PIN_8
#define AUX_UART_RX_PIN             GPIO_PIN_7
#define AUX_UART_AF                 GPIO_AF7_UART7

/* Power sense ADC (J2, J3.7) — Step 3 */
#define ADC_BAT_V_PORT              GPIOC
#define ADC_BAT_V_PIN               GPIO_PIN_0   /* ADC12_INP10 */
#define ADC_BAT_I_PORT              GPIOC
#define ADC_BAT_I_PIN               GPIO_PIN_1   /* ADC12_INP11 */
#define ADC_VSERVO_PORT             GPIOC
#define ADC_VSERVO_PIN              GPIO_PIN_3   /* ADC12_INP13 */

#endif /* BOARD_* */

/* Servo / ESC PWM (J3/J4 — dùng chung trên cả Breadboard & Rev A) */
#define PWM_S1_PORT                 GPIOE
#define PWM_S1_PIN                  GPIO_PIN_9   /* TIM1_CH1: Left Aileron */
#define PWM_S2_PORT                 GPIOE
#define PWM_S2_PIN                  GPIO_PIN_11  /* TIM1_CH2: Right Aileron */
#define PWM_S3_PORT                 GPIOE
#define PWM_S3_PIN                  GPIO_PIN_13  /* TIM1_CH3: Elevator */
#define PWM_S4_PORT                 GPIOE
#define PWM_S4_PIN                  GPIO_PIN_14  /* TIM1_CH4: Rudder */
#define PWM_ESC_PORT                GPIOC
#define PWM_ESC_PIN                 GPIO_PIN_6   /* TIM3_CH1: BLDC ESC */
#define PWM_AUX1_PORT               GPIOC
#define PWM_AUX1_PIN                GPIO_PIN_7   /* TIM3_CH2 */
#define PWM_AUX2_PORT               GPIOB
#define PWM_AUX2_PIN                GPIO_PIN_0   /* TIM3_CH3 */

/* ============================================================================
 * Khởi tạo ngoại vi & handle dùng chung
 * ============================================================================ */
void GPIOS_Init(void);
void SPI1_Init(void);
void TIMER5_Init(void);
int  ICM45686_Init(void);
extern SPI_HandleTypeDef hspi1;
extern DMA_HandleTypeDef hdma_spi1_rx, hdma_spi1_tx;
extern icm45686_t imu;

void I2C1_Init(void);
int  BMP388_Init(void);
extern I2C_HandleTypeDef hi2c1;
extern DMA_HandleTypeDef hdma_i2c1_rx;
extern bmp388_t bmp;

#if defined(BOARD_REV_A) && defined(USE_MAG)
void I2C4_Init(void);
extern I2C_HandleTypeDef hi2c4;
extern DMA_HandleTypeDef hdma_i2c4_rx;
#endif

#ifdef USE_GPS
void GPS_UART_Init(void);
extern UART_HandleTypeDef huart_gps;
extern DMA_HandleTypeDef  hdma_gps_rx;
#endif

void TELEM_UART_Init(void);
void RC_UART_Init(void);
int  MAVLINK_Init(void);
extern UART_HandleTypeDef huart_telem;
extern UART_HandleTypeDef huart_rc;
extern DMA_HandleTypeDef  hdma_telem_tx, hdma_telem_rx;
extern DMA_HandleTypeDef  hdma_rc_rx;
extern mavlink_tx_t mav;

#endif /* BOARD_H */
