#ifndef CONFIG_H_
#define CONFIG_H_

/* Chọn phần cứng (chỉ bật 1 board, hoặc truyền -DBOARD_REV_A qua CMake):
 *   BOARD_BREADBOARD : mạch test breadboard (WeAct + module rời)
 *   BOARD_REV_A      : carrier PCB 4 lớp MachCanhBang Rev A (kicad/MachCanhBang.kicad_sch)
 */
#if !defined(BOARD_BREADBOARD) && !defined(BOARD_REV_A)
#define BOARD_BREADBOARD
//#define BOARD_REV_A
#endif

#if defined(BOARD_BREADBOARD) && defined(BOARD_REV_A)
#error "Chi chon 1 board trong config.h: BOARD_BREADBOARD hoac BOARD_REV_A"
#endif

/* Comment dòng nào để tắt cảm biến đó: driver .c tương ứng không được biên dịch. */
//#define USE_GPS   /* u-blox UBX NAV-PVT (Breadboard: USART3 PB10/PB11 | Rev A: USART2 PA2/PA3) + GPDMA1 CH1 */
//#define USE_MAG   /* QMC5883L (Breadboard: I2C1 PB6/PB7 CH0 | Rev A: I2C4 PD12/PD13 CH6) */
#define USE_BARO    /* BMP388 qua I2C1 (PB6 SCL / PB7 SDA) + GPDMA1 CH0 */

#endif
