#ifndef CRSF_H
#define CRSF_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32h5xx_hal.h"

#define CRSF_MAX_PAYLOAD_SIZE 64u
#define CRSF_MAX_FRAME_SIZE (CRSF_MAX_PAYLOAD_SIZE + 7u) /*
    1 byte sync + 1 byte length + 1 byte type + payload + 1 byte CRC */

/* CRSF Addresses */
#define CRSF_ADDRESS_FC 0xC8u
#define CRSF_ADDRESS_TX 0xEAu
#define CRSF_ADDRESS_RX 0xECu

/* Key Frame Types */
#define CRSF_RC_CHANNELS 0x16u
#define CRSF_LINK_STATISTICS 0x14u
#define CRSF_BATTERY_SENSOR 0x08u
#define CRSF_GPS 0x02u
#define CRSF_VARIO 0x07u
#define CRSF_FLIGHT_MODE 0x21u
#define CRSF_DEV_INFO 0x29u
#define CRSF_PARAM_ENTRY 0x2Du
#define CRSF_CMD 0x32u

/* Standard 11-bit resolution */
#define CRSF_RC_MIN 172u
#define CRSF_RC_MAX 1811u
#define CRSF_RC_MID 992u

#define CRSF_TIMEOUT_MS 500u

typedef struct {
    uint16_t channels[16];          // Raw 11-bit values (172 - 1811)
    uint8_t  uplink_rssi_1;         // dBm (negative value stored as positive uint8)
    uint8_t  uplink_rssi_2;
    uint8_t  uplink_lq;             // Link Quality (0 - 100%)
    int8_t   uplink_snr;            // Signal-to-Noise Ratio (dB)
    uint8_t  active_antenna;
    uint8_t  rf_mode;
    uint8_t  uplink_tx_power;
    uint8_t  downlink_rssi;
    uint8_t  downlink_lq;
    int8_t   downlink_snr;
    uint32_t last_frame_tick;       // HAL_GetTick() for failsafe tracking
} CRSF_Data_t;

extern volatile CRSF_Data_t crsf_data;

void     CRSF_Init(void);
void     CRSF_UART_RxEventCallback(uint16_t size);
void     CRSF_UART_ErrorCallback(void);
void     CRSF_ProcessBuffer(const uint8_t *buf, uint16_t len);
uint16_t CRSF_RawToPWM_us(uint16_t raw);
float    CRSF_RawToNorm(uint16_t raw);
float    CRSF_RawToThrottle(uint16_t raw);
bool     CRSF_IsAlive(void);

#endif /* CRSF_H */
