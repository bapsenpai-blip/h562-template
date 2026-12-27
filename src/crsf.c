#include "crsf.h"
#include <string.h>

extern UART_HandleTypeDef huart_rc;
static uint8_t rx_dma_buf[128];
volatile CRSF_Data_t crsf_data = {0};

static const uint8_t crc8_table[256] = {
    0x00, 0xD5, 0x7F, 0xAA, 0xFE, 0x2B, 0x81, 0x54, 0x29, 0xFC, 0x56, 0x83, 0xD7, 0x02, 0xA8, 0x7D,
    0x52, 0x87, 0x2D, 0xF8, 0xAC, 0x79, 0xD3, 0x06, 0x7B, 0xAE, 0x04, 0xD1, 0x85, 0x50, 0xFA, 0x2F,
    0xA4, 0x71, 0xDB, 0x0E, 0x5A, 0x8F, 0x25, 0xF0, 0x8D, 0x58, 0xF2, 0x27, 0x73, 0xA6, 0x0C, 0xD9,
    0xF6, 0x23, 0x89, 0x5C, 0x08, 0xDD, 0x77, 0xA2, 0xDF, 0x0A, 0xA0, 0x75, 0x21, 0xF4, 0x5E, 0x8B,
    0x9D, 0x48, 0xE2, 0x37, 0x63, 0xB6, 0x1C, 0xC9, 0xB4, 0x61, 0xCB, 0x1E, 0x4A, 0x9F, 0x35, 0xE0,
    0xCF, 0x1A, 0xB0, 0x65, 0x31, 0xE4, 0x4E, 0x9B, 0xE6, 0x33, 0x99, 0x4C, 0x18, 0xCD, 0x67, 0xB2,
    0x39, 0xEC, 0x46, 0x93, 0xC7, 0x12, 0xB8, 0x6D, 0x10, 0xC5, 0x6F, 0xBA, 0xEE, 0x3B, 0x91, 0x44,
    0x6B, 0xBE, 0x14, 0xC1, 0x95, 0x40, 0xEA, 0x3F, 0x42, 0x97, 0x3D, 0xE8, 0xBC, 0x69, 0xC3, 0x16,
    0xEF, 0x3A, 0x90, 0x45, 0x11, 0xC4, 0x6E, 0xBB, 0xC6, 0x13, 0xB9, 0x6C, 0x38, 0xED, 0x47, 0x92,
    0xBD, 0x68, 0xC2, 0x17, 0x43, 0x96, 0x3C, 0xE9, 0x94, 0x41, 0xEB, 0x3E, 0x6A, 0xBF, 0x15, 0xC0,
    0x4B, 0x9E, 0x34, 0xE1, 0xB5, 0x60, 0xCA, 0x1F, 0x62, 0xB7, 0x1D, 0xC8, 0x9C, 0x49, 0xE3, 0x36,
    0x19, 0xCC, 0x66, 0xB3, 0xE7, 0x32, 0x98, 0x4D, 0x30, 0xE5, 0x4F, 0x9A, 0xCE, 0x1B, 0xB1, 0x64,
    0x72, 0xA7, 0x0D, 0xD8, 0x8C, 0x59, 0xF3, 0x26, 0x5B, 0x8E, 0x24, 0xF1, 0xA5, 0x70, 0xDA, 0x0F,
    0x20, 0xF5, 0x5F, 0x8A, 0xDE, 0x0B, 0xA1, 0x74, 0x09, 0xDC, 0x76, 0xA3, 0xF7, 0x22, 0x88, 0x5D,
    0xD6, 0x03, 0xA9, 0x7C, 0x28, 0xFD, 0x57, 0x82, 0xFF, 0x2A, 0x80, 0x55, 0x01, 0xD4, 0x7E, 0xAB,
    0x84, 0x51, 0xFB, 0x2E, 0x7A, 0xAF, 0x05, 0xD0, 0xAD, 0x78, 0xD2, 0x07, 0x53, 0x86, 0x2C, 0xF9
};

static uint8_t crsf_crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc = crc8_table[crc ^ data[i]];
    }
    return crc;
}

static void crsf_unpack_rc_channels(const uint8_t *p) {
    crsf_data.channels[0]  = (uint16_t)((p[0]       | p[1]  << 8) & 0x07FF);
    crsf_data.channels[1]  = (uint16_t)((p[1]  >> 3 | p[2]  << 5) & 0x07FF);
    crsf_data.channels[2]  = (uint16_t)((p[2]  >> 6 | p[3]  << 2 | p[4] << 10) & 0x07FF);
    crsf_data.channels[3]  = (uint16_t)((p[4]  >> 1 | p[5]  << 7) & 0x07FF);
    crsf_data.channels[4]  = (uint16_t)((p[5]  >> 4 | p[6]  << 4) & 0x07FF);
    crsf_data.channels[5]  = (uint16_t)((p[6]  >> 7 | p[7]  << 1 | p[8] << 9) & 0x07FF);
    crsf_data.channels[6]  = (uint16_t)((p[8]  >> 2 | p[9]  << 6) & 0x07FF);
    crsf_data.channels[7]  = (uint16_t)((p[9]  >> 5 | p[10] << 3) & 0x07FF);
    crsf_data.channels[8]  = (uint16_t)((p[11]      | p[12] << 8) & 0x07FF);
    crsf_data.channels[9]  = (uint16_t)((p[12] >> 3 | p[13] << 5) & 0x07FF);
    crsf_data.channels[10] = (uint16_t)((p[13] >> 6 | p[14] << 2 | p[15] << 10) & 0x07FF);
    crsf_data.channels[11] = (uint16_t)((p[15] >> 1 | p[16] << 7) & 0x07FF);
    crsf_data.channels[12] = (uint16_t)((p[16] >> 4 | p[17] << 4) & 0x07FF);
    crsf_data.channels[13] = (uint16_t)((p[17] >> 7 | p[18] << 1 | p[19] << 9) & 0x07FF);
    crsf_data.channels[14] = (uint16_t)((p[19] >> 2 | p[20] << 6) & 0x07FF);
    crsf_data.channels[15] = (uint16_t)((p[20] >> 5 | p[21] << 3) & 0x07FF);
}

static void crsf_unpack_link_stats(const uint8_t *p) {
    crsf_data.uplink_rssi_1   = p[0];
    crsf_data.uplink_rssi_2   = p[1];
    crsf_data.uplink_lq       = p[2];
    crsf_data.uplink_snr      = (int8_t)p[3];
    crsf_data.active_antenna  = p[4];
    crsf_data.rf_mode         = p[5];
    crsf_data.uplink_tx_power = p[6];
    crsf_data.downlink_rssi   = p[7];
    crsf_data.downlink_lq     = p[8];
    crsf_data.downlink_snr    = (int8_t)p[9];
}
void CRSF_ProcessBuffer(const uint8_t *buf, uint16_t len){
    uint16_t idx = 0;
    while (idx + 3 < len){
        if(buf[idx] != CRSF_ADDRESS_FC && buf[idx] != 0x00){
            idx++;
            continue;
        }
        uint16_t frame_len = buf[idx + 1];
        uint16_t total_package_size = frame_len + 2;
        if (frame_len < 2 || frame_len > 62 ||idx + total_package_size  > len){
            idx++;
            continue;
        }
        uint8_t rx_crc = buf[idx + total_package_size - 1];
        uint8_t calc_crc = crsf_crc8(&buf[idx + 2], (uint8_t)(frame_len - 1u));
        if (rx_crc == calc_crc){
            uint8_t frame_type = buf[idx + 2];
            const uint8_t *payload = &buf[idx + 3];
            switch (frame_type){
                case CRSF_RC_CHANNELS:
                    if (frame_len >= 24u) {
                        crsf_unpack_rc_channels(payload);
                        crsf_data.last_frame_tick = HAL_GetTick();
                    }
                    break;
                case CRSF_LINK_STATISTICS:
                    if (frame_len >= 12u) crsf_unpack_link_stats(payload);
                    break;
                default:
                    break;
            }
            idx += total_package_size;
        }else{
            idx++;
        }      
    }
}

void CRSF_Init(void){
    __HAL_UART_CLEAR_OREFLAG(&huart_rc);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart_rc, rx_dma_buf, sizeof(rx_dma_buf));
    __HAL_DMA_DISABLE_IT(huart_rc.hdmarx, DMA_IT_HT);
}

void CRSF_UART_RxEventCallback(uint16_t size){
    CRSF_ProcessBuffer(rx_dma_buf, size);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart_rc, rx_dma_buf, sizeof(rx_dma_buf));
    __HAL_DMA_DISABLE_IT(huart_rc.hdmarx, DMA_IT_HT);
}

void CRSF_UART_ErrorCallback(void){
    __HAL_UART_CLEAR_OREFLAG(&huart_rc);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart_rc, rx_dma_buf, sizeof(rx_dma_buf));
    __HAL_DMA_DISABLE_IT(huart_rc.hdmarx, DMA_IT_HT);
}

uint16_t CRSF_RawToPWM_us(uint16_t raw){
    if(raw < CRSF_RC_MIN) raw = CRSF_RC_MIN;
    if(raw > CRSF_RC_MAX) raw = CRSF_RC_MAX;
    return (uint16_t)(((raw - CRSF_RC_MIN) * 1000u) / (CRSF_RC_MAX - CRSF_RC_MIN) + 1000u);
}

float CRSF_RawToNorm(uint16_t raw){
    if (raw < CRSF_RC_MIN) raw = CRSF_RC_MIN;
    if (raw > CRSF_RC_MAX) raw = CRSF_RC_MAX;
    float half_span = 0.5f * (float)(CRSF_RC_MAX - CRSF_RC_MIN);
    float v = ((float)raw - (float)CRSF_RC_MID) / half_span;
    if (v >  1.0f) v =  1.0f;
    if (v < -1.0f) v = -1.0f;
    return v;
}

float CRSF_RawToThrottle(uint16_t raw){
    if (raw <= CRSF_RC_MIN) return 0.0f;
    if (raw >= CRSF_RC_MAX) return 1.0f;
    return (float)(raw - CRSF_RC_MIN) / (float)(CRSF_RC_MAX - CRSF_RC_MIN);
}

bool CRSF_IsAlive(void){
    return (crsf_data.last_frame_tick != 0) && ((HAL_GetTick() - crsf_data.last_frame_tick) < CRSF_TIMEOUT_MS);
}
