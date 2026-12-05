#include "transmit.h"
#include "hal.h"

// BeeFlightState_t wire order, little-endian on STM32. CRC is sent MSB first.
typedef struct {
    uint8_t header, seq, type, length;
    uint16_t z;
    int16_t vx, vy, vz, yaw, yaw_rate, pitch, roll;
    uint8_t crc_hi, crc_lo;
} DeckFlightFrame;

_Static_assert(sizeof(DeckFlightFrame) == 22, "Deck flight frame layout");

static int16_t quantize_signed(float value)
{
    return (int16_t)lroundf(fminf(INT16_MAX, fmaxf(INT16_MIN, value)));
}

static uint16_t crc16_xmodem(const uint8_t *data, size_t len)
{
    uint16_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
        }
    }
    return crc;
}

void deck_transmit_flight_state(void)
{
    static DeckFlightFrame frame = {.header = 0xAA, .type = 1, .length = 16};
    static uint8_t seq;
    // The interrupt-driven sender retains the buffer until TX completes.
    HAL_UART_StateTypeDef uart = s3_state();
    if (uart != HAL_UART_STATE_READY && uart != HAL_UART_STATE_BUSY_RX) {
        return;
    }
    DeckFlightState state;
    if (!deck_read_flight_state(&state)) {
        return;
    }
    frame.seq = seq;
    frame.z = (uint16_t)lroundf(fminf(UINT16_MAX, fmaxf(0.0f, state.z)));
    frame.vx = quantize_signed(state.vx);
    frame.vy = quantize_signed(state.vy);
    frame.vz = quantize_signed(state.vz);
    frame.yaw = quantize_signed(state.yaw * 10000.0f);
    frame.yaw_rate = quantize_signed(state.yaw_rate * 10000.0f);
    frame.pitch = quantize_signed(state.pitch * 10000.0f);
    frame.roll = quantize_signed(state.roll * 10000.0f);
    uint16_t crc = crc16_xmodem((const uint8_t *)&frame, offsetof(DeckFlightFrame, crc_hi));
    frame.crc_hi = (uint8_t)(crc >> 8);
    frame.crc_lo = (uint8_t)crc;
    if (s3_send_buf((uint8_t *)&frame, sizeof(frame)) == HAL_OK) {
        ++seq;
#if DECK_USB_SPEED_LOG
        static uint32_t last_log_ms;
        const uint32_t now_ms = HAL_GetTick();
        if (now_ms - last_log_ms >= 200u) {
            last_log_ms = now_ms;
            usb_printf("H7_TX seq=%u vx_est_m_s=%.3f vy_est_m_s=%.3f "
                       "vx_cm_s=%d vy_cm_s=%d vz_cm_s=%d\r\n",
                       (unsigned int)frame.seq, state.vx * 0.01, state.vy * 0.01,
                       (int)frame.vx, (int)frame.vy, (int)frame.vz);
        }
#endif
    }
}
