#ifndef MOTIONBRAIN_IMU_PACKET_WINDOW_H
#define MOTIONBRAIN_IMU_PACKET_WINDOW_H

#include <stdint.h>

/* UART heartbeats can continue even if the sample timer has stopped.
   Only a successful runtime read can qualify one heartbeat. */
typedef struct {
    uint32_t read_started_ms;
    uint8_t pending;
} ImuPacketWindow;

static inline void ImuPacketSample(ImuPacketWindow *window, uint32_t started_ms, uint8_t ok)
{
    window->read_started_ms = started_ms;
    window->pending = ok;
}

static inline uint8_t ImuPacketTake(ImuPacketWindow *window, uint32_t now_ms, uint32_t period_ms)
{
    uint8_t fresh = window->pending && (uint32_t)(now_ms - window->read_started_ms) < period_ms;
    window->pending = 0U;
    return fresh;
}

#endif
