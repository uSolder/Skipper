/*
 * STM32H5 port for the Skipper bus core: FDCAN1, settings in the
 * last flash sector, serial number from the chip's unique ID.
 *
 * CMSIS only (no HAL). Bare-metal use:
 *
 *   sb_h5_pins_pd0_pd1();                        // or set up the pins yourself
 *   sb_port_t port = { 0 };
 *   sb_h5_port(&port);                           // send, save, load, lock
 *   port.millis = my_millis;                     // a 1 ms clock
 *   sb_init(&node, &port);
 *   sb_h5_begin(&node, fdcan_clock_hz, SB_NOMINAL_BITRATE, SB_DATA_BITRATE);
 *   ...
 *   every 1 ms: sb_process(&node);
 *
 * The FDCAN kernel clock must be running; the port only turns on the bus
 * clock. FDCAN1_IT0_IRQHandler is defined here unless SB_H5_NO_IRQ_HANDLER
 * is defined; then call sb_h5_irq() from your own. The FDCAN interrupt gets
 * priority 0 so it can stamp frames for bus time on time; sb_process() must
 * run at the SysTick priority (or from the main loop), and the lock holds
 * back only that priority and below.
 *
 * Bus time counts TIM5, which sb_h5_port() starts; its compare channel 1
 * is the alarm for timers at bus times (priority 1, just below FDCAN). The
 * vector table is copied to RAM to take TIM5's interrupt. Set
 * port.ticks_hz to TIM5's clock if it isn't SystemCoreClock.
 *
 * The settings sector is the last 8 KB of flash. Keep the firmware out of it.
 */
#ifndef SB_STM32H5_H
#define SB_STM32H5_H

#include "../core/sb.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Start FDCAN1 for this node. data_rate == nominal_rate: no bit rate switch.
 * monitor: listen only, never acknowledge or send. */
bool sb_h5_begin(sb_node_t *node, uint32_t clock_hz, uint32_t nominal_rate, uint32_t data_rate);
bool sb_h5_begin_monitor(sb_node_t *node, uint32_t clock_hz, uint32_t nominal_rate, uint32_t data_rate);
void sb_h5_end(void);
void sb_h5_irq(void);

/* Fill in send, save, load, lock, unlock, ticks and the alarm. */
void sb_h5_port(sb_port_t *port);
bool sb_h5_send(void *context, const sb_frame_t *frame);
bool sb_h5_save(void *context, const void *data, uint16_t length);
bool sb_h5_load(void *context, void *data, uint16_t length);
void sb_h5_lock(void *context);
void sb_h5_unlock(void *context);
uint32_t sb_h5_ticks(void *context);
void sb_h5_alarm(void *context, uint32_t ticks);
void sb_h5_alarm_now(void *context);

/* 32-bit serial number made from the 96-bit unique ID. */
uint32_t sb_h5_serial(void);

/* Bus-off recoveries since start. */
uint32_t sb_h5_bus_off_count(void);

/* PD0 = FDCAN1_RX, PD1 = FDCAN1_TX (AF9), as on Skipper. */
void sb_h5_pins_pd0_pd1(void);

#ifdef __cplusplus
}
#endif

#endif
