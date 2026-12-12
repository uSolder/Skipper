/*
 * STM32H5 port for the Skipper bus core: FDCAN1, settings in the
 * last flash sector, serial number from the chip's unique ID.
 *
 * CMSIS only (no HAL). Bare-metal use:
 *
 *   sb_h5_pins_pd0_pd1();                        // or set up the pins yourself
 *   sb_port_t port = { 0 };
 *   sb_h5_port(&port);                           // send, save, load, lock, bit rate
 *   port.millis = my_millis;                     // a 1 ms clock
 *   sb_init(&node, &port);
 *   sb_h5_begin(&node, fdcan_clock_hz);
 *   sb_start(&node, 0);                          // finds the bus's bit rate
 *   ...
 *   every 1 ms: sb_process(&node);
 *
 * The core starts FDCAN1 through port.bitrate: a module searches
 * sb_bitrates for the bus's rate, the manager (sb_set_bitrate) sets it.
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

/* FDCAN1 is for this node, with this kernel clock. Before sb_start(): the
 * core starts the controller with port.bitrate. */
void sb_h5_begin(sb_node_t *node, uint32_t clock_hz);
void sb_h5_end(void);
void sb_h5_irq(void);

/* Fill in send, save, load, lock, unlock, ticks, the alarm, bitrate and
 * bus_errors. */
void sb_h5_port(sb_port_t *port);
/* (Re)start FDCAN1 at these rates in a mode SB_CAN_... data_rate ==
 * nominal_rate: no bit rate switch. */
bool sb_h5_bitrate(void *context, uint32_t nominal_rate, uint32_t data_rate, uint8_t mode);
bool sb_h5_bus_errors(void *context);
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
/* Frames cancelled because nobody acknowledged them. */
uint32_t sb_h5_unheard_count(void);

/* PD0 = FDCAN1_RX, PD1 = FDCAN1_TX (AF9), as on Skipper. */
void sb_h5_pins_pd0_pd1(void);

#ifdef __cplusplus
}
#endif

#endif
