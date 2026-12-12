/* Shared between the core's .c files. Not part of the API. */
#ifndef SB_INTERNAL_H
#define SB_INTERNAL_H

#include "sb.h"
#include <string.h>

#define SB_STORE_MAGIC 0x32434253UL   /* "SBC2" */

static inline void sb_put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void sb_put32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static inline uint16_t sb_get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t sb_get32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint32_t sb_now(sb_node_t *n) { return n->port.millis(n->port.context); }
static inline void sb_lock(sb_node_t *n) { if (n->port.lock) n->port.lock(n->port.context); }
static inline void sb_unlock(sb_node_t *n) { if (n->port.unlock) n->port.unlock(n->port.context); }

bool sb_queue(sb_node_t *n, const sb_frame_t *f);
void sb_frame_init(sb_frame_t *f, uint32_t id, uint8_t length);
void sb_idle(sb_node_t *n);
bool sb_store_write(sb_node_t *n);
bool sb_restore_defaults(sb_node_t *n);
bool sb_change_pdo_cob(sb_node_t *n, bool transmit, uint8_t number, uint32_t cob_id);

void sb_usdo_server_receive(sb_node_t *n, const sb_frame_t *f);
void sb_usdo_client_receive(sb_node_t *n, const sb_frame_t *f);
void sb_usdo_poll(sb_node_t *n);
void sb_lss_slave_receive(sb_node_t *n, const sb_frame_t *f);
void sb_lss_manager_receive(sb_node_t *n, const sb_frame_t *f);
/* Bit rate: set the controller up at start; true while searching. Each
 * ms: true while searching (nothing but bus time runs then). */
bool sb_rate_start(sb_node_t *n);
bool sb_rate_poll(sb_node_t *n);
void sb_rate_receive(sb_node_t *n, const sb_frame_t *f);
uint32_t sb_random(sb_node_t *n);
void sb_heartbeat_now(sb_node_t *n);
void sb_time_init(sb_node_t *n);
void sb_time_poll(sb_node_t *n);
void sb_time_sync_receive(sb_node_t *n, const sb_frame_t *f);
void sb_time_receive(sb_node_t *n, const sb_frame_t *f);

#endif
