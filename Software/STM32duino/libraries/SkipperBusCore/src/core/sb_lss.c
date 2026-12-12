/*
 * Skipper bus core: LSS (layer setting services).
 *
 * 8-byte messages, command in byte 0, sent as CAN FD frames: requests on 7E5h, replies on 7E4h. The LSS address is the
 * 128-bit identity in 1018h: vendor, product code, revision, serial number.
 *
 * Skipper bus rule: when a node leaves LSS configuration state with a new
 * node ID, it applies it at once (reset communication). An unconfigured
 * node (FFh) only takes part in LSS.
 */
#include "sb_internal.h"

#define LSS_SWITCH_GLOBAL      0x04
#define LSS_CONFIGURE_NODE_ID  0x11
#define LSS_CONFIGURE_BIT_TIMING 0x13
#define LSS_STORE              0x17
#define LSS_SELECT_VENDOR      0x40   /* ..0x43: product, revision, serial */
#define LSS_SELECT_REPLY       0x44
#define LSS_IDENTIFY_REPLY     0x4F
#define LSS_FASTSCAN           0x51
#define LSS_INQUIRE_VENDOR     0x5A   /* ..0x5D: product, revision, serial */
#define LSS_INQUIRE_NODE_ID    0x5E

#define FASTSCAN_START 0x80

/* ---- Slave --------------------------------------------------------------------- */

static void reply(sb_node_t *n, uint8_t command, uint8_t b1, uint32_t value)
{
  sb_frame_t f;
  sb_frame_init(&f, SB_COB_LSS_RESPONSE, 8);
  f.data[0] = command;
  if (command >= LSS_INQUIRE_VENDOR && command < LSS_INQUIRE_NODE_ID) {
    sb_put32(&f.data[1], value);
  } else {
    f.data[1] = b1;
  }
  sb_queue(n, &f);
}

static void leave_configuration(sb_node_t *n)
{
  n->lss.configuration = false;
  if (n->pending_id != n->node_id) {
    sb_reset_communication(n);
  }
}

void sb_lss_slave_receive(sb_node_t *n, const sb_frame_t *f)
{
  if (f->length < 8) {
    return;
  }
  const uint8_t *d = f->data;
  uint8_t command = d[0];

  switch (command) {
  case LSS_SWITCH_GLOBAL:
    n->lss.selective = 0;
    if (d[1] == 1) {
      n->lss.configuration = true;
    } else if (d[1] == 0 && n->lss.configuration) {
      leave_configuration(n);
    }
    return;

  case LSS_SELECT_VENDOR:
  case LSS_SELECT_VENDOR + 1:
  case LSS_SELECT_VENDOR + 2:
  case LSS_SELECT_VENDOR + 3: {
    uint8_t part = (uint8_t)(command - LSS_SELECT_VENDOR);
    if (part == n->lss.selective && sb_get32(&d[1]) == n->identity[part]) {
      n->lss.selective++;
      if (n->lss.selective == 4) {
        n->lss.selective = 0;
        n->lss.configuration = true;
        reply(n, LSS_SELECT_REPLY, 0, 0);
      }
    } else {
      n->lss.selective = 0;
    }
    return;
  }

  case LSS_FASTSCAN: {
    /* Only unconfigured nodes in waiting state answer. */
    if (n->lss.configuration || n->node_id != SB_UNCONFIGURED) {
      return;
    }
    uint32_t number = sb_get32(&d[1]);
    uint8_t bit = d[5], part = d[6], next = d[7];
    if (bit == FASTSCAN_START) {
      n->lss.fastscan_pos = 0;
      reply(n, LSS_IDENTIFY_REPLY, 0, 0);
      return;
    }
    if (bit > 31 || part > 3 || next > 3 || part != n->lss.fastscan_pos) {
      return;
    }
    uint32_t mask = 0xFFFFFFFFUL << bit;
    if (((n->identity[part] ^ number) & mask) != 0) {
      return;
    }
    reply(n, LSS_IDENTIFY_REPLY, 0, 0);
    if (bit == 0) {
      if (next < part) {
        n->lss.configuration = true;   /* whole identity matched */
      } else {
        n->lss.fastscan_pos = next;
      }
    }
    return;
  }

  default:
    break;
  }

  /* The rest only in configuration state. */
  if (!n->lss.configuration) {
    return;
  }
  switch (command) {
  case LSS_CONFIGURE_NODE_ID:
    if ((d[1] >= 1 && d[1] <= 127) || d[1] == SB_UNCONFIGURED) {
      n->pending_id = d[1];
      reply(n, LSS_CONFIGURE_NODE_ID, 0, 0);
    } else {
      reply(n, LSS_CONFIGURE_NODE_ID, 1, 0);
    }
    break;
  case LSS_CONFIGURE_BIT_TIMING:
    reply(n, LSS_CONFIGURE_BIT_TIMING, 1, 0);   /* nodes find the manager's rate by listening */
    break;
  case LSS_STORE:
    if (n->port.save == NULL) {
      reply(n, LSS_STORE, 1, 0);
    } else {
      n->stored.node_id = n->pending_id;
      reply(n, LSS_STORE, sb_store_write(n) ? 0 : 2, 0);
    }
    break;
  case LSS_INQUIRE_VENDOR:
  case LSS_INQUIRE_VENDOR + 1:
  case LSS_INQUIRE_VENDOR + 2:
  case LSS_INQUIRE_VENDOR + 3:
    reply(n, command, 0, n->identity[command - LSS_INQUIRE_VENDOR]);
    break;
  case LSS_INQUIRE_NODE_ID:
    reply(n, LSS_INQUIRE_NODE_ID, n->node_id, 0);
    break;
  default:
    break;
  }
}

/* ---- Manager --------------------------------------------------------------------- */

void sb_lss_manager_receive(sb_node_t *n, const sb_frame_t *f)
{
  if (f->length < 8 || n->lss_reply.expect == 0 || f->data[0] != n->lss_reply.expect) {
    return;
  }
  if (n->lss_reply.count == 0) {
    memcpy(n->lss_reply.data, f->data, 8);
  }
  if (n->lss_reply.count < 255) {
    n->lss_reply.count++;
  }
}

/* Send a request. If `expect` is nonzero, wait up to SB_LSS_TIMEOUT_MS for
 * a reply with that command. Several nodes may answer at once with
 * identical frames; one is enough. Returns the number of replies seen. */
static int request(sb_node_t *n, const uint8_t data[8], uint8_t expect)
{
  sb_frame_t f;
  sb_frame_init(&f, SB_COB_LSS_REQUEST, 8);
  memcpy(f.data, data, 8);
  sb_lock(n);
  n->lss_reply.count = 0;
  n->lss_reply.expect = expect;
  sb_unlock(n);
  if (!sb_queue(n, &f)) {
    n->lss_reply.expect = 0;
    return -1;
  }
  if (expect == 0) {
    return 0;
  }
  uint32_t start = sb_now(n);
  while (n->lss_reply.count == 0 && sb_now(n) - start < SB_LSS_TIMEOUT_MS) {
    sb_idle(n);
  }
  n->lss_reply.expect = 0;
  return n->lss_reply.count;
}

bool sb_lss_switch_global(sb_node_t *n, bool configuration)
{
  uint8_t d[8] = { LSS_SWITCH_GLOBAL, configuration ? 1 : 0 };
  bool ok = request(n, d, 0) == 0;
  sb_wait(n, 2);   /* let the nodes act on it */
  return ok;
}

bool sb_lss_switch_selective(sb_node_t *n, const uint32_t identity[4])
{
  uint8_t d[8] = { 0 };
  for (int part = 0; part < 3; part++) {
    d[0] = (uint8_t)(LSS_SELECT_VENDOR + part);
    sb_put32(&d[1], identity[part]);
    if (request(n, d, 0) < 0) {
      return false;
    }
  }
  d[0] = LSS_SELECT_VENDOR + 3;
  sb_put32(&d[1], identity[3]);
  return request(n, d, LSS_SELECT_REPLY) > 0;
}

int sb_lss_set_node_id(sb_node_t *n, uint8_t id)
{
  uint8_t d[8] = { LSS_CONFIGURE_NODE_ID, id };
  if (request(n, d, LSS_CONFIGURE_NODE_ID) <= 0) {
    return -1;
  }
  return n->lss_reply.data[1];
}

int sb_lss_store(sb_node_t *n)
{
  uint8_t d[8] = { LSS_STORE };
  if (request(n, d, LSS_STORE) <= 0) {
    return -1;
  }
  return n->lss_reply.data[1];
}

bool sb_lss_inquire(sb_node_t *n, uint8_t command, uint32_t *value)
{
  uint8_t d[8] = { command };
  if (request(n, d, command) <= 0) {
    return false;
  }
  *value = command == LSS_INQUIRE_NODE_ID ? n->lss_reply.data[1] : sb_get32(&n->lss_reply.data[1]);
  return true;
}

static int fastscan(sb_node_t *n, uint32_t number, uint8_t bit, uint8_t part, uint8_t next)
{
  uint8_t d[8] = { LSS_FASTSCAN };
  sb_put32(&d[1], number);
  d[5] = bit;
  d[6] = part;
  d[7] = next;
  return request(n, d, LSS_IDENTIFY_REPLY);
}

bool sb_lss_fastscan(sb_node_t *n, uint32_t identity[4])
{
  if (fastscan(n, 0, FASTSCAN_START, 0, 0) <= 0) {
    return false;   /* no unconfigured node */
  }
  for (uint8_t part = 0; part < 4; part++) {
    uint32_t number = 0;
    /* Find the bits from the top: a reply means some node has a 0 there. */
    for (int bit = 31; bit >= 0; bit--) {
      if (fastscan(n, number, (uint8_t)bit, part, part) <= 0) {
        number |= 1UL << bit;
      }
    }
    /* Confirm the whole part and move that node on to the next one. */
    uint8_t next = part == 3 ? 0 : (uint8_t)(part + 1);
    if (fastscan(n, number, 0, part, next) <= 0) {
      return false;
    }
    identity[part] = number;
  }
  return true;
}
