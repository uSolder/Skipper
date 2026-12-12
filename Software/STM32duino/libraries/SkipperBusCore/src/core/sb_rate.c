/*
 * Skipper bus core: the bus's bit rate.
 *
 * No node sets the rate. Every node finds it: it listens on each entry of
 * sb_bitrates in turn for SB_BITRATE_LISTEN_MS, starting with the one it
 * found last, in a mode that acknowledges valid frames but sends nothing
 * else, not even an error flag, so a wrong guess never disturbs the bus. A
 * frame received is a frame whose CRC checked at that rate, so the first
 * one ends the search.
 *
 * Acknowledging matters on a bus of two: without anyone's acknowledge the
 * other node's frame fails at its end, and nobody receives it as valid.
 *
 * A whole round of the table with no frame and no error means a quiet bus,
 * not a bus at another rate: the node joins at the rate it started the
 * round with, so nodes find each other with nobody in charge. The round's
 * last entry gets a random extra 0-499 ms, so of nodes that start together
 * one joins first and the others find it. Errors with no frame for
 * SB_BITRATE_LOST_MS start the search again. Two boards stored at different
 * rates could keep missing each other: a node that lost the bus twice
 * without hearing a frame joins a quiet bus at the default rate, entry 0.
 *
 * Any node can move the bus to another rate (sb_bitrate_request): it sends
 * [entry, delay ms] on SB_COB_BITRATE, and every node switches that long
 * after, stores the rate and sends a heartbeat. If the requester hears
 * nothing at the new rate within SB_BITRATE_CONFIRM_MS, nobody followed:
 * it goes back to the last rate it heard frames at. A node that missed the
 * request finds the new rate by searching.
 */
#include "sb_internal.h"

const sb_bitrate_t sb_bitrates[SB_BITRATE_COUNT] = {
  { SB_NOMINAL_BITRATE, SB_DATA_BITRATE },   /* 100 kbit/s, 1 Mbit/s */
  { 125000UL, 1000000UL },
  { 250000UL, 1000000UL },
  { 250000UL, 2000000UL },
  { 500000UL, 2000000UL },
  { 500000UL, 5000000UL },
  { 1000000UL, 2000000UL },
  { 1000000UL, 5000000UL },
};

int sb_bitrate_find(uint32_t nominal, uint32_t data)
{
  for (int i = 0; i < SB_BITRATE_COUNT; i++) {
    if (sb_bitrates[i].nominal == nominal && sb_bitrates[i].data == data) {
      return i;
    }
  }
  return -1;
}

bool sb_set_bitrate(sb_node_t *n, int index)
{
  if (index >= SB_BITRATE_COUNT || index < -1) {
    return false;
  }
  n->rate.fixed = index >= 0;
  if (index >= 0) {
    n->rate.index = (uint8_t)index;
  }
  return true;
}

int sb_bitrate(sb_node_t *n)
{
  return n->rate.searching ? -1 : n->rate.index;
}

static uint8_t normal_mode(sb_node_t *n)
{
  return n->silent ? SB_CAN_SILENT : SB_CAN_NORMAL;
}

static void set_rate(sb_node_t *n, uint8_t mode)
{
  const sb_bitrate_t *r = &sb_bitrates[n->rate.index];
  n->port.bitrate(n->port.context, r->nominal, r->data, mode);
  /* Frames from before the switch say nothing about this rate. */
  n->rx_tail = n->rx_head;
  if (n->port.bus_errors) {
    n->port.bus_errors(n->port.context);
  }
}

static bool errors(sb_node_t *n)
{
  return n->port.bus_errors != NULL && n->port.bus_errors(n->port.context);
}

/* Store the rate in use for the next start. true if it changed. */
static bool remember(sb_node_t *n)
{
  if (n->sniffer || n->stored.bitrate == n->rate.index) {
    return false;
  }
  n->stored.bitrate = n->rate.index;
  sb_store_write(n);
  return true;
}

static void search(sb_node_t *n)
{
  n->rate.searching = true;
  n->rate.pending = false;
  n->rate.confirming = false;
  n->rate.first = n->rate.index;
  n->rate.round_errors = false;
  n->rate.extra = (uint16_t)(sb_random(n) % 500u);
  n->rate.since = sb_now(n);
  n->state = SB_STATE_BOOTUP;
  sb_lock(n);
  n->tx_tail = n->tx_head;   /* nothing goes out while searching */
  sb_unlock(n);
  set_rate(n, n->silent ? SB_CAN_SILENT : SB_CAN_LISTEN);
}

static void join(sb_node_t *n)
{
  /* Keep what arrived: it came at this rate and is valid. */
  uint16_t tail = n->rx_tail;
  set_rate(n, normal_mode(n));
  n->rx_tail = tail;
  n->rate.searching = false;
  n->rate.errors = false;
  n->rate.good = n->rate.index;
  n->rate.since = sb_now(n);
  if (n->sniffer) {
    n->state = SB_STATE_UNCONFIGURED;
    return;
  }
  remember(n);
  sb_reset_communication(n);
}

/* Switch while running: the node keeps its ID and state. */
static void move_to(sb_node_t *n, uint8_t index)
{
  n->rate.index = index;
  set_rate(n, normal_mode(n));
  remember(n);
  n->rate.errors = false;
  n->rate.since = sb_now(n);
  sb_heartbeat_now(n);   /* so the others hear us at once */
}

static bool can_follow(sb_node_t *n)
{
  return n->port.bitrate != NULL && !n->rate.fixed && !n->rate.searching && n->started;
}

static void schedule(sb_node_t *n, uint8_t index, uint16_t delay_ms)
{
  n->rate.pending = true;
  n->rate.next = index;
  n->rate.switch_at = sb_now(n) + delay_ms;
}

bool sb_bitrate_request(sb_node_t *n, int index)
{
  if (!can_follow(n) || index < 0 || index >= SB_BITRATE_COUNT) {
    return false;
  }
  sb_frame_t f;
  sb_frame_init(&f, SB_COB_BITRATE, 3);
  f.data[0] = (uint8_t)index;
  sb_put16(&f.data[1], SB_BITRATE_SWITCH_MS);
  if (!sb_queue(n, &f)) {
    return false;
  }
  sb_lock(n);   /* sb_process() may run in an interrupt */
  schedule(n, (uint8_t)index, SB_BITRATE_SWITCH_MS);
  n->rate.requested = true;
  n->rate.confirming = false;
  n->rate.good = n->rate.index;   /* where to come back to */
  sb_unlock(n);
  return true;
}

void sb_rate_receive(sb_node_t *n, const sb_frame_t *f)
{
  if (!can_follow(n) || f->length < 3 || f->data[0] >= SB_BITRATE_COUNT) {
    return;
  }
  schedule(n, f->data[0], sb_get16(&f->data[1]));
  n->rate.requested = false;
}

bool sb_rate_start(sb_node_t *n)
{
  n->rate.searching = false;
  n->rate.pending = false;
  n->rate.confirming = false;
  n->rate.lost = 0;
  if (n->port.bitrate == NULL) {
    return false;   /* the application set the controller up */
  }
  if (n->rate.fixed) {
    /* A changed rate: modules on the bus have to search for it, which
     * sb_bus_find() waits for. */
    n->rate.changed = remember(n);
    n->rate.good = n->rate.index;
    set_rate(n, normal_mode(n));
    return false;
  }
  n->rate.index = n->stored.bitrate < SB_BITRATE_COUNT ? n->stored.bitrate : 0;
  search(n);
  return true;
}

bool sb_rate_poll(sb_node_t *n)
{
  bool error = errors(n);   /* every time: see bus_errors in sb_port_t */
  if (n->port.bitrate == NULL || n->rate.fixed) {
    return false;
  }
  uint32_t now = sb_now(n);
  bool received = n->rx_tail != n->rx_head;

  if (!n->rate.searching) {
    if (n->rate.pending && (int32_t)(now - n->rate.switch_at) >= 0) {
      n->rate.pending = false;
      if (n->rate.next != n->rate.index) {
        move_to(n, n->rate.next);
        n->rate.confirming = n->rate.requested;
        n->rate.confirm_since = now;
      }
      return false;
    }
    if (error) {
      n->rate.errors = true;
    }
    if (received) {
      n->rate.errors = false;
      n->rate.since = now;
      n->rate.lost = 0;
      n->rate.confirming = false;   /* somebody came along */
      n->rate.good = n->rate.index;
    } else if (n->rate.confirming) {
      if (now - n->rate.confirm_since >= SB_BITRATE_CONFIRM_MS) {
        n->rate.confirming = false;   /* nobody followed: back to where they are */
        move_to(n, n->rate.good);
      }
    } else if (n->rate.errors && now - n->rate.since >= SB_BITRATE_LOST_MS) {
      if (n->rate.lost < 255) {
        n->rate.lost++;
      }
      search(n);   /* from the rate we had: most likely still right */
      return true;
    }
    return false;
  }

  if (received) {
    n->rate.lost = 0;
    join(n);
    return false;
  }
  if (error) {
    n->rate.round_errors = true;
  }
  uint8_t next = (uint8_t)((n->rate.index + 1u) % SB_BITRATE_COUNT);
  uint32_t listen = SB_BITRATE_LISTEN_MS + (next == n->rate.first ? n->rate.extra : 0u);
  if (now - n->rate.since < listen) {
    return true;
  }
  if (next == n->rate.first) {
    if (!n->rate.round_errors) {
      /* A quiet bus: the rate we started with, or after losing the bus
       * twice in a row, the default, where everyone ends up. */
      n->rate.index = n->rate.lost >= 2 ? 0 : n->rate.first;
      join(n);
      return false;
    }
    n->rate.round_errors = false;
    n->rate.extra = (uint16_t)(sb_random(n) % 500u);
  }
  n->rate.index = next;
  n->rate.since = now;
  set_rate(n, n->silent ? SB_CAN_SILENT : SB_CAN_LISTEN);
  return true;
}
