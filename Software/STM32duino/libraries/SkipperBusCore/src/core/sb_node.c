/*
 * Skipper bus core: node, NMT, heartbeat, PDOs, EMCY, storage.
 */
#include "sb_internal.h"

static const uint8_t frame_sizes[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };

uint8_t sb_dlc_length(uint8_t length)
{
  for (unsigned i = 0; i < sizeof(frame_sizes); i++) {
    if (frame_sizes[i] >= length) {
      return frame_sizes[i];
    }
  }
  return 64;
}

void sb_frame_init(sb_frame_t *f, uint32_t id, uint8_t length)
{
  memset(f, 0, sizeof(*f));
  f->id = id;
  f->length = length;
}

static bool valid_id(uint8_t id)
{
  return id >= 1 && id <= 127;
}

/* ---- Setup ----------------------------------------------------------------- */

void sb_init(sb_node_t *n, const sb_port_t *port)
{
  memset(n, 0, sizeof(*n));
  n->port = *port;
  n->identity[0] = SB_VENDOR_ID_DEFAULT;
  n->heartbeat_default = SB_HEARTBEAT_MS;
  n->heartbeat_ms = SB_HEARTBEAT_MS;
  n->node_id = SB_UNCONFIGURED;
  n->pending_id = SB_UNCONFIGURED;
  n->state = SB_STATE_UNCONFIGURED;
  sb_time_init(n);
#if SB_HEARTBEAT_WATCH
  for (int i = 0; i < 128; i++) {
    n->remote_state[i] = SB_STATE_OFFLINE;
  }
#endif
}

void sb_set_identity(sb_node_t *n, uint32_t vendor, uint32_t product, uint32_t revision, uint32_t serial)
{
  n->identity[0] = vendor;
  n->identity[1] = product;
  n->identity[2] = revision;
  n->identity[3] = serial;
}

sb_entry_t *sb_find_entry(sb_node_t *n, uint16_t index, uint8_t sub)
{
  for (int i = 0; i < n->entry_count; i++) {
    if (n->entries[i].index == index && n->entries[i].sub == sub) {
      return &n->entries[i];
    }
  }
  return NULL;
}

bool sb_add_entry(sb_node_t *n, uint16_t index, uint8_t sub, uint8_t access, volatile void *data,
                  uint16_t size, void (*on_write)(void))
{
  /* 1000h-1FFFh belong to the stack. */
  if (index < 0x2000 || data == NULL || size == 0 || (access & SB_RW) == 0) {
    return false;
  }
  sb_lock(n);
  sb_entry_t *e = sb_find_entry(n, index, sub);
  if (e == NULL && n->entry_count < SB_MAX_ENTRIES) {
    e = &n->entries[n->entry_count++];
  }
  if (e != NULL) {
    e->index = index;
    e->sub = sub;
    e->access = access;
    e->size = size;
    e->length = size;
    e->data = data;
    e->on_write = on_write;
    if (access & SB_DOMAIN) {
      e->type = SB_TYPE_DOMAIN;
    } else {
      e->type = size == 1 ? SB_TYPE_UNSIGNED8 : size == 2 ? SB_TYPE_UNSIGNED16 : size == 4 ? SB_TYPE_UNSIGNED32
              : size == 8 ? SB_TYPE_UNSIGNED64 : SB_TYPE_OCTET_STRING;
    }
  }
  sb_unlock(n);
  return e != NULL;
}

bool sb_entry_type(sb_node_t *n, uint16_t index, uint8_t sub, uint8_t type)
{
  sb_entry_t *e = sb_find_entry(n, index, sub);
  if (e == NULL) {
    return false;
  }
  e->type = type;
  return true;
}

/* ---- PDOs ------------------------------------------------------------------ */

static sb_pdo_t *pdo(sb_node_t *n, bool transmit, uint8_t number)
{
  if (number < 1 || number > SB_MAX_PDO) {
    return NULL;
  }
  return transmit ? &n->tpdo[number - 1] : &n->rpdo[number - 1];
}

bool sb_tpdo(sb_node_t *n, uint8_t number, volatile void *data, uint8_t size, uint16_t interval_ms)
{
  sb_pdo_t *p = pdo(n, true, number);
  if (p == NULL || data == NULL || size == 0 || size > 64) {
    return false;
  }
  sb_lock(n);
  p->data = data;
  p->size = size;
  p->interval = interval_ms;
  p->interval_default = interval_ms;
  p->last = sb_now(n) - interval_ms;   /* first one goes out right away */
  p->last_sent = sb_now(n) - 0x10000UL;
  p->type = SB_PDO_EVENT;
  p->used = 1;
  sb_unlock(n);
  return true;
}

bool sb_rpdo(sb_node_t *n, uint8_t number, volatile void *data, uint8_t size, void (*callback)(void))
{
  sb_pdo_t *p = pdo(n, false, number);
  if (p == NULL || data == NULL || size == 0 || size > 64) {
    return false;
  }
  sb_lock(n);
  p->data = data;
  p->size = size;
  p->callback = callback;
  p->updated = 0;
  p->seen = 0;
  p->type = SB_PDO_EVENT;
  p->used = 1;
  sb_unlock(n);
  return true;
}

/* Changed over the bus (1400h/1800h): lasts until reset, unless saved. */
bool sb_change_pdo_cob(sb_node_t *n, bool transmit, uint8_t number, uint32_t cob_id)
{
  sb_pdo_t *p = pdo(n, transmit, number);
  if (p == NULL || ((cob_id & 0x7FFFFFFFUL) > 0x7FF)) {
    return false;
  }
  sb_lock(n);
  p->cob_id = cob_id;
  sb_unlock(n);
  return true;
}

/* Set by the application: also the default after a reset. */
bool sb_set_pdo_cob(sb_node_t *n, bool transmit, uint8_t number, uint32_t cob_id)
{
  if (!sb_change_pdo_cob(n, transmit, number, cob_id)) {
    return false;
  }
  pdo(n, transmit, number)->cob_default = cob_id;
  return true;
}

uint32_t sb_pdo_cob(sb_node_t *n, bool transmit, uint8_t number)
{
  sb_pdo_t *p = pdo(n, transmit, number);
  if (p == NULL || !p->used) {
    return SB_COB_INVALID;
  }
  if (p->cob_id != 0) {
    return p->cob_id;
  }
  if (!valid_id(n->node_id) || number > 4) {
    return SB_COB_INVALID;   /* PDOs above 4 have no predefined ID */
  }
  return (transmit ? SB_COB_TPDO(number) : SB_COB_RPDO(number)) + n->node_id;
}

static bool send_tpdo(sb_node_t *n, sb_pdo_t *p, uint8_t number)
{
  uint32_t cob = sb_pdo_cob(n, true, number);
  if (cob & SB_COB_INVALID) {
    return true;   /* switched off: nothing to do */
  }
  sb_frame_t f;
  sb_frame_init(&f, cob, p->size);
  sb_lock(n);
  memcpy(f.data, (const void *)p->data, p->size);
  sb_unlock(n);
  return sb_queue(n, &f);
}

bool sb_tpdo_send(sb_node_t *n, uint8_t number)
{
  sb_pdo_t *p = pdo(n, true, number);
  if (p == NULL || !p->used) {
    return false;
  }
  p->send_now = 1;
  return true;
}

/* ---- Storage ----------------------------------------------------------------- */

static uint32_t crc32(const uint8_t *data, size_t length)
{
  uint32_t crc = 0xFFFFFFFFUL;
  while (length--) {
    crc ^= *data++;
    for (int i = 0; i < 8; i++) {
      crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1)));
    }
  }
  return ~crc;
}

static void store_defaults(sb_store_t *s)
{
  memset(s, 0, sizeof(*s));
  s->magic = SB_STORE_MAGIC;
  s->node_id = SB_UNCONFIGURED;
  s->heartbeat_ms = 0xFFFF;               /* 0xFFFF: use the application's value */
  for (int i = 0; i < SB_MAX_PDO; i++) {
    s->tpdo_interval[i] = 0xFFFF;
    s->tpdo_type[i] = SB_PDO_EVENT;
    s->rpdo_type[i] = SB_PDO_EVENT;
  }
}

bool sb_store_write(sb_node_t *n)
{
  if (n->port.save == NULL) {
    return false;
  }
  n->stored.magic = SB_STORE_MAGIC;
  n->stored.crc = crc32((const uint8_t *)&n->stored, offsetof(sb_store_t, crc));
  n->stored_valid = true;
  return n->port.save(n->port.context, &n->stored, sizeof(sb_store_t));
}

static void store_load(sb_node_t *n)
{
  sb_store_t s;
  n->stored_valid = false;
  if (n->port.load != NULL && n->port.load(n->port.context, &s, sizeof(s)) && s.magic == SB_STORE_MAGIC
      && s.crc == crc32((const uint8_t *)&s, offsetof(sb_store_t, crc))) {
    n->stored = s;
    n->stored_valid = true;
  } else {
    store_defaults(&n->stored);
  }
}

/* 1010h: save the communication settings. The node ID stays as stored. */
bool sb_save(sb_node_t *n)
{
  sb_lock(n);
  n->stored.heartbeat_ms = n->heartbeat_ms;
  for (int i = 0; i < SB_MAX_PDO; i++) {
    n->stored.tpdo_cob[i] = n->tpdo[i].cob_id != n->tpdo[i].cob_default ? n->tpdo[i].cob_id : 0;
    n->stored.rpdo_cob[i] = n->rpdo[i].cob_id != n->rpdo[i].cob_default ? n->rpdo[i].cob_id : 0;
    n->stored.tpdo_interval[i] = n->tpdo[i].interval;
    n->stored.tpdo_inhibit[i] = n->tpdo[i].inhibit;
    n->stored.tpdo_type[i] = n->tpdo[i].type;
    n->stored.tpdo_sync_start[i] = n->tpdo[i].sync_start;
    n->stored.rpdo_type[i] = n->rpdo[i].type;
  }
  sb_unlock(n);
  return sb_store_write(n);
}

/* 1011h: forget saved communication settings (applies at the next reset). */
bool sb_restore_defaults(sb_node_t *n)
{
  uint8_t id = n->stored.node_id;
  store_defaults(&n->stored);
  n->stored.node_id = id;
  return sb_store_write(n);
}

/* ---- Start and NMT ------------------------------------------------------------ */

static void set_state(sb_node_t *n, uint8_t state)
{
  if (n->state == state) {
    return;
  }
  n->state = state;
  /* Tell the others straight away rather than at the next heartbeat. */
  n->heartbeat_last = sb_now(n) - n->heartbeat_ms;
  if (n->on_state) {
    n->on_state(n, state);
  }
}

/* Heartbeat and boot-up: the state, then our serial number, so every node
 * knows which board is behind each node ID, and whether the ID is fixed. */
static void heartbeat_frame(sb_node_t *n, sb_frame_t *f, uint8_t state)
{
  sb_frame_init(f, SB_COB_HEARTBEAT + n->node_id, SB_HEARTBEAT_LENGTH);
  f->data[0] = state;
  sb_put32(&f->data[1], n->identity[3]);
  f->data[5] = n->fixed_id != 0 ? SB_HEARTBEAT_FIXED_ID : 0;
}

/* ---- Claiming a node ID -------------------------------------------------------- */

static bool seen(sb_node_t *n, uint8_t id)
{
  return (n->claim.seen[id / 32] & (1UL << (id % 32))) != 0;
}

static void mark_seen(sb_node_t *n, uint8_t id)
{
  n->claim.seen[id / 32] |= 1UL << (id % 32);
}

/* The preferred ID if nobody has it, else the next free one after it. */
static uint8_t pick_id(sb_node_t *n, uint8_t preferred)
{
  const uint8_t count = 128 - SB_FIRST_CLAIM_ID;
  if (preferred < SB_FIRST_CLAIM_ID || preferred > 127) {
    preferred = (uint8_t)(SB_FIRST_CLAIM_ID + n->identity[3] % count);
  }
  for (uint8_t i = 0; i < count; i++) {
    uint8_t id = (uint8_t)(SB_FIRST_CLAIM_ID + (preferred - SB_FIRST_CLAIM_ID + i) % count);
    if (!seen(n, id)) {
      return id;
    }
  }
  return SB_UNCONFIGURED;
}

static void claim_start(sb_node_t *n)
{
  uint32_t now = sb_now(n);
  memset(n->claim.seen, 0, sizeof(n->claim.seen));
  n->claim.active = true;
  n->claim.since = now;
  /* 0-63 ms more, so nodes that start together don't claim together. */
  n->claim.wait = SB_CLAIM_LISTEN_MS + sb_random(n) % 64u;
}

/* Different on boards that start together: from the serial number and the
 * fast clock, whose count at this moment differs from board to board. */
uint32_t sb_random(sb_node_t *n)
{
  uint32_t mix = n->identity[3] ^ sb_now(n);
  if (n->port.ticks != NULL) {
    mix ^= n->port.ticks(n->port.context) * 0x9E3779B9UL;
  }
  mix ^= mix >> 16;
  mix *= 0x85EBCA6BUL;
  mix ^= mix >> 13;
  return mix;
}

/* Send the heartbeat at the next sb_process(). */
void sb_heartbeat_now(sb_node_t *n)
{
  n->heartbeat_last = sb_now(n) - n->heartbeat_ms;
}

static void claim_poll(sb_node_t *n)
{
  if (!n->claim.active || sb_now(n) - n->claim.since < n->claim.wait) {
    return;
  }
  n->claim.active = false;
  uint8_t id = pick_id(n, n->claim.preferred);
  if (!valid_id(id)) {
    claim_start(n);   /* every ID taken: listen again */
    return;
  }
  n->pending_id = id;
  if (n->stored.node_id != id && n->port.save != NULL) {
    n->stored.node_id = id;
    sb_store_write(n);
  }
  sb_reset_communication(n);
}

/* Another node sends heartbeats with our claimed ID: the lower serial
 * number keeps it. A node with a fixed ID, or one that doesn't say who it
 * is (plain CANopen), always keeps it. */
static void claim_conflict(sb_node_t *n, const sb_frame_t *f)
{
  int order = 1;
  if (f->length >= SB_HEARTBEAT_LENGTH && !(f->data[5] & SB_HEARTBEAT_FIXED_ID)) {
    uint32_t theirs = sb_get32(&f->data[1]);
    order = n->identity[3] < theirs ? -1 : n->identity[3] > theirs ? 1 : 0;
  }
  if (order < 0) {
    n->heartbeat_last = sb_now(n) - n->heartbeat_ms;   /* ours: tell them now */
    return;
  }
  if (order == 0) {
    return;   /* the same serial number twice: nothing to decide on */
  }
  uint8_t old = n->node_id;
  uint8_t id = pick_id(n, (uint8_t)(old + 1));
  n->claim.preferred = id;
  n->pending_id = id;
  if (valid_id(id) && n->port.save != NULL) {
    n->stored.node_id = id;
    sb_store_write(n);
  }
  sb_reset_communication(n);   /* boots with the new ID, or claims again */
}

uint8_t sb_find_node(sb_node_t *n, uint32_t serial)
{
  if (serial == n->identity[3] && valid_id(n->node_id)) {
    return n->node_id;
  }
#if SB_HEARTBEAT_WATCH
  /* A node that just moved is under its old ID for a moment too. */
  uint8_t best = 0;
  uint32_t now = sb_now(n);
  for (uint8_t id = 1; id < 128; id++) {
    if (n->remote_state[id] != SB_STATE_OFFLINE && n->remote_serial[id] == serial
        && (best == 0 || now - n->remote_last[id] < now - n->remote_last[best])) {
      best = id;
    }
  }
  return best;
#else
  return 0;
#endif
}

void sb_reset_communication(sb_node_t *n)
{
  sb_lock(n);
  if (n->fixed_id == 0) {
    n->node_id = n->pending_id;
  }
  n->heartbeat_ms = n->stored.heartbeat_ms != 0xFFFF ? n->stored.heartbeat_ms : n->heartbeat_default;
  uint32_t now = sb_now(n);
  for (int i = 0; i < SB_MAX_PDO; i++) {
    n->tpdo[i].cob_id = n->stored.tpdo_cob[i] ? n->stored.tpdo_cob[i] : n->tpdo[i].cob_default;
    n->rpdo[i].cob_id = n->stored.rpdo_cob[i] ? n->stored.rpdo_cob[i] : n->rpdo[i].cob_default;
    n->tpdo[i].interval = n->stored.tpdo_interval[i] != 0xFFFF ? n->stored.tpdo_interval[i]
                                                                : n->tpdo[i].interval_default;
    n->tpdo[i].last = now - n->tpdo[i].interval;
    n->tpdo[i].inhibit = n->stored.tpdo_inhibit[i];
    n->tpdo[i].type = n->stored.tpdo_type[i];
    n->tpdo[i].sync_start = n->stored.tpdo_sync_start[i];
    n->tpdo[i].last_sent = now - 0x10000UL;
    n->tpdo[i].send_now = 0;
    n->rpdo[i].type = n->stored.rpdo_type[i];
    n->rpdo[i].length_error = 0;
  }
  n->collision_reported = false;
  n->server.active = 0;
  n->lss.configuration = false;
  n->lss.selective = 0;
  sb_unlock(n);

  if (!valid_id(n->node_id)) {
    n->node_id = SB_UNCONFIGURED;
    set_state(n, SB_STATE_UNCONFIGURED);
    if (n->fixed_id == 0) {
      claim_start(n);
    }
    return;
  }

  sb_frame_t f;
  heartbeat_frame(n, &f, SB_STATE_BOOTUP);
  sb_queue(n, &f);
  /* The boot-up message counts as the first heartbeat. */
  n->heartbeat_last = now;
  n->state = SB_STATE_PRE_OPERATIONAL;
  if (n->on_state) {
    n->on_state(n, SB_STATE_PRE_OPERATIONAL);
  }
  if (n->auto_start) {
    set_state(n, SB_STATE_OPERATIONAL);
  }
}

void sb_start(sb_node_t *n, uint8_t id)
{
  store_load(n);
  if (valid_id(id)) {
    n->fixed_id = id;
    n->node_id = id;
    n->lss.enabled = false;
  } else {
    n->fixed_id = 0;
    n->lss.enabled = true;
    n->node_id = SB_UNCONFIGURED;
    n->pending_id = SB_UNCONFIGURED;   /* listen first, then claim */
    n->claim.preferred = n->stored.node_id;
  }
  n->sniffer = false;
  n->silent = false;
  n->started = true;
  if (sb_rate_start(n)) {
    return;   /* the rest once the bit rate is found */
  }
  sb_reset_communication(n);
}

void sb_start_sniffer(sb_node_t *n, bool silent)
{
  store_load(n);   /* the bit rate found last */
  n->sniffer = true;
  n->silent = silent;
  n->lss.enabled = false;
  n->node_id = SB_UNCONFIGURED;
  n->state = SB_STATE_UNCONFIGURED;
  n->started = true;
  sb_rate_start(n);
}

static void nmt_receive(sb_node_t *n, const sb_frame_t *f)
{
  if (f->length < 2 || (f->data[1] != 0 && f->data[1] != n->node_id)) {
    return;
  }
  switch (f->data[0]) {
  case SB_NMT_START:
    set_state(n, SB_STATE_OPERATIONAL);
    break;
  case SB_NMT_STOP:
    set_state(n, SB_STATE_STOPPED);
    break;
  case SB_NMT_PRE_OPERATIONAL:
    set_state(n, SB_STATE_PRE_OPERATIONAL);
    break;
  case SB_NMT_RESET_NODE:
    if (n->port.reset) {
      n->port.reset(n->port.context);
    }
    sb_reset_communication(n);
    break;
  case SB_NMT_RESET_COMMUNICATION:
    sb_reset_communication(n);
    break;
  default:
    break;
  }
}

bool sb_nmt(sb_node_t *n, uint8_t command, uint8_t target)
{
  sb_frame_t f;
  sb_frame_init(&f, SB_COB_NMT, 2);
  f.data[0] = command;
  f.data[1] = target;
  return sb_queue(n, &f);
}

uint8_t sb_remote_state(sb_node_t *n, uint8_t id)
{
  if (id == n->node_id) {
    return n->state;
  }
#if SB_HEARTBEAT_WATCH
  if (id < 128) {
    return n->remote_state[id];
  }
#endif
  return SB_STATE_OFFLINE;
}

static void heartbeat_receive(sb_node_t *n, uint8_t id, const sb_frame_t *f)
{
  if (f->length < 1) {
    return;
  }
  mark_seen(n, id);
#if SB_HEARTBEAT_WATCH
  n->remote_serial[id] = f->length >= SB_HEARTBEAT_LENGTH ? sb_get32(&f->data[1]) : 0;
#endif
  if (id == n->node_id) {
    /* We never receive our own frames: another node has our ID. */
    if (n->fixed_id == 0) {
      claim_conflict(n, f);
    } else if (!n->collision_reported) {
      n->collision_reported = sb_emcy(n, SB_EMCY_ID_COLLISION, id);
    }
  }
#if SB_HEARTBEAT_WATCH
  uint8_t state = f->data[0] & 0x7F;
  uint8_t old = n->remote_state[id];
  n->remote_last[id] = sb_now(n);
  n->remote_state[id] = state == SB_STATE_BOOTUP ? SB_STATE_PRE_OPERATIONAL : state;
  /* remote_state[own ID] set means another node uses our ID. */
  if (n->on_remote_state && id != n->node_id && (state == SB_STATE_BOOTUP || state != old)) {
    n->on_remote_state(n, id, state);
  }
#endif
}

/* ---- EMCY ---------------------------------------------------------------------- */

/* 20-byte EMCY:
 *   0      logical device (0)
 *   1      reserved
 *   2-3    number of the document that defines the code (1301)
 *   4-5    error code
 *   6      error register (1001h)
 *   7-11   device specific: sb_emcy()'s info in 7-10
 *   12     status (0)
 *   13     reserved
 *   14-17  time of day: ms after midnight (28 bits)
 *   18-19  days since 1984-01-01
 * Bytes 4-11 are the classic 8-byte EMCY. Until the bus has a TIME
 * producer the time counts from the node's start. */
#define EMCY_SPEC 1301
#define MS_PER_DAY 86400000UL

static bool emcy_send(sb_node_t *n, uint16_t code, uint32_t info)
{
  if (!valid_id(n->node_id) || n->state == SB_STATE_STOPPED || n->sniffer) {
    return false;
  }
  sb_frame_t f;
  sb_frame_init(&f, SB_COB_EMCY + n->node_id, 20);
  sb_put16(&f.data[2], EMCY_SPEC);
  sb_put16(&f.data[4], code);
  f.data[6] = n->error_register;
  sb_put32(&f.data[7], info);
  uint32_t now = sb_now(n);
  sb_put32(&f.data[14], now % MS_PER_DAY);
  sb_put16(&f.data[18], (uint16_t)(now / MS_PER_DAY));
  return sb_queue(n, &f);
}

bool sb_emcy(sb_node_t *n, uint16_t code, uint32_t info)
{
  n->error_register |= 0x01;   /* generic error */
  return emcy_send(n, code, info);
}

bool sb_emcy_clear(sb_node_t *n, uint32_t info)
{
  n->error_register = 0;
  return emcy_send(n, SB_EMCY_RESET, info);
}

static void emcy_receive(sb_node_t *n, uint8_t id, const sb_frame_t *f)
{
  if (n->on_emcy == NULL || f->length < 8) {
    return;
  }
  sb_emcy_t e;
  memset(&e, 0, sizeof(e));
  const uint8_t *classic = f->data;
  if (f->length >= 20) {
    e.logical_device = f->data[0];
    e.spec = sb_get16(&f->data[2]);
    e.status = f->data[12];
    e.ms = sb_get32(&f->data[14]) & 0x0FFFFFFFUL;
    e.days = sb_get16(&f->data[18]);
    classic = &f->data[4];
  }
  e.code = sb_get16(&classic[0]);
  e.error_register = classic[2];
  memcpy(e.info, &classic[3], 5);
  n->on_emcy(n, id, &e);
}

/* ---- Raw CAN ------------------------------------------------------------------- */

static bool user_id(const sb_frame_t *f)
{
  return f->extended || (f->id >= SB_COB_USER_FIRST && f->id <= SB_COB_USER_LAST);
}

bool sb_send(sb_node_t *n, const sb_frame_t *f)
{
  if (f->length > 64 || (f->extended ? f->id > 0x1FFFFFFFUL : f->id > 0x7FF)) {
    return false;
  }
  if (!n->sniffer && !user_id(f)) {
    return false;   /* the rest belongs to the protocol */
  }
  return sb_queue(n, f);
}

/* ---- Frames in and out --------------------------------------------------------- */

bool sb_queue(sb_node_t *n, const sb_frame_t *f)
{
  bool ok = true;
  if (n->rate.searching) {
    return false;   /* not on the bus yet */
  }
  sb_lock(n);
  if (n->tx_head != n->tx_tail || !n->port.send(n->port.context, f)) {
    uint16_t next = (uint16_t)((n->tx_head + 1) % SB_TX_QUEUE);
    if (next == n->tx_tail) {
      ok = false;
    } else {
      n->tx[n->tx_head] = *f;
      n->tx_head = next;
    }
  }
  sb_unlock(n);
  return ok;
}

static void flush(sb_node_t *n)
{
  sb_lock(n);
  while (n->tx_tail != n->tx_head && n->port.send(n->port.context, &n->tx[n->tx_tail])) {
    n->tx_tail = (uint16_t)((n->tx_tail + 1) % SB_TX_QUEUE);
  }
  sb_unlock(n);
}

void sb_receive(sb_node_t *n, const sb_frame_t *f)
{
  uint16_t next = (uint16_t)((n->rx_head + 1) % SB_RX_QUEUE);
  if (next == n->rx_tail) {
    n->rx_dropped++;
    return;
  }
  n->rx[n->rx_head] = *f;
  n->rx_head = next;
}

static void dispatch(sb_node_t *n, const sb_frame_t *f)
{
  if (!f->extended && f->id == SB_COB_BITRATE) {
    sb_rate_receive(n, f);   /* sniffers follow it too */
  }
  if (n->sniffer || f->extended) {
    if (n->on_frame) {
      n->on_frame(n, f);
    }
    return;
  }

  uint32_t id = f->id;
  if (id == SB_COB_LSS_REQUEST) {
    if (n->lss.enabled) {
      sb_lss_slave_receive(n, f);
    }
    return;
  }
  if (id == SB_COB_LSS_RESPONSE) {
    sb_lss_manager_receive(n, f);
    return;
  }
  /* Bus time works with or without a node ID. */
  if (id == SB_COB_SYNC) {
    sb_time_sync_receive(n, f);
    return;
  }
  if (id == n->time.cob) {
    sb_time_receive(n, f);   /* and on: a PDO may use it too */
  }
  /* Heartbeats too: they show which IDs are taken while we claim one. */
  if (id > SB_COB_HEARTBEAT && id <= SB_COB_HEARTBEAT + 127) {
    heartbeat_receive(n, (uint8_t)(id - SB_COB_HEARTBEAT), f);
    return;
  }
  if (!valid_id(n->node_id)) {
    /* Unconfigured: only LSS, and raw CAN for the application. */
    if (user_id(f) && n->on_frame) {
      n->on_frame(n, f);
    }
    return;
  }
  if (id == SB_COB_NMT) {
    nmt_receive(n, f);
    return;
  }
  if (id > SB_COB_EMCY && id <= SB_COB_EMCY + 127) {
    emcy_receive(n, (uint8_t)(id - SB_COB_EMCY), f);
    return;
  }
  if (id == SB_COB_USDO_SERVER + (uint32_t)n->node_id || id == SB_COB_USDO_CLIENT + (uint32_t)n->node_id) {
    /* We never receive our own frames: another node has our ID. */
    if (!n->collision_reported) {
      n->collision_reported = sb_emcy(n, SB_EMCY_USDO_COLLISION, n->node_id);
    }
    return;
  }
  if (id > SB_COB_USDO_SERVER && id <= SB_COB_USDO_SERVER + 127) {
    if (n->state != SB_STATE_STOPPED) {
      sb_usdo_client_receive(n, f);
    }
    return;
  }
  if (id > SB_COB_USDO_CLIENT && id <= SB_COB_USDO_CLIENT + 127) {
    if (n->state != SB_STATE_STOPPED) {
      sb_usdo_server_receive(n, f);
    }
    return;
  }
  if (n->state == SB_STATE_OPERATIONAL) {
    for (uint8_t i = 1; i <= SB_MAX_PDO; i++) {
      sb_pdo_t *p = &n->rpdo[i - 1];
      if (p->used && sb_pdo_cob(n, false, i) == id) {
        if (f->length < p->size || f->length > sb_dlc_length(p->size)) {
          if (!p->length_error) {
            p->length_error = sb_emcy(n, f->length < p->size ? SB_EMCY_PDO_LENGTH : SB_EMCY_PDO_TOO_LONG,
                                      ((uint32_t)i << 8) | f->length);
          }
          if (f->length < p->size) {
            return;   /* not used */
          }
        }
        memcpy((void *)p->data, f->data, p->size);
        p->last_rx = sb_now(n);
        p->seen = 1;
        p->updated = 1;
        if (p->callback) {
          p->callback();
        }
        return;
      }
    }
  }
  if (user_id(f) && n->on_frame) {
    n->on_frame(n, f);
  }
}

void sb_process(sb_node_t *n)
{
  if (!n->started) {
    return;
  }
  if (sb_rate_poll(n)) {
    sb_time_poll(n);   /* bus time keeps counting while searching */
    return;
  }
  while (n->rx_tail != n->rx_head) {
    dispatch(n, &n->rx[n->rx_tail]);
    n->rx_tail = (uint16_t)((n->rx_tail + 1) % SB_RX_QUEUE);
  }

  if (!n->sniffer) {
    claim_poll(n);
  }
  uint32_t now = sb_now(n);
  if (!n->sniffer && valid_id(n->node_id)) {
    if (n->rx_dropped && !n->rx_overflow_reported) {
      n->rx_overflow_reported = sb_emcy(n, SB_EMCY_RX_OVERFLOW, n->rx_dropped);
    }
    if (n->heartbeat_ms && now - n->heartbeat_last >= n->heartbeat_ms) {
      sb_frame_t f;
      heartbeat_frame(n, &f, n->state);
      if (sb_queue(n, &f)) {
        n->heartbeat_last = now;
      }
    }
    if (n->state == SB_STATE_OPERATIONAL) {
      for (uint8_t i = 1; i <= SB_MAX_PDO; i++) {
        sb_pdo_t *p = &n->tpdo[i - 1];
        if (!p->used) {
          continue;
        }
        bool due = p->interval && now - p->last >= p->interval;
        if (!due && !p->send_now) {
          continue;
        }
        if (p->inhibit && now - p->last_sent < (p->inhibit + 9u) / 10u) {
          continue;   /* inhibit time (100 us units) not over yet */
        }
        if (send_tpdo(n, p, i)) {
          p->last_sent = now;
          p->send_now = 0;
          if (due) {
            /* Keep the rhythm unless we fell a whole interval behind. */
            p->last = (now - p->last >= 2u * p->interval) ? now : p->last + p->interval;
          }
        }
      }
    }
  }

#if SB_HEARTBEAT_WATCH
  for (uint8_t id = 1; id < 128; id++) {
    if (n->remote_state[id] != SB_STATE_OFFLINE && now - n->remote_last[id] > SB_HEARTBEAT_TIMEOUT_MS) {
      n->remote_state[id] = SB_STATE_OFFLINE;
      if (n->on_remote_state) {
        n->on_remote_state(n, id, SB_STATE_OFFLINE);
      }
    }
  }
#endif

  sb_time_poll(n);
  sb_usdo_poll(n);
  flush(n);
}

/* ---- Waiting ---------------------------------------------------------------------- */

void sb_idle(sb_node_t *n)
{
  if (n->port.process_while_waiting) {
    sb_process(n);
  }
  if (n->port.idle) {
    n->port.idle(n->port.context);
  }
}

void sb_wait(sb_node_t *n, uint32_t ms)
{
  uint32_t start = sb_now(n);
  while (sb_now(n) - start < ms) {
    sb_idle(n);
  }
}
