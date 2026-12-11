/*
 * Skipper bus core: USDO server and client, object dictionary.
 *
 * Requests go on 600h + client node ID, replies and server aborts on
 * 580h + server node ID. Every frame starts with
 *
 *   0      destination node ID
 *   1      command
 *   2      session ID (chosen by the client, echoed by the server)
 *
 * Expedited (up to 56 bytes, one frame each way):
 *   read   11h: 3 sub-index, 4-5 index                          (6 bytes)
 *   reply  31h: 3 sub-index, 4-5 index, 6 data type, 7 size, 8.. data
 *   write  01h: 3 sub-index, 4-5 index, 6 data type, 7 size, 8.. data
 *   reply  21h: 3 sub-index, 4-5 index                          (6 bytes)
 *
 * Segmented (more than 56 bytes):
 *   read   11h as above
 *   reply  32h: 3 sub-index, 4-5 index, 6 data type, 7 0, 8-11 size
 *   then   13h: 3 counter               -> 33h: 3 counter, 4-63 data (60 bytes)
 *                                       or 34h: 3 n, 4.. last n bytes
 *   write  02h: 3 sub-index, 4-5 index, 6 data type, 7 0, 8-11 size
 *   reply  22h: 3 sub-index, 4-5 index
 *   then   03h: 3 counter, 4-63 data    -> 23h: 3 counter
 *   last   04h: 3 n, 4.. last n bytes   -> 24h                  (3 bytes)
 *
 *   Counters start at 0 and count each segment.
 *
 * Abort, either side, 7Fh: 3 sub-index, 4-5 index, 6 abort code (7 bytes).
 */
#include "sb_internal.h"

#define CMD_DOWNLOAD              0x01
#define CMD_DOWNLOAD_INIT         0x02
#define CMD_DOWNLOAD_SEGMENT      0x03
#define CMD_DOWNLOAD_END          0x04
#define CMD_UPLOAD                0x11
#define CMD_UPLOAD_SEGMENT        0x13
#define CMD_DOWNLOAD_REPLY        0x21
#define CMD_DOWNLOAD_INIT_REPLY   0x22
#define CMD_DOWNLOAD_SEGMENT_REPLY 0x23
#define CMD_DOWNLOAD_END_REPLY    0x24
#define CMD_UPLOAD_REPLY          0x31
#define CMD_UPLOAD_INIT_REPLY     0x32
#define CMD_UPLOAD_SEGMENT_REPLY  0x33
#define CMD_UPLOAD_END_REPLY      0x34
#define CMD_ABORT                 0x7F

#define EXPEDITED_MAX 56u   /* data bytes in one expedited frame */
#define SEGMENT_DATA  60u   /* data bytes in a full segment */
#define SERVER_TIMEOUT_MS 1000u

#define SAVE_SIGNATURE 0x65766173UL   /* "save" */
#define LOAD_SIGNATURE 0x64616F6CUL   /* "load" */

/* ---- Objects the stack itself provides (1000h-1FFFh) ----------------------- */

static uint8_t type_of_size(uint32_t size)
{
  return size == 1 ? SB_TYPE_UNSIGNED8 : size == 2 ? SB_TYPE_UNSIGNED16 : SB_TYPE_UNSIGNED32;
}

/* Read (write == false) or write a built-in object. Values are at most
 * 4 bytes. Returns an abort code; SB_ABORT_NO_OBJECT if the index is not
 * built in. */
static uint8_t builtin(sb_node_t *n, uint16_t index, uint8_t sub, bool write, uint8_t *value, uint32_t *size)
{
  uint32_t v = 0;
  uint32_t s = 0;
  bool writable = false;
  bool transmit = index >= 0x1800;
  uint8_t number = 0;
  sb_pdo_t *p = NULL;

  if (index == 0x1000 && sub == 0) {
    v = n->device_type; s = 4;
  } else if (index == 0x1001 && sub == 0) {
    v = n->error_register; s = 1;
  } else if (index == 0x1005 && sub == 0) {
    v = SB_COB_SYNC | (n->time.producer ? 0x40000000UL : 0); s = 4; writable = true;
  } else if (index == 0x1006 && sub == 0) {
    v = n->time.period_us; s = 4; writable = true;
  } else if (index == 0x1013 && sub == 0) {
    v = (uint32_t)sb_time_micros(n); s = 4;
  } else if (index == 0x1010 || index == 0x1011) {
    if (sub == 0) {
      v = 1; s = 1;
    } else if (sub == 1) {
      v = n->port.save ? 1 : 0; s = 4; writable = true;
    } else {
      return SB_ABORT_NO_SUBINDEX;
    }
  } else if (index == 0x1017 && sub == 0) {
    v = n->heartbeat_ms; s = 2; writable = true;
  } else if (index == 0x1018) {
    if (sub == 0) {
      v = 4; s = 1;
    } else if (sub <= 4) {
      v = n->identity[sub - 1]; s = 4;
    } else {
      return SB_ABORT_NO_SUBINDEX;
    }
  } else if ((index >= 0x1400 && index < 0x1400 + SB_MAX_PDO) || (index >= 0x1800 && index < 0x1800 + SB_MAX_PDO)) {
    number = (uint8_t)(index - (transmit ? 0x1800 : 0x1400) + 1);
    p = transmit ? &n->tpdo[number - 1] : &n->rpdo[number - 1];
    if (sub == 0) {
      v = transmit ? 6 : 2; s = 1;
    } else if (sub == 1) {
      v = sb_pdo_cob(n, transmit, number); s = 4; writable = true;
    } else if (sub == 2) {
      v = p->type; s = 1; writable = true;
    } else if (transmit && sub == 3) {
      v = p->inhibit; s = 2; writable = true;
    } else if (transmit && sub == 5) {
      v = p->interval; s = 2; writable = true;
    } else if (transmit && sub == 6) {
      v = p->sync_start; s = 1; writable = true;
    } else {
      return SB_ABORT_NO_SUBINDEX;
    }
  } else if (index < 0x2000) {
    return (index == 0x1000 || index == 0x1001 || index == 0x1005 || index == 0x1006 || index == 0x1013
            || index == 0x1017) ? SB_ABORT_NO_SUBINDEX : SB_ABORT_NO_OBJECT;
  } else {
    return SB_ABORT_NO_OBJECT;
  }

  if (!write) {
    sb_put32(value, v);
    *size = s;
    return SB_ABORT_NONE;
  }
  if (!writable) {
    return SB_ABORT_READ_ONLY;
  }
  if (*size != s) {
    return *size > s ? SB_ABORT_LENGTH_HIGH : SB_ABORT_LENGTH_LOW;
  }
  v = s == 4 ? sb_get32(value) : s == 2 ? sb_get16(value) : value[0];

  if (index == 0x1010) {
    if (v != SAVE_SIGNATURE) return SB_ABORT_STORE;
    return sb_save(n) ? SB_ABORT_NONE : SB_ABORT_STORE;
  }
  if (index == 0x1011) {
    if (v != LOAD_SIGNATURE) return SB_ABORT_STORE;
    return sb_restore_defaults(n) ? SB_ABORT_NONE : SB_ABORT_STORE;
  }
  if (index == 0x1017) {
    n->heartbeat_ms = (uint16_t)v;
    return SB_ABORT_NONE;
  }
  if (index == 0x1005) {
    /* Only the SYNC ID 80h; bit 30 makes this node the time producer. */
    if ((v & ~0x40000000UL) != SB_COB_SYNC) return SB_ABORT_VALUE;
    sb_time_producer(n, (v & 0x40000000UL) != 0);
    return SB_ABORT_NONE;
  }
  if (index == 0x1006) {
    if (v != 0 && v < 1000) return SB_ABORT_VALUE;   /* whole ms */
    n->time.period_us = v;
    return SB_ABORT_NONE;
  }
  if (!p->used) {
    return SB_ABORT_VALUE;   /* this node has no such PDO */
  }
  switch (sub) {
  case 1:
    return sb_change_pdo_cob(n, transmit, number, v) ? SB_ABORT_NONE : SB_ABORT_VALUE;
  case 2:
    /* SYNC is not there yet: only event-driven PDOs. */
    if (v != SB_PDO_EVENT && v != SB_PDO_EVENT_PROFILE) return SB_ABORT_VALUE;
    p->type = (uint8_t)v;
    return SB_ABORT_NONE;
  case 3:
    p->inhibit = (uint16_t)v;
    return SB_ABORT_NONE;
  case 5:
    p->interval = (uint16_t)v;
    return SB_ABORT_NONE;
  default:   /* 6 */
    if (v > 240) return SB_ABORT_VALUE;
    p->sync_start = (uint8_t)v;
    return SB_ABORT_NONE;
  }
}

/* ---- Frames ------------------------------------------------------------------ */

static void frame(sb_frame_t *f, uint32_t id, uint8_t dest, uint8_t command, uint8_t session, uint8_t length)
{
  sb_frame_init(f, id, length);
  f->data[0] = dest;
  f->data[1] = command;
  f->data[2] = session;
}

static void put_mux(sb_frame_t *f, uint16_t index, uint8_t sub)
{
  f->data[3] = sub;
  sb_put16(&f->data[4], index);
}

static void send_abort(sb_node_t *n, uint32_t base, uint8_t dest, uint8_t session, uint16_t index, uint8_t sub,
                       uint8_t code)
{
  sb_frame_t f;
  frame(&f, base + n->node_id, dest, CMD_ABORT, session, 7);
  put_mux(&f, index, sub);
  f.data[6] = code;
  sb_queue(n, &f);
}

/* ---- Server ------------------------------------------------------------------ */

static void server_abort(sb_node_t *n, uint8_t client, uint8_t session, uint16_t index, uint8_t sub, uint8_t code)
{
  if (n->server.active && n->server.client == client && n->server.session == session) {
    n->server.active = 0;
  }
  send_abort(n, SB_COB_USDO_SERVER, client, session, index, sub, code);
}

/* An index above 2000h may exist with other sub-indexes. */
static uint8_t missing(sb_node_t *n, uint16_t index)
{
  if (index >= 0x2000) {
    for (int i = 0; i < n->entry_count; i++) {
      if (n->entries[i].index == index) {
        return SB_ABORT_NO_SUBINDEX;
      }
    }
  }
  return SB_ABORT_NO_OBJECT;
}

static void server_upload(sb_node_t *n, uint8_t client, uint8_t session, uint16_t index, uint8_t sub)
{
  uint8_t value[4];
  uint32_t size = 0;
  uint8_t type;
  const volatile uint8_t *source = value;

  sb_entry_t *e = sb_find_entry(n, index, sub);
  if (e != NULL) {
    if (!(e->access & SB_RO)) {
      server_abort(n, client, session, index, sub, SB_ABORT_WRITE_ONLY);
      return;
    }
    source = (const volatile uint8_t *)e->data;
    size = (e->access & SB_DOMAIN) ? e->length : e->size;
    type = e->type;
  } else {
    uint8_t code = builtin(n, index, sub, false, value, &size);
    if (code == SB_ABORT_NO_OBJECT) {
      code = missing(n, index);
    }
    if (code != SB_ABORT_NONE) {
      server_abort(n, client, session, index, sub, code);
      return;
    }
    type = type_of_size(size);
  }

  sb_frame_t f;
  if (size <= EXPEDITED_MAX) {
    frame(&f, SB_COB_USDO_SERVER + n->node_id, client, CMD_UPLOAD_REPLY, session, (uint8_t)(8 + size));
    put_mux(&f, index, sub);
    f.data[6] = type;
    f.data[7] = (uint8_t)size;
    sb_lock(n);
    for (uint32_t i = 0; i < size; i++) {
      f.data[8 + i] = source[i];
    }
    sb_unlock(n);
    sb_queue(n, &f);
    return;
  }

  n->server.active = 'U';
  n->server.client = client;
  n->server.session = session;
  n->server.index = index;
  n->server.sub = sub;
  n->server.entry = e;
  n->server.total = size;
  n->server.offset = 0;
  n->server.counter_set = false;
  n->server.last = sb_now(n);
  frame(&f, SB_COB_USDO_SERVER + n->node_id, client, CMD_UPLOAD_INIT_REPLY, session, 12);
  put_mux(&f, index, sub);
  f.data[6] = type;
  sb_put32(&f.data[8], size);
  sb_queue(n, &f);
}

/* Is a segment frame part of the open transfer, with the right counter? */
static bool segment_ok(sb_node_t *n, uint8_t kind, uint8_t client, uint8_t session, uint8_t counter, bool counted)
{
  if (n->server.active != kind || n->server.client != client || n->server.session != session) {
    send_abort(n, SB_COB_USDO_SERVER, client, session, 0, 0, SB_ABORT_SESSION);
    return false;
  }
  if (counted) {
    if (!n->server.counter_set) {
      n->server.counter_set = true;   /* take the client's first counter */
      n->server.counter = counter;
    }
    if (counter != n->server.counter) {
      server_abort(n, client, session, n->server.index, n->server.sub, SB_ABORT_COUNTER);
      return false;
    }
  }
  n->server.last = sb_now(n);
  return true;
}

static void server_upload_segment(sb_node_t *n, uint8_t client, uint8_t session, uint8_t counter)
{
  if (!segment_ok(n, 'U', client, session, counter, true)) {
    return;
  }
  uint32_t remaining = n->server.total - n->server.offset;
  const volatile uint8_t *source = (const volatile uint8_t *)n->server.entry->data + n->server.offset;
  sb_frame_t f;
  if (remaining > SEGMENT_DATA) {
    frame(&f, SB_COB_USDO_SERVER + n->node_id, client, CMD_UPLOAD_SEGMENT_REPLY, session, 4 + SEGMENT_DATA);
    f.data[3] = counter;
    remaining = SEGMENT_DATA;
    n->server.counter++;
  } else {
    frame(&f, SB_COB_USDO_SERVER + n->node_id, client, CMD_UPLOAD_END_REPLY, session, (uint8_t)(4 + remaining));
    f.data[3] = (uint8_t)remaining;
    n->server.active = 0;
  }
  sb_lock(n);
  for (uint32_t i = 0; i < remaining; i++) {
    f.data[4 + i] = source[i];
  }
  sb_unlock(n);
  n->server.offset += remaining;
  sb_queue(n, &f);
}

/* Can `total` bytes be written to index:sub? */
static uint8_t check_write(sb_node_t *n, sb_entry_t *e, uint16_t index, uint8_t sub, uint32_t total)
{
  if (e == NULL) {
    uint8_t value[4];
    uint32_t size;
    uint8_t code = builtin(n, index, sub, false, value, &size);
    return code == SB_ABORT_NO_OBJECT ? missing(n, index) : code == SB_ABORT_NONE ? SB_ABORT_LENGTH_HIGH : code;
  }
  if (!(e->access & SB_WO)) {
    return SB_ABORT_READ_ONLY;
  }
  if (total > e->size) {
    return SB_ABORT_LENGTH_HIGH;
  }
  if (!(e->access & SB_DOMAIN) && total < e->size) {
    return SB_ABORT_LENGTH_LOW;
  }
  return SB_ABORT_NONE;
}

static void write_done(sb_node_t *n, sb_entry_t *e, uint32_t total)
{
  if (e->access & SB_DOMAIN) {
    e->length = (uint16_t)total;
  }
  if (e->on_write) {
    e->on_write();
  }
  (void)n;
}

static void server_download(sb_node_t *n, const sb_frame_t *r, uint8_t client, uint8_t session, uint16_t index,
                            uint8_t sub)
{
  uint32_t size = r->data[7];
  if (r->length < 8 || size > EXPEDITED_MAX || r->length < 8 + size) {
    server_abort(n, client, session, index, sub, SB_ABORT_DLC);
    return;
  }
  sb_entry_t *e = sb_find_entry(n, index, sub);
  uint8_t code;
  if (e == NULL && size <= 4) {
    uint8_t value[4] = { 0 };
    memcpy(value, &r->data[8], size);
    code = builtin(n, index, sub, true, value, &size);
    if (code == SB_ABORT_NO_OBJECT) {
      code = missing(n, index);
    }
  } else {
    code = check_write(n, e, index, sub, size);
    if (code == SB_ABORT_NONE) {
      sb_lock(n);
      memcpy((uint8_t *)e->data, &r->data[8], size);
      sb_unlock(n);
    }
  }
  if (code != SB_ABORT_NONE) {
    server_abort(n, client, session, index, sub, code);
    return;
  }
  sb_frame_t f;
  frame(&f, SB_COB_USDO_SERVER + n->node_id, client, CMD_DOWNLOAD_REPLY, session, 6);
  put_mux(&f, index, sub);
  sb_queue(n, &f);
  if (e != NULL) {
    write_done(n, e, size);
  }
}

static void server_download_init(sb_node_t *n, const sb_frame_t *r, uint8_t client, uint8_t session,
                                 uint16_t index, uint8_t sub)
{
  if (r->length < 12) {
    server_abort(n, client, session, index, sub, SB_ABORT_DLC);
    return;
  }
  uint32_t total = sb_get32(&r->data[8]);
  sb_entry_t *e = sb_find_entry(n, index, sub);
  uint8_t code = check_write(n, e, index, sub, total);
  if (code != SB_ABORT_NONE) {
    server_abort(n, client, session, index, sub, code);
    return;
  }
  n->server.active = 'D';
  n->server.client = client;
  n->server.session = session;
  n->server.index = index;
  n->server.sub = sub;
  n->server.entry = e;
  n->server.total = total;
  n->server.offset = 0;
  n->server.counter_set = false;
  n->server.last = sb_now(n);
  sb_frame_t f;
  frame(&f, SB_COB_USDO_SERVER + n->node_id, client, CMD_DOWNLOAD_INIT_REPLY, session, 6);
  put_mux(&f, index, sub);
  sb_queue(n, &f);
}

static void server_download_segment(sb_node_t *n, const sb_frame_t *r, uint8_t client, uint8_t session, bool last)
{
  uint8_t counter = r->data[3];
  if (!segment_ok(n, 'D', client, session, counter, !last)) {
    return;
  }
  uint32_t length = last ? r->data[3] : SEGMENT_DATA;
  bool fits = n->server.offset + length <= n->server.total;
  if (r->length < 4 + length || length > SEGMENT_DATA || !fits || (last && n->server.offset + length != n->server.total)) {
    server_abort(n, client, session, n->server.index, n->server.sub, fits ? SB_ABORT_DLC : SB_ABORT_SIZE);
    return;
  }
  sb_entry_t *e = n->server.entry;
  sb_lock(n);
  memcpy((uint8_t *)e->data + n->server.offset, &r->data[4], length);
  sb_unlock(n);
  n->server.offset += length;

  sb_frame_t f;
  if (!last) {
    frame(&f, SB_COB_USDO_SERVER + n->node_id, client, CMD_DOWNLOAD_SEGMENT_REPLY, session, 4);
    f.data[3] = counter;
    n->server.counter++;
    sb_queue(n, &f);
    return;
  }
  n->server.active = 0;
  frame(&f, SB_COB_USDO_SERVER + n->node_id, client, CMD_DOWNLOAD_END_REPLY, session, 3);
  sb_queue(n, &f);
  write_done(n, e, n->server.total);
}

void sb_usdo_server_receive(sb_node_t *n, const sb_frame_t *r)
{
  if (r->length < 3 || r->data[0] != n->node_id) {
    return;   /* broadcast and group addresses are not served */
  }
  uint8_t client = (uint8_t)(r->id - SB_COB_USDO_CLIENT);
  uint8_t command = r->data[1];
  uint8_t session = r->data[2];
  uint8_t sub = r->length >= 6 ? r->data[3] : 0;
  uint16_t index = r->length >= 6 ? sb_get16(&r->data[4]) : 0;

  switch (command) {
  case CMD_ABORT:
    if (n->server.active && n->server.client == client && n->server.session == session) {
      n->server.active = 0;
    }
    return;
  case CMD_UPLOAD:
  case CMD_DOWNLOAD:
  case CMD_DOWNLOAD_INIT:
    if (r->length < 6) {
      server_abort(n, client, session, 0, 0, SB_ABORT_DLC);
    } else if (command == CMD_UPLOAD) {
      server_upload(n, client, session, index, sub);
    } else if (command == CMD_DOWNLOAD) {
      server_download(n, r, client, session, index, sub);
    } else {
      server_download_init(n, r, client, session, index, sub);
    }
    return;
  case CMD_UPLOAD_SEGMENT:
  case CMD_DOWNLOAD_SEGMENT:
  case CMD_DOWNLOAD_END:
    if (r->length < 4) {
      server_abort(n, client, session, 0, 0, SB_ABORT_DLC);
    } else if (command == CMD_UPLOAD_SEGMENT) {
      server_upload_segment(n, client, session, r->data[3]);
    } else {
      server_download_segment(n, r, client, session, command == CMD_DOWNLOAD_END);
    }
    return;
  default:
    /* Bulk transfers and routed (remote) services are not supported. */
    server_abort(n, client, session, index, sub, SB_ABORT_COMMAND);
    return;
  }
}

/* ---- Client --------------------------------------------------------------------- */

#define CLIENT_IDLE 0
#define CLIENT_BUSY 1
#define CLIENT_DONE 2
#define CLIENT_FAILED 3

/* The reply the client waits for. */
#define WAIT_UPLOAD           1
#define WAIT_UPLOAD_SEGMENT   2
#define WAIT_DOWNLOAD         3
#define WAIT_DOWNLOAD_INIT    4
#define WAIT_DOWNLOAD_SEGMENT 5
#define WAIT_DOWNLOAD_END     6

static void client_fail(sb_node_t *n, uint8_t code, bool tell_server)
{
  if (tell_server) {
    send_abort(n, SB_COB_USDO_CLIENT, n->client.target, n->client.session, n->client.index, n->client.sub, code);
  }
  n->client.abort = code;
  n->client.state = CLIENT_FAILED;
}

static void client_send(sb_node_t *n, sb_frame_t *f, uint8_t wait)
{
  n->client.step = wait;
  n->client.sent = sb_now(n);
  if (!sb_queue(n, f)) {
    n->client.abort = SB_ABORT_OUT_OF_MEMORY;
    n->client.state = CLIENT_FAILED;
  }
}

static void client_frame(sb_node_t *n, sb_frame_t *f, uint8_t command, uint8_t length)
{
  frame(f, SB_COB_USDO_CLIENT + n->node_id, n->client.target, command, n->client.session, length);
}

static void client_first(sb_node_t *n)
{
  sb_frame_t f;
  if (n->client.upload) {
    client_frame(n, &f, CMD_UPLOAD, 6);
    put_mux(&f, n->client.index, n->client.sub);
    client_send(n, &f, WAIT_UPLOAD);
  } else if (n->client.total <= EXPEDITED_MAX) {
    client_frame(n, &f, CMD_DOWNLOAD, (uint8_t)(8 + n->client.total));
    put_mux(&f, n->client.index, n->client.sub);
    f.data[6] = n->client.type;
    f.data[7] = (uint8_t)n->client.total;
    memcpy(&f.data[8], n->client.buffer, n->client.total);
    client_send(n, &f, WAIT_DOWNLOAD);
  } else {
    client_frame(n, &f, CMD_DOWNLOAD_INIT, 12);
    put_mux(&f, n->client.index, n->client.sub);
    f.data[6] = n->client.type;
    sb_put32(&f.data[8], n->client.total);
    client_send(n, &f, WAIT_DOWNLOAD_INIT);
  }
}

static void client_next_segment(sb_node_t *n)
{
  sb_frame_t f;
  if (n->client.upload) {
    client_frame(n, &f, CMD_UPLOAD_SEGMENT, 4);
    f.data[3] = n->client.counter;
    client_send(n, &f, WAIT_UPLOAD_SEGMENT);
    return;
  }
  uint32_t remaining = n->client.total - n->client.offset;
  if (remaining > SEGMENT_DATA) {
    client_frame(n, &f, CMD_DOWNLOAD_SEGMENT, 4 + SEGMENT_DATA);
    f.data[3] = n->client.counter;
    memcpy(&f.data[4], n->client.buffer + n->client.offset, SEGMENT_DATA);
    client_send(n, &f, WAIT_DOWNLOAD_SEGMENT);
  } else {
    client_frame(n, &f, CMD_DOWNLOAD_END, (uint8_t)(4 + remaining));
    f.data[3] = (uint8_t)remaining;
    memcpy(&f.data[4], n->client.buffer + n->client.offset, remaining);
    client_send(n, &f, WAIT_DOWNLOAD_END);
  }
}

void sb_usdo_client_receive(sb_node_t *n, const sb_frame_t *r)
{
  uint8_t server = (uint8_t)(r->id - SB_COB_USDO_SERVER);
  if (n->client.state != CLIENT_BUSY || server != n->client.target || r->length < 3
      || r->data[0] != n->node_id || r->data[2] != n->client.session) {
    return;
  }
  uint8_t command = r->data[1];
  if (command == CMD_ABORT) {
    client_fail(n, r->length >= 7 ? r->data[6] : SB_ABORT_GENERAL, false);
    return;
  }

  switch (n->client.step) {
  case WAIT_UPLOAD:
    if (command == CMD_UPLOAD_REPLY && r->length >= 8) {
      uint32_t size = r->data[7];
      if (size > EXPEDITED_MAX || r->length < 8 + size) {
        client_fail(n, SB_ABORT_DLC, false);
      } else if (size > n->client.capacity) {
        client_fail(n, SB_ABORT_OUT_OF_MEMORY, false);
      } else {
        memcpy(n->client.buffer, &r->data[8], size);
        n->client.total = size;
        n->client.state = CLIENT_DONE;
      }
      return;
    }
    if (command == CMD_UPLOAD_INIT_REPLY && r->length >= 12) {
      n->client.total = sb_get32(&r->data[8]);
      if (n->client.total > n->client.capacity) {
        client_fail(n, SB_ABORT_OUT_OF_MEMORY, true);
        return;
      }
      n->client.offset = 0;
      n->client.counter = 0;
      client_next_segment(n);
      return;
    }
    break;
  case WAIT_UPLOAD_SEGMENT:
    if (command == CMD_UPLOAD_SEGMENT_REPLY && r->length >= 4 + SEGMENT_DATA) {
      if (r->data[3] != n->client.counter) {
        client_fail(n, SB_ABORT_COUNTER, true);
      } else if (n->client.offset + SEGMENT_DATA > n->client.total) {
        client_fail(n, SB_ABORT_SIZE, true);
      } else {
        memcpy(n->client.buffer + n->client.offset, &r->data[4], SEGMENT_DATA);
        n->client.offset += SEGMENT_DATA;
        n->client.counter++;
        client_next_segment(n);
      }
      return;
    }
    if (command == CMD_UPLOAD_END_REPLY && r->length >= 4) {
      uint32_t length = r->data[3];
      if (length > SEGMENT_DATA || r->length < 4 + length) {
        client_fail(n, SB_ABORT_DLC, false);
      } else if (n->client.offset + length != n->client.total) {
        client_fail(n, SB_ABORT_SIZE, false);
      } else {
        memcpy(n->client.buffer + n->client.offset, &r->data[4], length);
        n->client.offset += length;
        n->client.state = CLIENT_DONE;
      }
      return;
    }
    break;
  case WAIT_DOWNLOAD:
    if (command == CMD_DOWNLOAD_REPLY) {
      n->client.state = CLIENT_DONE;
      return;
    }
    break;
  case WAIT_DOWNLOAD_INIT:
    if (command == CMD_DOWNLOAD_INIT_REPLY) {
      n->client.offset = 0;
      n->client.counter = 0;
      client_next_segment(n);
      return;
    }
    break;
  case WAIT_DOWNLOAD_SEGMENT:
    if (command == CMD_DOWNLOAD_SEGMENT_REPLY && r->length >= 4) {
      if (r->data[3] != n->client.counter) {
        client_fail(n, SB_ABORT_COUNTER, true);
        return;
      }
      n->client.offset += SEGMENT_DATA;
      n->client.counter++;
      client_next_segment(n);
      return;
    }
    break;
  case WAIT_DOWNLOAD_END:
    if (command == CMD_DOWNLOAD_END_REPLY) {
      n->client.offset = n->client.total;
      n->client.state = CLIENT_DONE;
      return;
    }
    break;
  default:
    break;
  }
  client_fail(n, SB_ABORT_PROTOCOL, true);
}

void sb_usdo_poll(sb_node_t *n)
{
  uint32_t now = sb_now(n);
  if (n->client.state == CLIENT_BUSY && now - n->client.sent > SB_USDO_TIMEOUT_MS) {
    client_fail(n, SB_ABORT_TIMEOUT, true);
  }
  if (n->server.active && now - n->server.last > SERVER_TIMEOUT_MS) {
    n->server.active = 0;   /* the client went away */
  }
}

static uint8_t transfer(sb_node_t *n, bool upload, uint8_t target, uint16_t index, uint8_t sub, uint8_t *buffer,
                        uint32_t size, uint8_t type)
{
  if (n->node_id < 1 || n->node_id > 127 || target < 1 || target > 127 || target == n->node_id) {
    return SB_ABORT_STATE;
  }
  if (n->client.state == CLIENT_BUSY) {
    return SB_ABORT_BUSY;   /* one transfer at a time */
  }
  sb_lock(n);
  n->client.upload = upload;
  n->client.target = target;
  n->client.index = index;
  n->client.sub = sub;
  n->client.type = type;
  n->client.buffer = buffer;
  n->client.capacity = size;
  n->client.total = upload ? 0 : size;
  n->client.offset = 0;
  n->client.abort = SB_ABORT_NONE;
  n->client.session = (uint8_t)(n->client.session + 1);
  if (n->client.session == 0) {
    n->client.session = 1;
  }
  n->client.state = CLIENT_BUSY;
  client_first(n);
  sb_unlock(n);

  while (n->client.state == CLIENT_BUSY) {
    sb_idle(n);
  }
  uint8_t code = n->client.state == CLIENT_DONE ? SB_ABORT_NONE : n->client.abort;
  n->client.state = CLIENT_IDLE;
  return code;
}

uint8_t sb_read(sb_node_t *n, uint8_t target, uint16_t index, uint8_t sub, void *buffer, uint32_t capacity,
                uint32_t *length)
{
  uint8_t code = transfer(n, true, target, index, sub, (uint8_t *)buffer, capacity, SB_TYPE_UNKNOWN);
  if (length) {
    *length = code == SB_ABORT_NONE ? n->client.total : 0;
  }
  return code;
}

uint8_t sb_write(sb_node_t *n, uint8_t target, uint16_t index, uint8_t sub, const void *data, uint32_t length,
                 uint8_t type)
{
  return transfer(n, false, target, index, sub, (uint8_t *)(uintptr_t)data, length, type);
}
