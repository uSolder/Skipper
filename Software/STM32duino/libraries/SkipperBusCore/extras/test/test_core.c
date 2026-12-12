/*
 * Host test for the Skipper bus core. Several nodes share a
 * simulated CAN FD bus; one millisecond passes per step.
 *
 *   gcc -std=c99 -Wall -Wextra -I../../src/core test_core.c ../../src/core/sb_*.c -o test_core
 *   ./test_core
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sb.h"

bool sb_store_write(sb_node_t *n);

#define MAX_NODES 8

typedef struct {
  sb_node_t node;
  int index;
  bool on_bus;
  uint8_t flash[sizeof(sb_store_t)];
  bool has_flash;
  int saves;
  /* Bus time: this node's clock runs at hz * (1 + ppm / 1e6) from offset. */
  bool clock;
  double ppm;
  uint32_t offset;
  bool alarm_set, alarm_pending;
  uint32_t alarm_ticks;
  /* Bit rate (with port.bitrate): frames only reach nodes at the sender's
   * rate; at any other rate they are errors. */
  int rate;
  uint8_t mode;
  bool errors;
  int bad_sends;   /* tried to send while not SB_CAN_NORMAL */
} sim_t;

static sim_t sims[MAX_NODES];
static int sim_count;
static uint32_t now_ms;
static sb_frame_t bus[512];
static int bus_from[512];
static int bus_count;
static long bus_total;
static uint64_t true_ns;     /* the real time, for the simulated clocks */
static int32_t stamp_jitter_ns;
#define SIM_HZ 100000000UL   /* 10 ns ticks */
static int failures, checks;

#define CHECK(cond)                                                                    \
  do {                                                                                 \
    checks++;                                                                          \
    if (!(cond)) {                                                                     \
      failures++;                                                                      \
      printf("  FAIL line %d: %s\n", __LINE__, #cond);                                 \
    }                                                                                  \
  } while (0)

static uint32_t sb_get32_test(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* ---- Simulated port ------------------------------------------------------------ */

/* Every frame sent, for checking the bytes on the wire. */
#define LOG_SIZE 256
static sb_frame_t log_frames[LOG_SIZE];
static long log_count;

/* The latest frame with this ID (and data[1] == command unless command < 0). */
static const sb_frame_t *sent(uint32_t id, int command)
{
  for (long i = log_count - 1; i >= 0 && i >= log_count - LOG_SIZE; i--) {
    const sb_frame_t *f = &log_frames[i % LOG_SIZE];
    if (f->id == id && (command < 0 || f->data[1] == command)) {
      return f;
    }
  }
  return NULL;
}

static bool sim_send(void *ctx, const sb_frame_t *f)
{
  sim_t *s = ctx;
  if (!s->on_bus || bus_count >= 512) {
    return s->on_bus ? false : true;
  }
  if (s->mode != SB_CAN_NORMAL) {
    s->bad_sends++;
    return true;
  }
  /* Real CAN FD pads to the next frame size with zeros. */
  sb_frame_t padded = *f;
  uint8_t size = sb_dlc_length(f->length);
  memset(&padded.data[f->length], 0, size - f->length);
  padded.length = size;
  log_frames[log_count++ % LOG_SIZE] = padded;
  bus[bus_count] = padded;
  bus_from[bus_count] = s->index;
  bus_count++;
  bus_total++;
  return true;
}

static uint32_t ticks_at(const sim_t *s, uint64_t ns)
{
  double ticks = (double)ns * (SIM_HZ / 1e9) * (1.0 + s->ppm / 1e6);
  return s->offset + (uint32_t)(uint64_t)ticks;
}

static bool in_alarm;   /* time passes while an alarm spins */
static uint32_t sim_ticks(void *ctx)
{
  if (in_alarm) {
    true_ns += 3;
  }
  return ticks_at(ctx, true_ns);
}

static void sim_alarm(void *ctx, uint32_t ticks)
{
  sim_t *s = ctx;
  s->alarm_ticks = ticks;
  s->alarm_set = true;
}

static void sim_alarm_now(void *ctx)
{
  ((sim_t *)ctx)->alarm_pending = true;
}

/* When this node's clock reaches its alarm, from now on. */
static uint64_t alarm_ns(const sim_t *s)
{
  if (s->alarm_pending) {
    return true_ns;
  }
  int32_t d = (int32_t)(s->alarm_ticks - ticks_at(s, true_ns));
  if (d <= 0) {
    return true_ns;
  }
  double per_ns = (SIM_HZ / 1e9) * (1.0 + s->ppm / 1e6);
  uint64_t t = true_ns + (uint64_t)(d / per_ns);
  while (ticks_at(s, t) - s->alarm_ticks > 0x80000000u) {   /* not reached yet */
    t++;
  }
  return t;
}

/* Run the alarm interrupts due up to this moment, in order. */
static void alarms_until(uint64_t limit)
{
  for (;;) {
    int best = -1;
    uint64_t best_ns = limit + 1;
    for (int k = 0; k < sim_count; k++) {
      sim_t *s = &sims[k];
      if (s->on_bus && (s->alarm_pending || s->alarm_set)) {
        uint64_t t = alarm_ns(s);
        if (t < best_ns) {
          best_ns = t;
          best = k;
        }
      }
    }
    if (best < 0) {
      break;
    }
    if (best_ns > true_ns) {
      true_ns = best_ns;
    }
    sims[best].alarm_pending = false;
    sims[best].alarm_set = false;
    in_alarm = true;
    sb_alarm(&sims[best].node);
    in_alarm = false;
  }
}

static uint32_t sim_millis(void *ctx)
{
  (void)ctx;
  return now_ms;
}

static bool sim_save(void *ctx, const void *data, uint16_t length)
{
  sim_t *s = ctx;
  memcpy(s->flash, data, length);
  s->has_flash = true;
  s->saves++;
  return true;
}

static bool sim_load(void *ctx, void *data, uint16_t length)
{
  sim_t *s = ctx;
  if (!s->has_flash) {
    return false;
  }
  memcpy(data, s->flash, length);
  return true;
}

static void step(void)
{
  int count = bus_count;
  static sb_frame_t frames[512];
  static int from[512];
  memcpy(frames, bus, sizeof(sb_frame_t) * count);
  memcpy(from, bus_from, sizeof(int) * count);
  bus_count = 0;
  for (int i = 0; i < count; i++) {
    /* Frames go out one after another early in the millisecond. */
    uint64_t at = (uint64_t)now_ms * 1000000u + 100000u + (uint64_t)i * 20000u + (uint64_t)(rand() % 1000);
    alarms_until(at);
    true_ns = at;
    sb_frame_t f = frames[i];
    if ((f.flags & SB_FRAME_STAMP) && sims[from[i]].clock) {
      sb_transmitted(&sims[from[i]].node, ticks_at(&sims[from[i]], at));
    }
    for (int k = 0; k < sim_count; k++) {
      if (k != from[i] && sims[k].on_bus && sims[k].rate != sims[from[i]].rate) {
        sims[k].errors = true;
        continue;
      }
      if (k != from[i] && sims[k].on_bus) {
        f.flags = 0;
        if (sims[k].clock) {
          int32_t jitter = stamp_jitter_ns ? rand() % (2 * stamp_jitter_ns + 1) - stamp_jitter_ns : 0;
          f.flags = SB_FRAME_STAMP;
          f.stamp = ticks_at(&sims[k], (uint64_t)((int64_t)at + jitter));
        }
        sb_receive(&sims[k].node, &f);
      }
    }
  }
  alarms_until((uint64_t)now_ms * 1000000u + 900000u);
  true_ns = (uint64_t)now_ms * 1000000u + 900000u;
  for (int k = 0; k < sim_count; k++) {
    if (sims[k].on_bus) {
      sb_process(&sims[k].node);
    }
  }
  alarms_until((uint64_t)now_ms * 1000000u + 999999u);
  now_ms++;
}

static void sim_idle(void *ctx)
{
  (void)ctx;
  step();
}

static void run(uint32_t ms)
{
  for (uint32_t i = 0; i < ms; i++) {
    step();
  }
}

static sb_node_t *add_node(uint32_t product, uint32_t serial)
{
  sim_t *s = &sims[sim_count];
  memset(s, 0, sizeof(*s));
  s->index = sim_count++;
  s->on_bus = true;
  sb_port_t port = { 0 };
  port.context = s;
  port.send = sim_send;
  port.millis = sim_millis;
  port.save = sim_save;
  port.load = sim_load;
  port.idle = sim_idle;
  sb_init(&s->node, &port);
  sb_set_identity(&s->node, SB_VENDOR_ID_DEFAULT, product, 0x00010000, serial);
  return &s->node;
}

/* Power cycle: RAM gone, flash kept. */
static sb_node_t *power_cycle(int index)
{
  sim_t *s = &sims[index];
  sb_port_t port = s->node.port;
  uint32_t identity[4];
  memcpy(identity, s->node.identity, sizeof(identity));
  sb_init(&s->node, &port);
  sb_set_identity(&s->node, identity[0], identity[1], identity[2], identity[3]);
  return &s->node;
}

static bool sim_bitrate(void *ctx, uint32_t nominal, uint32_t data, uint8_t mode)
{
  sim_t *s = ctx;
  s->rate = sb_bitrate_find(nominal, data);
  s->mode = mode;
  return s->rate >= 0;
}

static bool sim_bus_errors(void *ctx)
{
  sim_t *s = ctx;
  bool seen = s->errors;
  s->errors = false;
  return seen;
}

/* The node sets its controller's bit rate (and searches for the bus's). */
static void with_bitrate(sb_node_t *n)
{
  n->port.bitrate = sim_bitrate;
  n->port.bus_errors = sim_bus_errors;
}

/* Run until the node has a bit rate; ms it took, or -1. */
static int run_until_rate(sb_node_t *n, int index, uint32_t limit)
{
  uint32_t start = now_ms;
  while (now_ms - start < limit) {
    if (sb_bitrate(n) == index) {
      return (int)(now_ms - start);
    }
    step();
  }
  return -1;
}

static void reset_sim(void)
{
  sim_count = 0;
  bus_count = 0;
}

/* ---- Callbacks ------------------------------------------------------------------- */

static int emcy_count;
static sb_emcy_t last_emcy;
static uint8_t last_emcy_node;
static void on_emcy(sb_node_t *n, uint8_t id, const sb_emcy_t *e)
{
  (void)n;
  emcy_count++;
  last_emcy = *e;
  last_emcy_node = id;
}

static int offline_events;
static int bootup_events;
static void on_remote(sb_node_t *n, uint8_t id, uint8_t state)
{
  (void)n;
  (void)id;
  if (state == SB_STATE_OFFLINE) offline_events++;
  if (state == SB_STATE_BOOTUP) bootup_events++;
}

static int raw_count;
static sb_frame_t last_raw;
static void on_frame(sb_node_t *n, const sb_frame_t *f)
{
  (void)n;
  raw_count++;
  last_raw = *f;
}

static int write_callbacks;
static void on_write(void) { write_callbacks++; }
static int rpdo_callbacks;
static void on_rpdo(void) { rpdo_callbacks++; }

/* ---- Tests ------------------------------------------------------------------------- */

typedef struct {
  int16_t temperature;
  uint8_t flags;
  uint32_t counter;
} __attribute__((packed)) status_t;

static void test_basic(void)
{
  printf("NMT, heartbeat, PDOs, EMCY, raw CAN\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  sb_node_t *a = add_node(2, 0xAAAA);
  mgr->on_emcy = on_emcy;
  mgr->on_remote_state = on_remote;
  mgr->on_frame = on_frame;

  static volatile status_t tx_status, rx_status;
  static volatile uint8_t led, led_rx;
  sb_tpdo(a, 1, &tx_status, sizeof(tx_status), 50);
  sb_rpdo(a, 1, &led_rx, 1, on_rpdo);
  sb_rpdo(mgr, 1, &rx_status, sizeof(rx_status), NULL);
  sb_set_pdo_cob(mgr, false, 1, SB_COB_TPDO(1) + 5);   /* listen to node 5's TPDO1 */
  sb_tpdo(mgr, 1, &led, 1, 0);
  sb_set_pdo_cob(mgr, true, 1, SB_COB_RPDO(1) + 5);    /* send to node 5's RPDO1 */

  sb_start(mgr, 1);
  mgr->auto_start = true;
  sb_reset_communication(mgr);
  sb_start(a, 5);
  run(5);
  CHECK(mgr->state == SB_STATE_OPERATIONAL);
  CHECK(a->state == SB_STATE_PRE_OPERATIONAL);
  CHECK(sb_remote_state(mgr, 5) == SB_STATE_PRE_OPERATIONAL);
  CHECK(sb_remote_state(a, 1) == SB_STATE_OPERATIONAL);
  CHECK(bootup_events == 1);

  /* No PDOs before NMT start. */
  tx_status.temperature = 215;
  tx_status.counter = 7;
  run(120);
  CHECK(rx_status.temperature == 0);

  sb_nmt(mgr, SB_NMT_START, 5);
  run(60);
  CHECK(a->state == SB_STATE_OPERATIONAL);
  CHECK(sb_remote_state(mgr, 5) == SB_STATE_OPERATIONAL);
  CHECK(rx_status.temperature == 215 && rx_status.counter == 7);

  led = 1;
  sb_tpdo_send(mgr, 1);
  run(3);
  CHECK(led_rx == 1);
  CHECK(rpdo_callbacks == 1);

  /* Stopped: no PDOs, heartbeat still runs. */
  sb_nmt(mgr, SB_NMT_STOP, 5);
  run(3);
  tx_status.temperature = 300;
  run(120);
  CHECK(a->state == SB_STATE_STOPPED);
  CHECK(sb_remote_state(mgr, 5) == SB_STATE_STOPPED);
  CHECK(rx_status.temperature == 215);
  sb_nmt(mgr, SB_NMT_START, SB_ALL_NODES);
  run(60);
  CHECK(rx_status.temperature == 300);

  /* EMCY */
  sb_emcy(a, 0x5000, 0xDEADBEEF);
  run(3);
  CHECK(emcy_count == 1 && last_emcy_node == 5 && last_emcy.code == 0x5000 && last_emcy.spec == 1301);
  CHECK(last_emcy.info[0] == 0xEF && last_emcy.info[3] == 0xDE && (last_emcy.error_register & 1));
  const sb_frame_t *e = sent(SB_COB_EMCY + 5, -1);
  CHECK(e != NULL && e->length == 20 && e->data[4] == 0x00 && e->data[5] == 0x50 && e->data[6] == 0x01);
  CHECK(e != NULL && e->data[2] == (1301 & 0xFF) && e->data[3] == (1301 >> 8) && e->data[7] == 0xEF);
  CHECK(e != NULL && last_emcy.ms == (uint32_t)(e->data[14] | e->data[15] << 8 | e->data[16] << 16) && last_emcy.days == 0);
  sb_emcy_clear(a, 0);
  run(3);
  CHECK(emcy_count == 2 && last_emcy.code == SB_EMCY_RESET && last_emcy.error_register == 0);

  /* Raw CAN: user IDs only. */
  sb_frame_t f = { 0 };
  f.id = 0x6A0;
  f.length = 3;
  f.data[0] = 9;
  CHECK(sb_send(a, &f));
  f.id = 0x181;
  CHECK(!sb_send(a, &f));
  f.id = 0x12345678;
  f.extended = 1;
  CHECK(sb_send(a, &f));
  run(3);
  CHECK(raw_count == 2 && last_raw.extended && last_raw.id == 0x12345678);

  /* Heartbeat timeout */
  sims[1].on_bus = false;
  run(300);
  CHECK(sb_remote_state(mgr, 5) == SB_STATE_OFFLINE);
  CHECK(offline_events == 1);
  sims[1].on_bus = true;
  run(150);
  CHECK(sb_remote_state(mgr, 5) == SB_STATE_OPERATIONAL);
}

static void test_usdo(void)
{
  printf("USDO\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  sb_node_t *a = add_node(2, 0xAAAA);

  static volatile uint32_t setting = 1234;
  static volatile uint16_t readonly = 42;
  static volatile uint8_t big[200];
  static volatile uint8_t name[100];
  sb_add_entry(a, 0x2000, 1, SB_RW, &setting, 4, on_write);
  sb_add_entry(a, 0x2000, 2, SB_RO, &readonly, 2, NULL);
  sb_add_entry(a, 0x2100, 0, SB_RW, big, sizeof(big), NULL);
  sb_add_entry(a, 0x2200, 0, SB_RW | SB_DOMAIN, name, sizeof(name), NULL);
  for (int i = 0; i < 200; i++) big[i] = (uint8_t)i;

  sb_start(mgr, 1);
  sb_start(a, 5);
  run(5);

  uint32_t value = 0, length = 0;
  CHECK(sb_read(mgr, 5, 0x2000, 1, &value, 4, &length) == SB_ABORT_NONE && value == 1234 && length == 4);
  const sb_frame_t *q = sent(SB_COB_USDO_CLIENT + 1, 0x11);
  CHECK(q != NULL && q->length == 6 && q->data[0] == 5 && q->data[3] == 1 && q->data[4] == 0x00 && q->data[5] == 0x20);
  q = sent(SB_COB_USDO_SERVER + 5, 0x31);
  CHECK(q != NULL && q->data[0] == 1 && q->data[3] == 1 && q->data[5] == 0x20 && q->data[6] == SB_TYPE_UNSIGNED32);
  CHECK(q != NULL && q->data[7] == 4 && q->data[8] == (1234 & 0xFF) && q->data[9] == (1234 >> 8));
  value = 99;
  CHECK(sb_write(mgr, 5, 0x2000, 1, &value, 4, SB_TYPE_UNSIGNED32) == SB_ABORT_NONE);
  CHECK(setting == 99 && write_callbacks == 1);
  CHECK(sb_write(mgr, 5, 0x2000, 2, &value, 2, SB_TYPE_UNSIGNED16) == SB_ABORT_READ_ONLY);
  CHECK(sb_write(mgr, 5, 0x2000, 1, &value, 2, 0) == SB_ABORT_LENGTH_LOW);
  CHECK(sb_read(mgr, 5, 0x2000, 9, &value, 4, &length) == SB_ABORT_NO_SUBINDEX);
  CHECK(sb_read(mgr, 5, 0x3000, 0, &value, 4, &length) == SB_ABORT_NO_OBJECT);
  q = sent(SB_COB_USDO_SERVER + 5, 0x7F);
  CHECK(q != NULL && q->length == 7 && q->data[3] == 0 && q->data[4] == 0x00 && q->data[5] == 0x30 && q->data[6] == 0x33);
  CHECK(sb_read(mgr, 6, 0x2000, 1, &value, 4, &length) == SB_ABORT_TIMEOUT);

  /* Identity and built-in objects */
  CHECK(sb_read(mgr, 5, 0x1018, 4, &value, 4, &length) == SB_ABORT_NONE && value == 0xAAAA);
  CHECK(sb_read(mgr, 5, 0x1018, 1, &value, 4, &length) == SB_ABORT_NONE && value == SB_VENDOR_ID_DEFAULT);
  uint8_t sub0 = 0;
  CHECK(sb_read(mgr, 5, 0x1018, 0, &sub0, 1, &length) == SB_ABORT_NONE && sub0 == 4 && length == 1);
  uint16_t hb = 0;
  CHECK(sb_read(mgr, 5, 0x1017, 0, &hb, 2, &length) == SB_ABORT_NONE && hb == SB_HEARTBEAT_MS);
  value = 1;
  CHECK(sb_write(mgr, 5, 0x1018, 4, &value, 4, 0) == SB_ABORT_READ_ONLY);

  /* Segmented: 200 bytes each way */
  uint8_t buffer[256];
  CHECK(sb_read(mgr, 5, 0x2100, 0, buffer, sizeof(buffer), &length) == SB_ABORT_NONE && length == 200);
  bool same = true;
  for (int i = 0; i < 200; i++) same &= buffer[i] == (uint8_t)i;
  CHECK(same);
  CHECK(sb_read(mgr, 5, 0x2100, 0, buffer, 100, &length) == SB_ABORT_OUT_OF_MEMORY);
  for (int i = 0; i < 200; i++) buffer[i] = (uint8_t)(255 - i);
  CHECK(sb_write(mgr, 5, 0x2100, 0, buffer, 200, 0) == SB_ABORT_NONE);
  same = true;
  for (int i = 0; i < 200; i++) same &= big[i] == (uint8_t)(255 - i);
  CHECK(same);
  CHECK(sb_write(mgr, 5, 0x2100, 0, buffer, 150, 0) == SB_ABORT_LENGTH_LOW);

  /* Domain: any length up to its size */
  const char *text = "Skipper bus module with a name longer than one 56-byte frame";
  CHECK(sb_write(mgr, 5, 0x2200, 0, text, (uint32_t)strlen(text), SB_TYPE_VISIBLE_STRING) == SB_ABORT_NONE);
  memset(buffer, 0, sizeof(buffer));
  CHECK(sb_read(mgr, 5, 0x2200, 0, buffer, sizeof(buffer), &length) == SB_ABORT_NONE && length == strlen(text));
  CHECK(memcmp(buffer, text, strlen(text)) == 0);
  CHECK(sb_write(mgr, 5, 0x2200, 0, buffer, 101, 0) == SB_ABORT_LENGTH_HIGH);

  /* Heartbeat period, saved with 1010h, back after a power cycle. */
  hb = 250;
  CHECK(sb_write(mgr, 5, 0x1017, 0, &hb, 2, 0) == SB_ABORT_NONE && a->heartbeat_ms == 250);
  value = 0x12345678;
  CHECK(sb_write(mgr, 5, 0x1010, 1, &value, 4, 0) == SB_ABORT_STORE);
  value = 0x65766173;   /* "save" */
  CHECK(sb_write(mgr, 5, 0x1010, 1, &value, 4, 0) == SB_ABORT_NONE && sims[1].saves == 1);
  a = power_cycle(1);
  sb_start(a, 5);
  CHECK(a->heartbeat_ms == 250);
  value = 0x64616F6C;   /* "load": defaults after the next reset */
  run(5);
  CHECK(sb_write(mgr, 5, 0x1011, 1, &value, 4, 0) == SB_ABORT_NONE);
  sb_nmt(mgr, SB_NMT_RESET_COMMUNICATION, 5);
  run(5);
  CHECK(a->heartbeat_ms == SB_HEARTBEAT_MS);

  /* Stopped nodes don't answer. */
  sb_nmt(mgr, SB_NMT_STOP, 5);
  run(3);
  CHECK(sb_read(mgr, 5, 0x2000, 1, &value, 4, &length) == SB_ABORT_TIMEOUT);
}

static void test_pdo_link(void)
{
  printf("Module to module PDO link set up over USDO\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  sb_node_t *a = add_node(2, 0xA);
  sb_node_t *b = add_node(3, 0xB);
  static volatile uint16_t out = 0, in = 0;
  sb_tpdo(a, 1, &out, 2, 20);
  sb_rpdo(b, 2, &in, 2, NULL);
  sb_start(mgr, 1);
  sb_start(a, 2);
  sb_start(b, 3);
  run(5);
  uint32_t cob = SB_COB_TPDO(1) + 2;
  CHECK(sb_write(mgr, 3, 0x1401, 1, &cob, 4, 0) == SB_ABORT_NONE);
  uint32_t check = 0, length;
  CHECK(sb_read(mgr, 3, 0x1401, 1, &check, 4, &length) == SB_ABORT_NONE && check == cob);
  CHECK(sb_write(mgr, 3, 0x1402, 1, &cob, 4, 0) == SB_ABORT_VALUE);   /* B has no RPDO3 */
  sb_nmt(mgr, SB_NMT_START, 0);
  out = 777;
  run(50);
  CHECK(in == 777);
}

static bool distinct_ids(int first, int count)
{
  for (int i = first; i < first + count; i++) {
    uint8_t id = sims[i].node.node_id;
    if (id < SB_FIRST_CLAIM_ID || id > 127) {
      return false;
    }
    for (int k = first; k < i; k++) {
      if (sims[k].node.node_id == id) {
        return false;
      }
    }
  }
  return true;
}

static void test_claim(void)
{
  printf("Claiming node IDs\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  mgr->on_emcy = on_emcy;
  emcy_count = 0;
  sb_start(mgr, 1);
  /* Five modules start together; two have serials that hash to the same ID. */
  uint32_t serials[5] = { 0x1234ABCD, 0x1234ABCE, 0x00000001, 0x00000001 + 126, 0xFFFFFFFF };
  for (int i = 0; i < 5; i++) {
    add_node(0x10, serials[i]);
  }
  for (int i = 1; i <= 5; i++) {
    sb_start(&sims[i].node, 0);
    CHECK(sims[i].node.node_id == SB_UNCONFIGURED && sims[i].node.state == SB_STATE_UNCONFIGURED);
  }
  uint32_t start = now_ms;
  run(SB_CLAIM_LISTEN_MS + 64 + 5);
  printf("  5 modules starting together: IDs after %u ms:", (unsigned)(now_ms - start));
  for (int i = 1; i <= 5; i++) {
    printf(" %u", sims[i].node.node_id);
  }
  printf("\n");
  CHECK(distinct_ids(1, 5));
  run(300);
  CHECK(distinct_ids(1, 5));
  for (int i = 1; i <= 5; i++) {
    sb_node_t *m = &sims[i].node;
    CHECK(m->state == SB_STATE_PRE_OPERATIONAL && m->stored.node_id == m->node_id);
    CHECK(sb_find_node(mgr, serials[i - 1]) == m->node_id);
  }
  CHECK(sb_find_node(mgr, 0x5555) == 0);
  CHECK(emcy_count == 0);

  /* The heartbeat says who sent it. */
  const sb_frame_t *hb = sent(SB_COB_HEARTBEAT + sims[1].node.node_id, -1);
  CHECK(hb != NULL && hb->length == SB_HEARTBEAT_LENGTH && sb_get32_test(&hb->data[1]) == 0x1234ABCD
        && hb->data[5] == 0);

  /* Power cycled, they come back with the same IDs, whatever the order. */
  uint8_t ids[6];
  for (int i = 1; i <= 5; i++) {
    ids[i] = sims[i].node.node_id;
  }
  for (int i = 5; i >= 1; i--) {
    power_cycle(i);
    sb_start(&sims[i].node, 0);
    run(7);
  }
  run(SB_CLAIM_LISTEN_MS + 64);
  for (int i = 1; i <= 5; i++) {
    CHECK(sims[i].node.node_id == ids[i]);
  }

  /* A module that kept another's ID in flash (it was away while the other
   * took it) hears it in use and claims another. */
  sims[1].on_bus = false;
  power_cycle(1);
  sims[1].node.stored.node_id = ids[2];
  sb_store_write(&sims[1].node);
  power_cycle(1);
  sims[1].on_bus = true;
  sb_start(&sims[1].node, 0);
  run(SB_CLAIM_LISTEN_MS + 64 + 5);
  CHECK(sims[1].node.node_id != ids[2] && distinct_ids(1, 5));
  CHECK(sims[2].node.node_id == ids[2]);

  /* Two nodes on the same ID (here set by LSS, as if claimed together):
   * the lower identity keeps it, the other moves. */
  sb_node_t *low = &sims[3].node, *high = &sims[4].node;   /* serials 1 and 127 */
  high->pending_id = low->node_id;
  sb_reset_communication(high);
  CHECK(high->node_id == low->node_id);
  run(250);
  CHECK(low->node_id == ids[3] && high->node_id != ids[3] && distinct_ids(1, 5));
  CHECK(high->stored.node_id == high->node_id);
  CHECK(sb_find_node(mgr, 1) == ids[3] && sb_find_node(mgr, 127) == high->node_id);
  CHECK(emcy_count == 0);

  /* A node with a fixed ID keeps it, even against a lower identity. */
  sb_node_t *fixed = add_node(0x20, 0x00000000);   /* the lowest identity there is */
  (void)fixed;
  sb_node_t *claimer = &sims[3].node;
  uint8_t taken = claimer->node_id;
  sb_start(&sims[6].node, taken);
  run(250);
  CHECK(sims[6].node.node_id == taken && claimer->node_id != taken && distinct_ids(1, 5));

  /* A stored manager ID (from an old assignment) is never claimed. */
  sims[2].node.stored.node_id = SB_MANAGER_ID;
  sb_store_write(&sims[2].node);
  power_cycle(2);
  sb_start(&sims[2].node, 0);
  run(SB_CLAIM_LISTEN_MS + 64 + 5);
  CHECK(sims[2].node.node_id >= SB_FIRST_CLAIM_ID && distinct_ids(1, 5));
}

/* Store a bit rate in a node's flash, as if it ran there last time. */
static sb_node_t *stored_at(int index, int rate)
{
  sb_node_t *n = power_cycle(index);
  sb_set_bitrate(n, rate);
  sb_start(n, 0);
  n = power_cycle(index);
  n->auto_start = true;
  return n;
}

static void test_bitrate_change(void)
{
  printf("Changing the bit rate, nobody in charge\n");
  reset_sim();
  srand(3);
  sb_node_t *n[3];
  for (int i = 0; i < 3; i++) {
    n[i] = add_node(2, 0xA000u + (uint32_t)i);
    with_bitrate(n[i]);
    n[i]->auto_start = true;
  }
  for (int i = 0; i < 3; i++) {
    sb_start(n[i], 0);
  }

  /* A cold bus: everyone searches, hears nothing, and joins at the default. */
  int ms = run_until_rate(n[0], 0, 4000);
  printf("  cold start: joined in %d ms\n", ms);
  CHECK(ms >= (SB_BITRATE_COUNT - 1) * SB_BITRATE_LISTEN_MS);
  run(1000);
  uint8_t ids[3];
  for (int i = 0; i < 3; i++) {
    CHECK(sb_bitrate(n[i]) == 0 && n[i]->state == SB_STATE_OPERATIONAL);
    ids[i] = n[i]->node_id;
  }
  CHECK(sb_find_node(n[0], 0xA001) == ids[1] && sb_find_node(n[2], 0xA000) == ids[0]);

  /* Any node moves the bus: everyone switches together, keeps its node ID. */
  CHECK(!sb_bitrate_request(n[0], SB_BITRATE_COUNT));
  CHECK(sb_bitrate_request(n[1], 3));
  run(SB_BITRATE_SWITCH_MS - 10);
  CHECK(sb_bitrate(n[0]) == 0 && sb_bitrate(n[2]) == 0);
  run(20);
  for (int i = 0; i < 3; i++) {
    CHECK(sb_bitrate(n[i]) == 3);
  }
  run(SB_BITRATE_CONFIRM_MS + 100);
  for (int i = 0; i < 3; i++) {
    CHECK(sb_bitrate(n[i]) == 3 && n[i]->stored.bitrate == 3);
    CHECK(n[i]->node_id == ids[i] && n[i]->state == SB_STATE_OPERATIONAL);
    CHECK(sims[i].bad_sends == 0);
  }
  CHECK(sb_remote_state(n[0], ids[2]) == SB_STATE_OPERATIONAL);

  /* Nobody follows: the requester goes back to the last rate it heard. */
  sims[1].on_bus = sims[2].on_bus = false;
  CHECK(sb_bitrate_request(n[0], 5));
  run(SB_BITRATE_SWITCH_MS + 10);
  CHECK(sb_bitrate(n[0]) == 5 && n[0]->stored.bitrate == 5);
  run(SB_BITRATE_CONFIRM_MS - 50);
  CHECK(sb_bitrate(n[0]) == 5);
  run(100);
  CHECK(sb_bitrate(n[0]) == 3 && n[0]->stored.bitrate == 3);
  sims[1].on_bus = sims[2].on_bus = true;
  run(500);
  CHECK(sb_bitrate(n[1]) == 3 && sb_remote_state(n[0], ids[1]) == SB_STATE_OPERATIONAL);

  /* A node that missed the request finds the new rate by searching. */
  sims[2].on_bus = false;
  CHECK(sb_bitrate_request(n[0], 1));
  run(SB_BITRATE_SWITCH_MS + SB_BITRATE_CONFIRM_MS);
  CHECK(sb_bitrate(n[0]) == 1 && sb_bitrate(n[1]) == 1 && sb_bitrate(n[2]) == 3);
  sims[2].on_bus = true;
  ms = run_until_rate(n[2], 1, SB_BITRATE_LOST_MS + SB_BITRATE_COUNT * SB_BITRATE_LISTEN_MS + 600);
  printf("  missed the request: found the new rate in %d ms\n", ms);
  CHECK(ms > 0);
  CHECK(sb_bitrate(n[0]) == 1 && sb_bitrate(n[1]) == 1);

  /* Two boards stored at different rates start together: they meet. */
  uint32_t worst = 0;
  for (int seed = 0; seed < 20; seed++) {
    srand((unsigned)seed);
    sims[2].on_bus = false;
    n[0] = stored_at(0, 3);
    n[1] = stored_at(1, 5);
    sims[0].bad_sends = sims[1].bad_sends = 0;
    now_ms += (uint32_t)(rand() % 50);
    sb_start(n[0], 0);
    now_ms += (uint32_t)(rand() % 50);
    sb_start(n[1], 0);
    uint32_t start = now_ms;
    while (now_ms - start < 15000
           && !(sb_bitrate(n[0]) >= 0 && sb_bitrate(n[0]) == sb_bitrate(n[1])
                && sb_find_node(n[0], 0xA001) != 0 && sb_find_node(n[1], 0xA000) != 0)) {
      step();
    }
    if (now_ms - start > worst) {
      worst = now_ms - start;
    }
    CHECK(now_ms - start < 15000);
    CHECK(sims[0].bad_sends == 0 && sims[1].bad_sends == 0);
  }
  printf("  stored at different rates, started together: met within %u ms\n", (unsigned)worst);
}

static void test_find(void)
{
  printf("Finding modules by board ID\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  add_node(0x10, 0x1234ABCD);
  add_node(0x10, 0x1234ABCE);
  add_node(0x20, 0x00000001);
  mgr->auto_start = true;
  sb_start(mgr, 1);
  for (int i = 1; i < 4; i++) {
    sb_start(&sims[i].node, 0);
  }

  /* Started with the manager: found once they have claimed their IDs. */
  sb_bus_module_t modules[3] = { { .board_id = 0x1234ABCE }, { .board_id = 0x00000001 }, { .board_id = 0x5555 } };
  uint32_t start = now_ms;
  int online = sb_bus_find(mgr, modules, 2);
  printf("  modules starting with the manager: %u ms\n", (unsigned)(now_ms - start));
  CHECK(online == 2);
  CHECK(modules[0].found && modules[0].node_id == sims[2].node.node_id && modules[0].identity[1] == 0x10);
  CHECK(modules[1].found && modules[1].node_id == sims[3].node.node_id && modules[1].identity[1] == 0x20);
  run(5);
  CHECK(sims[2].node.state == SB_STATE_OPERATIONAL && sims[3].node.state == SB_STATE_OPERATIONAL);
  CHECK(sims[1].node.state == SB_STATE_PRE_OPERATIONAL);   /* not declared: left alone */

  /* All running: found at once. */
  start = now_ms;
  online = sb_bus_find(mgr, modules, 2);
  printf("  modules running: %u ms\n", (unsigned)(now_ms - start));
  CHECK(online == 2 && now_ms - start < 50);

  /* One missing: the others are found, after the wait. */
  start = now_ms;
  online = sb_bus_find(mgr, modules, 3);
  printf("  with a module missing: %u ms\n", (unsigned)(now_ms - start));
  CHECK(online == 2 && !modules[2].found && modules[2].node_id == 0);

  /* A module that reboots shows up as a boot-up. */
  bootup_events = 0;
  mgr->on_remote_state = on_remote;
  power_cycle(2);
  sb_start(&sims[2].node, 0);
  run(SB_CLAIM_LISTEN_MS + 64 + 5);
  CHECK(bootup_events == 1 && sims[2].node.node_id == modules[0].node_id);
}


static void test_usdo_sizes(void)
{
  printf("USDO lengths around the frame limits\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  sb_node_t *a = add_node(2, 0xAAAA);
  static volatile uint8_t blob[300];
  sb_add_entry(a, 0x2300, 0, SB_RW | SB_DOMAIN, blob, sizeof(blob), NULL);
  sb_start(mgr, 1);
  sb_start(a, 5);
  run(5);

  static const uint32_t sizes[] = { 0, 1, 55, 56, 57, 60, 61, 64, 116, 117, 120, 121, 180, 255, 256, 300 };
  uint8_t out[300], in[300];
  for (unsigned k = 0; k < sizeof(sizes) / sizeof(sizes[0]); k++) {
    uint32_t size = sizes[k], length = 0;
    for (uint32_t i = 0; i < size; i++) out[i] = (uint8_t)(i * 7 + k);
    memset(in, 0, sizeof(in));
    bool ok = sb_write(mgr, 5, 0x2300, 0, out, size, SB_TYPE_DOMAIN) == SB_ABORT_NONE
           && sb_read(mgr, 5, 0x2300, 0, in, sizeof(in), &length) == SB_ABORT_NONE
           && length == size && memcmp(in, out, size) == 0;
    if (!ok) printf("  size %u\n", (unsigned)size);
    CHECK(ok);
  }
  /* 300 bytes: write initiate, 4 full segments, then the last 60. */
  const sb_frame_t *f = sent(SB_COB_USDO_CLIENT + 1, 0x02);
  CHECK(f != NULL && f->length == 12 && f->data[6] == SB_TYPE_DOMAIN && f->data[8] == (300 & 0xFF) && f->data[9] == 1);
  f = sent(SB_COB_USDO_CLIENT + 1, 0x03);
  CHECK(f != NULL && f->length == 64 && f->data[3] == 3);
  f = sent(SB_COB_USDO_CLIENT + 1, 0x04);
  CHECK(f != NULL && f->data[3] == 60);
  f = sent(SB_COB_USDO_SERVER + 5, 0x24);
  CHECK(f != NULL && f->length == 3);
  f = sent(SB_COB_USDO_SERVER + 5, 0x32);
  CHECK(f != NULL && f->length == 12 && f->data[8] == (300 & 0xFF) && f->data[9] == 1);
  f = sent(SB_COB_USDO_SERVER + 5, 0x34);
  CHECK(f != NULL && f->data[3] == 60);
}

/* A client from another stack that counts segments from 1. */
static void test_usdo_other_client(void)
{
  printf("USDO segmented read by a client counting from 1\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  sb_node_t *a = add_node(2, 0xAAAA);
  static volatile uint8_t big[130];
  for (int i = 0; i < 130; i++) big[i] = (uint8_t)(i + 1);
  sb_add_entry(a, 0x2100, 0, SB_RO, big, sizeof(big), NULL);
  sb_start(mgr, 1);
  sb_start(a, 5);
  run(5);

  sb_frame_t r = { 0 };
  r.id = SB_COB_USDO_CLIENT + 9;
  r.length = 6;
  r.data[0] = 5; r.data[1] = 0x11; r.data[2] = 42; r.data[3] = 0; r.data[4] = 0x00; r.data[5] = 0x21;
  sb_receive(a, &r);
  run(2);
  const sb_frame_t *f = sent(SB_COB_USDO_SERVER + 5, 0x32);
  CHECK(f != NULL && f->data[0] == 9 && f->data[2] == 42 && f->data[8] == 130);

  uint8_t got[130];
  uint32_t offset = 0;
  for (uint8_t counter = 1; counter <= 3; counter++) {
    r.length = 4;
    r.data[1] = 0x13;
    r.data[3] = counter;
    sb_receive(a, &r);
    run(2);
    f = sent(SB_COB_USDO_SERVER + 5, counter < 3 ? 0x33 : 0x34);
    if (f == NULL) break;
    uint32_t n = counter < 3 ? 60 : f->data[3];
    CHECK(counter == 3 || f->data[3] == counter);
    memcpy(got + offset, &f->data[4], n);
    offset += n;
  }
  CHECK(offset == 130 && memcmp(got, (const void *)big, 130) == 0);

  /* A wrong counter is refused. */
  r.length = 6; r.data[1] = 0x11; r.data[2] = 43; r.data[3] = 0;
  sb_receive(a, &r);
  run(2);
  r.length = 4; r.data[1] = 0x13; r.data[3] = 0;
  sb_receive(a, &r);
  run(2);
  r.data[3] = 5;
  sb_receive(a, &r);
  run(2);
  f = sent(SB_COB_USDO_SERVER + 5, 0x7F);
  CHECK(f != NULL && f->data[2] == 43 && f->data[6] == SB_ABORT_COUNTER);

  /* Bulk transfer is not supported. */
  r.length = 12; r.data[1] = 0x06; r.data[2] = 44;
  sb_receive(a, &r);
  run(2);
  f = sent(SB_COB_USDO_SERVER + 5, 0x7F);
  CHECK(f != NULL && f->data[2] == 44 && f->data[6] == SB_ABORT_COMMAND);
}

static void test_pdo_settings(void)
{
  printf("PDO transmission type, inhibit time, event timer\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  sb_node_t *a = add_node(2, 0xA);
  static volatile uint16_t out = 0, in = 0;
  static volatile uint8_t cmd = 0;
  sb_tpdo(a, 1, &out, 2, 0);
  sb_rpdo(a, 1, &cmd, 1, NULL);
  sb_rpdo(mgr, 1, &in, 2, NULL);
  sb_set_pdo_cob(mgr, false, 1, SB_COB_TPDO(1) + 2);
  mgr->on_emcy = on_emcy;
  emcy_count = 0;
  sb_start(mgr, 1);
  sb_start(a, 2);
  run(5);

  uint8_t u8 = 0;
  uint16_t u16 = 0;
  uint32_t length;
  CHECK(sb_read(mgr, 2, 0x1800, 0, &u8, 1, &length) == SB_ABORT_NONE && u8 == 6);
  CHECK(sb_read(mgr, 2, 0x1800, 2, &u8, 1, &length) == SB_ABORT_NONE && u8 == SB_PDO_EVENT);
  CHECK(sb_read(mgr, 2, 0x1400, 0, &u8, 1, &length) == SB_ABORT_NONE && u8 == 2);
  CHECK(sb_read(mgr, 2, 0x1800, 4, &u8, 1, &length) == SB_ABORT_NO_SUBINDEX);
  u8 = 1;
  CHECK(sb_write(mgr, 2, 0x1800, 2, &u8, 1, 0) == SB_ABORT_VALUE);   /* SYNC: not yet */
  u8 = SB_PDO_EVENT_PROFILE;
  CHECK(sb_write(mgr, 2, 0x1800, 2, &u8, 1, 0) == SB_ABORT_NONE && a->tpdo[0].type == SB_PDO_EVENT_PROFILE);
  u8 = 241;
  CHECK(sb_write(mgr, 2, 0x1800, 6, &u8, 1, 0) == SB_ABORT_VALUE);
  u16 = 200;   /* 20 ms */
  CHECK(sb_write(mgr, 2, 0x1800, 3, &u16, 2, 0) == SB_ABORT_NONE);
  u16 = 10;
  CHECK(sb_write(mgr, 2, 0x1800, 5, &u16, 2, 0) == SB_ABORT_NONE);

  /* Event timer 10 ms, but the inhibit time holds it to one per 20 ms. */
  sb_nmt(mgr, SB_NMT_START, 0);
  run(5);
  long tpdos = 0;
  for (int i = 0; i < 200; i++) {
    long start = log_count;
    run(1);
    for (long k = start; k < log_count; k++) {
      if (log_frames[k % LOG_SIZE].id == SB_COB_TPDO(1) + 2) tpdos++;
    }
  }
  CHECK(tpdos >= 9 && tpdos <= 11);

  /* Saved with 1010h, back after a power cycle. */
  uint32_t save = 0x65766173;
  CHECK(sb_write(mgr, 2, 0x1010, 1, &save, 4, 0) == SB_ABORT_NONE);
  a = power_cycle(1);
  sb_tpdo(a, 1, &out, 2, 0);
  sb_rpdo(a, 1, &cmd, 1, NULL);
  sb_start(a, 2);
  CHECK(a->tpdo[0].inhibit == 200 && a->tpdo[0].interval == 10 && a->tpdo[0].type == SB_PDO_EVENT_PROFILE);

  /* An RPDO that is too short is not used and reported once. */
  run(5);
  sb_nmt(mgr, SB_NMT_START, 2);
  run(5);
  cmd = 5;
  sb_frame_t r = { 0 };
  r.id = SB_COB_RPDO(1) + 2;
  r.length = 0;
  sb_receive(a, &r);
  sb_receive(a, &r);
  run(3);
  CHECK(cmd == 5 && emcy_count == 1 && last_emcy.code == SB_EMCY_PDO_LENGTH);
}

static void test_collision(void)
{
  printf("Two nodes with the same ID\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  sb_node_t *a = add_node(2, 0xA);
  sb_node_t *b = add_node(3, 0xB);
  mgr->on_emcy = on_emcy;
  emcy_count = 0;
  sb_start(mgr, 1);
  sb_start(a, 7);
  sb_start(b, 7);
  run(250);
  CHECK(emcy_count >= 1 && last_emcy_node == 7 && last_emcy.code == SB_EMCY_ID_COLLISION);
  int count = emcy_count;
  run(500);
  CHECK(emcy_count == count);   /* once per node, until reset */
}

/* Bus time of node b minus node a, at one moment. */
static int64_t time_apart(sb_node_t *a, sb_node_t *b)
{
  true_ns = (uint64_t)(now_ms - 1) * 1000000u + 950000u;   /* after the last step, before the next */
  uint64_t ta = sb_time_ns(a);
  uint64_t tb = sb_time_ns(b);
  return (int64_t)(tb - ta);
}

static sb_node_t *add_clock(uint32_t serial, double ppm, uint32_t offset)
{
  sb_node_t *n = add_node(1, serial);
  sim_t *s = &sims[sim_count - 1];
  s->clock = true;
  s->ppm = ppm;
  s->offset = offset;
  n->port.ticks = sim_ticks;
  n->port.ticks_hz = SIM_HZ;
  n->port.alarm = sim_alarm;
  n->port.alarm_now = sim_alarm_now;
  return n;
}

static void test_bus_time(void)
{
  printf("Bus time\n");
  reset_sim();
  srand(1);
  stamp_jitter_ns = 0;
  now_ms = 5000;
  sb_node_t *mgr = add_clock(0x1111, 0, 0x12345678);
  sb_node_t *fast = add_clock(0xA, 40, 0xF0000000);   /* wraps soon */
  sb_node_t *slow = add_clock(0xB, -25, 7);
  sb_start(mgr, 1);
  sb_start(fast, 2);
  sb_start(slow, 3);
  CHECK(!sb_time_synced(fast) && sb_time_since_sync(fast) == UINT32_MAX);
  sb_time_producer(mgr, true);

  run(5);
  CHECK(sent(SB_COB_SYNC, -1) != NULL && sent(SB_COB_SYNC, -1)->length == 0);
  const sb_frame_t *t = sent(SB_COB_BUS_TIME, -1);
  CHECK(t != NULL && t->length == sb_dlc_length(SB_TIME_LENGTH) && t->data[16] == 0);
  CHECK(sb_time_synced(fast) && sb_time_synced(slow));
  CHECK(fast->time.steps == 1);
  CHECK(sb_time_since_sync(mgr) == 0);
  int64_t first = time_apart(mgr, fast);
  CHECK(first > -2000 && first < 2000);   /* 40 ppm over the few ms since the SYNC */

  run(3000);
  int64_t worst = 0;
  for (int i = 0; i < 50; i++) {
    run(37);
    int64_t d1 = time_apart(mgr, fast), d2 = time_apart(mgr, slow);
    if (d1 < 0) d1 = -d1;
    if (d2 < 0) d2 = -d2;
    if (d1 > worst) worst = d1;
    if (d2 > worst) worst = d2;
  }
  printf("  worst %lld ns apart, no jitter\n",(long long)worst);
  CHECK(worst < 50);
  CHECK(fast->time.steps == 1 && slow->time.steps == 1);
  CHECK(fast->time.freq < 0 && slow->time.freq > 0);   /* slowed down, sped up */

  /* Stamps 100 ns either way. */
  stamp_jitter_ns = 100;
  run(2000);
  worst = 0;
  for (int i = 0; i < 100; i++) {
    run(41);
    int64_t d = time_apart(mgr, fast);
    if (d < 0) d = -d;
    if (d > worst) worst = d;
  }
  printf("  worst %lld ns apart, 100 ns jitter\n",(long long)worst);
  CHECK(worst < 300);
  stamp_jitter_ns = 0;

  /* The micros the sketches use. */
  true_ns = (uint64_t)(now_ms - 1) * 1000000u + 950000u;   /* after the last step, before the next */
  uint32_t a = sb_time_micros(mgr), b = sb_time_micros(fast);
  CHECK((int32_t)(a - b) >= -1 && (int32_t)(a - b) <= 1);

  /* Objects: 1005h, 1006h, 1013h. */
  uint32_t value = 0, length = 0;
  CHECK(sb_read(fast, 1, 0x1005, 0, &value, 4, &length) == SB_ABORT_NONE && value == 0x40000080UL);
  CHECK(sb_read(mgr, 2, 0x1005, 0, &value, 4, &length) == SB_ABORT_NONE && value == 0x80);
  CHECK(sb_read(mgr, 2, 0x1006, 0, &value, 4, &length) == SB_ABORT_NONE && value == SB_SYNC_PERIOD_US);
  CHECK(sb_read(mgr, 2, 0x1013, 0, &value, 4, &length) == SB_ABORT_NONE);
  value = 0x81;
  CHECK(sb_write(mgr, 2, 0x1005, 0, &value, 4, SB_TYPE_UNSIGNED32) == SB_ABORT_VALUE);
  value = 500;
  CHECK(sb_write(mgr, 2, 0x1006, 0, &value, 4, SB_TYPE_UNSIGNED32) == SB_ABORT_VALUE);
  value = 20000;
  CHECK(sb_write(fast, 1, 0x1006, 0, &value, 4, SB_TYPE_UNSIGNED32) == SB_ABORT_NONE);
  long syncs = 0;
  long before = log_count;
  run(200);
  for (long i = before; i < log_count; i++) {
    if (log_frames[i % LOG_SIZE].id == SB_COB_SYNC) syncs++;
  }
  CHECK(syncs >= 9 && syncs <= 11);

  CHECK(sb_time_synced(mgr) && sb_time_since_sync(mgr) == 0);
  CHECK(sb_time_since_sync(fast) < 150);

  /* Producer gone: the others keep their time but are no longer synced. */
  sb_time_producer(mgr, false);
  true_ns = (uint64_t)(now_ms - 1) * 1000000u + 950000u;
  uint64_t was = sb_time_ns(fast);
  run(500);
  CHECK(!sb_time_synced(fast));
  CHECK(sb_time_since_sync(fast) >= 500);
  true_ns = (uint64_t)(now_ms - 1) * 1000000u + 950000u;
  int64_t gone = (int64_t)(sb_time_ns(fast) - was);
  CHECK(gone > 499990000LL && gone < 500010000LL);   /* kept counting */
  int64_t d = time_apart(mgr, fast);
  CHECK(d > -2000 && d < 2000);   /* still close: the rate was learnt */

  /* A big jump (another producer): step. */
  sims[0].offset += 500000000u;   /* 5 s at 100 MHz */
  sb_time_producer(mgr, true);
  run(300);
  CHECK(fast->time.steps == 2);
  CHECK(sb_time_synced(fast));

  /* Past 2^32 us (71 minutes): the nodes still agree on the whole time. */
  for (int m = 0; m < 2; m++) {
    mgr->time.map[m].bus += 5000000000000ULL;   /* about 83 minutes on */
  }
  run(300);
  CHECK(fast->time.steps == 3);
  int64_t apart = time_apart(mgr, fast);
  CHECK(apart > -2000 && apart < 2000);
}

/* What each node's timer callback saw: real time and its bus time. */
#define FIRES 256
static uint64_t fire_true[3][FIRES], fire_bus[3][FIRES];
static int fires[3];
static sb_node_t *timer_nodes[3];
static uint64_t fire_set[3][FIRES];
static void fired(int k, uint64_t set)
{
  if (fires[k] < FIRES) {
    fire_set[k][fires[k]] = set;
    fire_true[k][fires[k]] = true_ns;
    fire_bus[k][fires[k]] = sb_time_ns(timer_nodes[k]);
  }
  fires[k]++;
}
static void fired0(uint64_t t, void *arg) { (void)arg; fired(0, t); }
static void fired1(uint64_t t, void *arg) { (void)arg; fired(1, t); }
static void fired2(uint64_t t, void *arg) { (void)arg; fired(2, t); }
static int once_count;
static uint64_t once_time;
static void *once_arg;
static void once(uint64_t t, void *arg) { once_count++; once_time = t; once_arg = arg; }

static void test_timers(void)
{
  printf("Timers at bus times\n");
  reset_sim();
  srand(2);
  stamp_jitter_ns = 50;
  now_ms = 9000;
  sb_node_t *mgr = add_clock(0x1111, 0, 0x89ABCDEF);
  sb_node_t *a = add_clock(0xA, 30, 0xFFF00000);
  sb_node_t *b = add_clock(0xB, -15, 3);
  timer_nodes[0] = mgr;
  timer_nodes[1] = a;
  timer_nodes[2] = b;
  sb_start(mgr, 1);
  sb_start(a, 2);
  sb_start(b, 3);
  sb_time_producer(mgr, true);
  run(3000);

  /* Every 1 ms from a time 10 ms ahead, on all three. */
  true_ns = (uint64_t)(now_ms - 1) * 1000000u + 950000u;
  uint64_t first = (sb_time_ns(mgr) / 1000000u + 10u) * 1000000u + 123456u;
  memset(fires, 0, sizeof(fires));
  int t0 = sb_timer_every(mgr, 1000000u, first, fired0, NULL);
  int t1 = sb_timer_every(a, 1000000u, first, fired1, NULL);
  int t2 = sb_timer_every(b, 1000000u, first, fired2, NULL);
  CHECK(t0 >= 0 && t1 >= 0 && t2 >= 0);
  run(110);
  CHECK(fires[0] >= 99 && fires[0] <= 101 && fires[1] == fires[0] && fires[2] == fires[0]);
  CHECK(fire_bus[0][0] >= first && fire_bus[0][0] - first < 20);   /* the first one lands on it */
  bool on_grid = true;   /* each call gets the time it was set for */
  for (int i = 0; i < fires[0] && i < FIRES; i++) {
    for (int k = 0; k < 3; k++) {
      on_grid = on_grid && fire_set[k][i] == first + (uint64_t)i * 1000000u;
    }
  }
  CHECK(on_grid);
  int64_t worst = 0, late = 0;
  for (int i = 0; i < fires[0] && i < FIRES; i++) {
    for (int k = 1; k < 3; k++) {
      int64_t d = (int64_t)(fire_true[k][i] - fire_true[0][i]);
      if (d < 0) d = -d;
      if (d > worst) worst = d;
    }
    for (int k = 0; k < 3; k++) {
      int64_t l = (int64_t)(fire_bus[k][i] - (first + (uint64_t)i * 1000000u));
      if (l < 0) l = -l;
      if (l > late) late = l;
    }
  }
  printf("  1 ms timers: worst %lld ns apart between boards, %lld ns off in bus time\n",(long long)worst, (long long)late);
  CHECK(worst < 300);
  CHECK(late < 300);

  /* Cancel. */
  sb_timer_cancel(a, t1);
  int count = fires[1];
  run(20);
  CHECK(fires[1] == count);

  /* A first time long past: carries on in step with it. */
  int t3 = sb_timer_every(a, 1000000u, first - 2000000000ULL, fired1, NULL);
  CHECK(t3 >= 0);
  count = fires[1];
  run(20);
  CHECK(fires[1] >= count + 19);
  if (fires[1] > count && fires[1] <= FIRES) {
    uint64_t phase = (fire_bus[1][fires[1] - 1] - first + 2000000000ULL) % 1000000u;
    CHECK(phase < 300 || phase > 1000000u - 300);
  }

  /* Once, in the past: straight away. In the future: once. */
  once_count = 0;
  true_ns = (uint64_t)(now_ms - 1) * 1000000u + 950000u;
  uint64_t past = sb_time_ns(b) - 1000u;
  CHECK(sb_timer_at(b, past, once, &once_count) >= 0);
  run(1);
  CHECK(once_count == 1 && once_time == past && once_arg == &once_count);
  true_ns = (uint64_t)(now_ms - 1) * 1000000u + 950000u;
  CHECK(sb_timer_at(b, sb_time_ns(b) + 250000000ULL, once, NULL) >= 0);   /* beyond one alarm period */
  run(240);
  CHECK(once_count == 1);
  run(20);
  CHECK(once_count == 2);

  /* All in use. */
  for (int i = 0; i < SB_MAX_TIMERS; i++) sb_timer_cancel(mgr, i);
  run(2);
  int ids = 0;
  while (sb_timer_at(mgr, sb_time_ns(mgr) + 1000000000ULL, once, NULL) >= 0) ids++;
  CHECK(ids == SB_MAX_TIMERS);

  /* No alarm in the port. */
  sb_node_t *plain = add_node(1, 0xC);
  CHECK(sb_timer_at(plain, 0, once, NULL) == -1);
  stamp_jitter_ns = 0;
}

static void test_bitrate(void)
{
  printf("Finding the bus's bit rate\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  sb_node_t *a = add_node(2, 0xAAAA);
  with_bitrate(mgr);
  with_bitrate(a);
  CHECK(sb_bitrate_find(SB_NOMINAL_BITRATE, SB_DATA_BITRATE) == 0);
  CHECK(sb_bitrate_find(500000, 4000000) == -1);
  CHECK(!sb_set_bitrate(mgr, SB_BITRATE_COUNT));

  /* The manager at entry 3; a new module starts at 0 and listens its way up. */
  CHECK(sb_set_bitrate(mgr, 3));
  mgr->auto_start = true;
  sb_start(mgr, 1);
  sb_time_producer(mgr, true);
  CHECK(sb_bitrate(mgr) == 3 && sims[0].rate == 3 && sims[0].mode == SB_CAN_NORMAL);
  a->auto_start = true;
  sb_start(a, 5);
  CHECK(sb_bitrate(a) == -1 && a->state == SB_STATE_BOOTUP && sims[1].mode == SB_CAN_LISTEN);
  int ms = run_until_rate(a, 3, 4 * SB_BITRATE_LISTEN_MS);
  printf("  new module: found in %d ms\n", ms);
  CHECK(ms >= 3 * SB_BITRATE_LISTEN_MS);
  CHECK(sims[1].mode == SB_CAN_NORMAL);
  CHECK(a->stored.bitrate == 3 && sims[1].has_flash);
  run(300);
  CHECK(sb_remote_state(mgr, 5) == SB_STATE_OPERATIONAL);

  /* Power cycled: it starts at the rate it found last. */
  a = power_cycle(1);
  a->auto_start = true;
  sb_start(a, 5);
  ms = run_until_rate(a, 3, SB_BITRATE_LISTEN_MS);
  printf("  power cycled: found in %d ms\n", ms);
  CHECK(ms >= 0);

  /* The manager restarts at another rate: errors, then a new search. */
  mgr = power_cycle(0);
  CHECK(sb_set_bitrate(mgr, 1));
  mgr->auto_start = true;
  sb_start(mgr, 1);
  sb_time_producer(mgr, true);
  CHECK(mgr->rate.changed);
  ms = run_until_rate(a, 1, SB_BITRATE_LOST_MS + SB_BITRATE_COUNT * SB_BITRATE_LISTEN_MS + 100);
  printf("  manager changed rate: found in %d ms\n", ms);
  CHECK(ms > SB_BITRATE_LOST_MS);
  run(300);
  CHECK(sb_remote_state(mgr, 5) == SB_STATE_OPERATIONAL);
  CHECK(sims[0].bad_sends == 0 && sims[1].bad_sends == 0);

  /* The manager leaves: the bus goes quiet, without errors, and the module stays. */
  sims[0].on_bus = false;
  run(2 * SB_BITRATE_LOST_MS);
  CHECK(sb_bitrate(a) == 1 && a->state == SB_STATE_OPERATIONAL);

  /* A module alone on the bus joins at its last rate after one quiet round. */
  a = power_cycle(1);
  a->auto_start = true;
  sb_start(a, 5);
  ms = run_until_rate(a, 1, SB_BITRATE_COUNT * SB_BITRATE_LISTEN_MS + 600);
  printf("  alone on the bus: joined in %d ms\n", ms);
  CHECK(ms >= (SB_BITRATE_COUNT - 1) * SB_BITRATE_LISTEN_MS);
  CHECK(a->state == SB_STATE_OPERATIONAL);
  CHECK(sims[1].bad_sends == 0);

  /* Finding modules by board ID waits for new modules that are still searching. */
  reset_sim();
  mgr = add_node(1, 0x1111);
  sb_node_t *b = add_node(2, 0xBBBB);
  with_bitrate(mgr);
  with_bitrate(b);
  sb_set_bitrate(mgr, 2);
  mgr->auto_start = true;
  sb_start(mgr, 1);
  sb_time_producer(mgr, true);
  sb_start(b, 0);
  sb_bus_module_t modules[1] = { { .board_id = 0xBBBB } };
  uint32_t start = now_ms;
  CHECK(sb_bus_find(mgr, modules, 1) == 1);
  printf("  finding a module still searching: %u ms\n", (unsigned)(now_ms - start));
  CHECK(b->node_id == modules[0].node_id && sb_bitrate(b) == 2);
  run(50);
  CHECK(b->state == SB_STATE_OPERATIONAL);
}

/* Bus time steps each node saw, by sim. */
static int64_t last_step[MAX_NODES];
static int step_count[MAX_NODES];
static void on_step(sb_node_t *n, int64_t step)
{
  for (int i = 0; i < sim_count; i++) {
    if (&sims[i].node == n) {
      last_step[i] = step;
      step_count[i]++;
    }
  }
}

static void test_time_election(void)
{
  printf("Electing the time producer\n");
  reset_sim();
  srand(2);
  stamp_jitter_ns = 0;
  now_ms = 9000;
  memset(step_count, 0, sizeof(step_count));
  sb_node_t *mgr = add_clock(0x1111, 0, 0x2000);
  sb_node_t *tnode = add_clock(0x2222, 3, 0x7000000);
  sb_node_t *f = add_clock(0x3333, 30, 0x40000000);
  for (int i = 0; i < 3; i++) {
    sims[i].node.on_time_step = on_step;
  }
  sb_start(mgr, 1);
  sb_start(tnode, 2);
  sb_start(f, 3);
  sb_time_source(mgr, SB_TIME_PRIORITY_MANAGER, SB_CLOCK_CRYSTAL, 2000);
  sb_time_source(tnode, 10, SB_CLOCK_TCXO, 50);
  CHECK(sb_time_quality(tnode) < sb_time_quality(mgr));

  /* Both start together: after listening, the better one produces. */
  run(SB_TIME_ELECT_SYNCS * 100 + 20);
  CHECK(sb_time_producing(tnode) && !sb_time_producing(mgr));
  run(300);
  CHECK(sb_time_producing(tnode) && !sb_time_producing(mgr));
  CHECK(sb_time_synced(f) && sb_time_synced(mgr));
  const sb_frame_t *t = sent(SB_COB_BUS_TIME, -1);
  CHECK(t != NULL && (sb_get32_test(&t->data[8]) | ((uint64_t)sb_get32_test(&t->data[12]) << 32)) == sb_time_quality(tnode));
  run(3000);
  int64_t apart = time_apart(tnode, f);
  CHECK(apart > -100 && apart < 100);

  /* The time node goes: the manager takes over, and bus time carries on. */
  uint32_t steps = f->time.steps;
  sims[1].on_bus = false;
  uint32_t gone = now_ms;
  while (!sb_time_producing(mgr) && now_ms - gone < 1000) {
    step();
  }
  printf("  producer gone: the next took over after %u ms\n", (unsigned)(now_ms - gone));
  CHECK(sb_time_producing(mgr));
  run(2000);
  CHECK(f->time.steps == steps && sb_time_synced(f));
  apart = time_apart(mgr, f);
  CHECK(apart > -100 && apart < 100);

  /* The time node comes back (restarted): it follows the manager for a
   * while, then takes over without a jump. */
  tnode = power_cycle(1);
  tnode->on_time_step = on_step;
  sims[1].on_bus = true;
  sb_start(tnode, 2);
  sb_time_source(tnode, 10, SB_CLOCK_TCXO, 50);
  run(1000);
  CHECK(sb_time_producing(mgr) && !sb_time_producing(tnode) && sb_time_synced(tnode));
  uint32_t back = now_ms - 1000;
  int mgr_steps = step_count[0];
  while (!sb_time_producing(tnode) && now_ms - back < 4000) {
    step();
  }
  printf("  better clock back: took over after %u ms\n", (unsigned)(now_ms - back));
  CHECK(sb_time_producing(tnode) && now_ms - back >= SB_TIME_TAKEOVER_MS);
  run(200);
  CHECK(!sb_time_producing(mgr));
  CHECK(f->time.steps == steps);
  CHECK(step_count[0] == mgr_steps);   /* the old producer follows on without a step */
  run(2000);
  apart = time_apart(tnode, f);
  CHECK(apart > -100 && apart < 100);

  /* The producer sets the time: everyone steps with it and is told. */
  int fcount = step_count[2], mcount = step_count[0];
  true_ns = (uint64_t)(now_ms - 1) * 1000000u + 950000u;
  uint64_t was = sb_time_ns(tnode);
  CHECK(!sb_time_set(mgr, was));   /* only the producer */
  CHECK(sb_time_set(tnode, was + 5000000000ULL));
  CHECK(last_step[1] > 4999000000LL && last_step[1] < 5001000000LL);
  run(250);
  CHECK(step_count[2] == fcount + 1 && step_count[0] == mcount + 1);
  CHECK(last_step[2] > 4999000000LL && last_step[2] < 5001000000LL);
  apart = time_apart(tnode, f);
  CHECK(apart > -1000 && apart < 1000);

  /* A small set (100 us) is a step too, not slewed in. */
  true_ns = (uint64_t)(now_ms - 1) * 1000000u + 950000u;
  CHECK(sb_time_set(tnode, sb_time_ns(tnode) + 100000));
  run(250);
  CHECK(step_count[2] == fcount + 2);
  CHECK(last_step[2] > 99000 && last_step[2] < 101000);
  apart = time_apart(tnode, f);
  CHECK(apart > -1000 && apart < 1000);
  run(2000);
  apart = time_apart(tnode, f);
  CHECK(apart > -100 && apart < 100);

  /* Two equal sources: the lower serial number produces. */
  sb_time_source(mgr, 10, SB_CLOCK_TCXO, 50);   /* now as good as the time node; 0x1111 < 0x2222 */
  run(300);
  CHECK(sb_time_producing(tnode) && !sb_time_producing(mgr));   /* waits before taking over */
  run(SB_TIME_TAKEOVER_MS);
  CHECK(sb_time_producing(mgr) && !sb_time_producing(tnode));
  CHECK(f->time.steps == steps + 2);

  /* A producer that never followed anyone hands over: its time was the bus
   * time, so it follows on without a step. */
  reset_sim();
  memset(step_count, 0, sizeof(step_count));
  mgr = add_clock(0x1111, 0, 0x2000);
  mgr->on_time_step = on_step;
  sb_start(mgr, 1);
  sb_time_source(mgr, SB_TIME_PRIORITY_MANAGER, SB_CLOCK_CRYSTAL, 2000);
  run(1000);
  CHECK(sb_time_producing(mgr));
  tnode = add_clock(0x2222, 3, 0x7000000);
  sb_start(tnode, 2);
  sb_time_source(tnode, 10, SB_CLOCK_TCXO, 50);
  run(SB_TIME_TAKEOVER_MS + 1000);
  CHECK(sb_time_producing(tnode) && !sb_time_producing(mgr) && sb_time_synced(mgr));
  CHECK(step_count[0] == 0);
}

int main(void)
{
  test_basic();
  test_usdo();
  test_pdo_link();
  test_claim();
  test_find();
  test_usdo_sizes();
  test_usdo_other_client();
  test_pdo_settings();
  test_collision();
  test_bus_time();
  test_timers();
  test_time_election();
  test_bitrate();
  test_bitrate_change();
  printf("%d checks, %d failed\n", checks, failures);
  return failures ? 1 : 0;
}
