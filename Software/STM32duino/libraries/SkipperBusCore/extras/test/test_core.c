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

static void test_lss(void)
{
  printf("LSS fastscan and node ID assignment\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  add_node(0x10, 0x1234ABCD);
  add_node(0x10, 0x1234ABCE);   /* same product, serial one apart */
  add_node(0x20, 0x00000001);
  sb_start(mgr, 1);
  for (int i = 1; i < 4; i++) {
    sb_start(&sims[i].node, 0);
    CHECK(sims[i].node.state == SB_STATE_UNCONFIGURED);
  }
  run(5);

  /* Fastscan finds each unconfigured node once. */
  uint32_t id[4];
  int found = 0;
  uint32_t serials = 0;
  while (sb_lss_fastscan(mgr, id)) {
    found++;
    serials ^= id[3];
    CHECK(id[0] == SB_VENDOR_ID_DEFAULT && id[2] == 0x00010000);
  }
  CHECK(found == 3);
  CHECK(serials == (0x1234ABCDu ^ 0x1234ABCEu ^ 1u));
  sb_lss_switch_global(mgr, false);

  /* Declared: 0x1234ABCE then 0x00000001. 0x1234ABCD isn't declared. */
  sb_bus_module_t modules[3] = { { .board_id = 0x1234ABCE }, { .board_id = 0x00000001 }, { .board_id = 0x5555 } };
  uint32_t start = now_ms;
  long frames = bus_total;
  int online = sb_bus_assign(mgr, modules, 3);
  printf("  first assignment: %u ms, %ld frames\n", now_ms - start, bus_total - frames);
  CHECK(online == 2);
  CHECK(modules[0].found && modules[0].node_id == 2 && modules[0].identity[1] == 0x10);
  CHECK(modules[1].found && modules[1].node_id == 3);
  CHECK(!modules[2].found);
  CHECK(sims[2].node.node_id == 2 && sims[3].node.node_id == 3);
  CHECK(sims[1].node.node_id == SB_UNCONFIGURED && sims[1].node.state == SB_STATE_UNCONFIGURED);
  run(5);
  CHECK(sims[2].node.state == SB_STATE_OPERATIONAL && sims[3].node.state == SB_STATE_OPERATIONAL);
  CHECK(sims[2].node.stored.node_id == 2 && sims[3].node.stored.node_id == 3);

  /* Power cycle everything: the modules come back with their stored IDs and
   * the manager takes the fast path. */
  for (int i = 1; i < 4; i++) {
    power_cycle(i);
    sb_start(&sims[i].node, 0);
  }
  CHECK(sims[2].node.node_id == 2 && sims[3].node.node_id == 3 && sims[1].node.node_id == SB_UNCONFIGURED);
  run(5);
  start = now_ms;
  frames = bus_total;
  int saves = sims[2].saves;
  online = sb_bus_assign(mgr, modules, 2);
  printf("  after power cycle: %u ms, %ld frames\n", now_ms - start, bus_total - frames);
  CHECK(online == 2);
  CHECK(sims[2].saves == saves);   /* nothing rewritten */
  CHECK(now_ms - start < 400);

  /* A declared module missing: one fastscan pass over the unconfigured
   * node, nothing stored. */
  start = now_ms;
  online = sb_bus_assign(mgr, modules, 3);
  printf("  with a module missing: %u ms\n", now_ms - start);
  CHECK(online == 2 && sims[2].saves == saves && sims[1].saves == 0);

  /* Reorder the declaration: IDs follow. */
  sb_bus_module_t swapped[2] = { { .board_id = 0x00000001 }, { .board_id = 0x1234ABCE } };
  online = sb_bus_assign(mgr, swapped, 2);
  CHECK(online == 2);
  CHECK(sims[3].node.node_id == 2 && sims[2].node.node_id == 3);
  run(5);
  CHECK(sims[3].node.state == SB_STATE_OPERATIONAL);

  /* A module that was configured but is no longer declared ends up
   * unconfigured, stored that way. */
  sb_bus_module_t one[1] = { { .board_id = 0x1234ABCE } };
  online = sb_bus_assign(mgr, one, 1);
  CHECK(online == 1 && sims[2].node.node_id == 2);
  CHECK(sims[3].node.node_id == SB_UNCONFIGURED && sims[3].node.stored.node_id == SB_UNCONFIGURED);

  /* A reboot of a module shows up as a boot-up. */
  bootup_events = 0;
  mgr->on_remote_state = on_remote;
  power_cycle(2);
  sb_start(&sims[2].node, 0);
  run(5);
  CHECK(bootup_events == 1 && sims[2].node.node_id == 2);
}

static void test_id_conflict(void)
{
  printf("Node with the manager's ID\n");
  reset_sim();
  sb_node_t *mgr = add_node(1, 0x1111);
  sb_node_t *a = add_node(2, 0xAB);
  sb_start(mgr, 1);
  /* Store ID 1 in the module, as if a previous manager had done it. */
  a->stored.node_id = 1;
  sb_store_write(a);
  a = power_cycle(1);
  sb_start(a, 0);
  CHECK(a->node_id == 1);
  run(5);
  sb_bus_module_t modules[1] = { { .board_id = 0xAB } };
  CHECK(sb_bus_assign(mgr, modules, 1) == 1);
  CHECK(sims[1].node.node_id == 2);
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
  CHECK(t != NULL && t->length == 8);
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

int main(void)
{
  test_basic();
  test_usdo();
  test_pdo_link();
  test_lss();
  test_id_conflict();
  test_usdo_sizes();
  test_usdo_other_client();
  test_pdo_settings();
  test_collision();
  test_bus_time();
  test_timers();
  printf("%d checks, %d failed\n", checks, failures);
  return failures ? 1 : 0;
}
