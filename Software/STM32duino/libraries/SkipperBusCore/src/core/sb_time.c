/*
 * Skipper bus core: bus time.
 *
 * The producer (the manager) sends SYNC (080h, no data) every 1006h and
 * notes when each one left the controller. Straight after, it sends its
 * time of that moment on 480h + its node ID:
 *
 *   0-3  bus time in us (1013h)
 *   4-5  ns past that us (0-999)
 *
 * Every other node notes when the SYNC arrived on its own clock. When the
 * time follows, it compares the two and steers its bus clock: a step the
 * first time, or when it is more than 1 ms out, then small rate changes
 * (proportional and integral) that pull it in and keep it there.
 *
 * Bus time is local ticks mapped through a reference point and a rate:
 *   bus ns = ref_bus + (local - ref_local) * rate
 * with rate in ns per tick << 32. The reference moves up every half second
 * so the difference stays small.
 */
#include "sb_internal.h"

#define FOLLOW_MAX_MS 50u                 /* time must follow its SYNC within this */
#define STEP_NS       1000000LL           /* further out than this: step */
#define FREQ_LIMIT    (1LL << 26)         /* rate change limit, about 1.6 % */

static uint32_t raw_ticks(sb_node_t *n)
{
  return n->port.ticks ? n->port.ticks(n->port.context) : sb_now(n);
}

static uint32_t ticks_hz(sb_node_t *n)
{
  return n->port.ticks && n->port.ticks_hz ? n->port.ticks_hz : 1000u;
}

static int64_t clamp(int64_t v)
{
  return v > FREQ_LIMIT ? FREQ_LIMIT : v < -FREQ_LIMIT ? -FREQ_LIMIT : v;
}

/* nominal * (1 + change / 2^32), without overflow for any tick rate */
static void set_rate(sb_node_t *n, int64_t change)
{
  n->time.rate = (uint64_t)((int64_t)n->time.rate_nominal + (int64_t)(n->time.rate_nominal >> 20) * change / 4096);
}

/* ticks below 2^31 */
static uint64_t scale(uint64_t ticks, uint64_t rate)
{
  return ticks * (rate >> 32) + ((ticks * (rate & 0xFFFFFFFFUL)) >> 32);
}

/* Local ticks now, extended to 64 bits. Under the lock. */
static uint64_t local_now(sb_node_t *n)
{
  uint32_t t = raw_ticks(n);
  uint32_t hz = ticks_hz(n);
  if (n->time.hz != hz) {
    /* First use, or the clock changed: start counting again. */
    n->time.hz = hz;
    n->time.rate_nominal = (1000000000ULL << 32) / hz;
    n->time.freq = 0;
    set_rate(n, 0);
    n->time.low = t;
    n->time.local = t;
    n->time.ref_local = t;
    n->time.ref_bus = 0;
    n->time.synced = false;
    n->time.have_previous = false;
  }
  n->time.local += (uint32_t)(t - n->time.low);
  n->time.low = t;
  return n->time.local;
}

/* A stamp from the last few seconds, extended. */
static uint64_t local_at(sb_node_t *n, uint32_t stamp)
{
  uint64_t now = local_now(n);
  return now - (uint64_t)(int64_t)(int32_t)(n->time.low - stamp);
}

static uint64_t bus_at(sb_node_t *n, uint64_t local)
{
  if (local >= n->time.ref_local) {
    return n->time.ref_bus + scale(local - n->time.ref_local, n->time.rate);
  }
  return n->time.ref_bus - scale(n->time.ref_local - local, n->time.rate);
}

void sb_time_init(sb_node_t *n)
{
  n->time.period_us = SB_SYNC_PERIOD_US;
  n->time.cob = SB_COB_BUS_TIME;
  n->time.rx_offset_ns = SB_TIME_RX_OFFSET_NS;
}

/* ---- Producer -------------------------------------------------------------- */

void sb_time_producer(sb_node_t *n, bool on)
{
  sb_lock(n);
  n->time.producer = on;
  n->time.rx_pending = 0;
  n->time.tx_pending = 0;
  n->time.sync_last = sb_now(n) - n->time.period_us / 1000u;   /* first SYNC now */
  sb_unlock(n);
}

void sb_transmitted(sb_node_t *n, uint32_t stamp)
{
  n->time.tx_stamp = stamp;
  n->time.tx_pending = 1;
}

void sb_time_poll(sb_node_t *n)
{
  sb_lock(n);
  uint64_t local = local_now(n);
  if (local - n->time.ref_local >= n->time.hz / 2) {
    n->time.ref_bus = bus_at(n, local);
    n->time.ref_local = local;
  }
  sb_unlock(n);

  if (!n->time.producer || n->state == SB_STATE_STOPPED || n->sniffer) {
    return;
  }
  uint32_t now = sb_now(n);
  uint32_t period = n->time.period_us / 1000u;
  if (period && now - n->time.sync_last >= period) {
    sb_frame_t f;
    sb_frame_init(&f, SB_COB_SYNC, 0);
    f.flags = SB_FRAME_STAMP;
    if (sb_queue(n, &f)) {
      n->time.sync_last = now - n->time.sync_last >= 2u * period ? now : n->time.sync_last + period;
    }
  }
  if (n->time.tx_pending) {
    sb_lock(n);
    uint64_t bus = bus_at(n, local_at(n, n->time.tx_stamp));
    n->time.tx_pending = 0;
    sb_unlock(n);
    sb_frame_t f;
    sb_frame_init(&f, n->time.cob, 6);
    sb_put32(&f.data[0], (uint32_t)(bus / 1000u));
    sb_put16(&f.data[4], (uint16_t)(bus % 1000u));
    sb_queue(n, &f);
  }
}

/* ---- Consumer -------------------------------------------------------------- */

void sb_time_sync_receive(sb_node_t *n, const sb_frame_t *f)
{
  /* Without a stamp from the interrupt the time is not good enough. */
  n->time.rx_pending = !n->time.producer && (f->flags & SB_FRAME_STAMP);
  n->time.rx_stamp = f->stamp;
  n->time.rx_ms = sb_now(n);
}

static void steer(sb_node_t *n, uint64_t local, uint64_t bus, int64_t error)
{
  if (!n->time.synced || error > STEP_NS || error < -STEP_NS) {
    uint64_t span = local - n->time.previous_local;
    if (n->time.have_previous && span > 0 && span < 2u * n->time.hz) {
      /* Two SYNCs apart: how fast our clock runs against the bus. */
      int64_t nominal = (int64_t)scale(span, n->time.rate_nominal);
      int64_t actual = (int64_t)(bus - n->time.previous_bus);
      if (nominal > 0) {
        n->time.freq = clamp((actual - nominal) * 4294967296LL / nominal);
      }
    }
    set_rate(n, n->time.freq);
    n->time.ref_local = local;
    n->time.ref_bus = bus;
    n->time.steps++;
  } else {
    int64_t span = (int64_t)(bus - n->time.previous_bus);
    if (span < 1000000LL || span > 2000000000LL) {
      span = (int64_t)n->time.period_us * 1000;
      if (span < 1000000LL) span = 1000000LL;
    }
    int64_t e = error * 4294967296LL / span;    /* error per ns, 2^-32 */
    n->time.freq = clamp(n->time.freq + e * 3 / 10);
    /* Carry on from where we were, at the new rate. */
    n->time.ref_bus = bus_at(n, local);
    n->time.ref_local = local;
    set_rate(n, clamp(n->time.freq + e * 7 / 10));
  }
  n->time.synced = true;
  n->time.have_previous = true;
  n->time.previous_local = local;
  n->time.previous_bus = bus;
  n->time.error_ns = error > INT32_MAX ? INT32_MAX : error < INT32_MIN ? INT32_MIN : (int32_t)error;
  n->time.last_ms = sb_now(n);
}

void sb_time_receive(sb_node_t *n, const sb_frame_t *f)
{
  if (n->time.producer || !n->time.rx_pending || f->length < 4) {
    return;
  }
  n->time.rx_pending = 0;
  if (sb_now(n) - n->time.rx_ms > FOLLOW_MAX_MS) {
    return;
  }
  uint32_t us = sb_get32(&f->data[0]);
  uint32_t ns = f->length >= 6 ? sb_get16(&f->data[4]) : 0;
  if (ns > 999) {
    ns = 0;
  }

  sb_lock(n);
  uint64_t local = local_at(n, n->time.rx_stamp);
  uint64_t predicted = bus_at(n, local);
  /* The message has the low 32 bits of the us; the rest comes from our clock. */
  uint64_t predicted_us = predicted / 1000u;
  int64_t off_us = (int32_t)(us - (uint32_t)predicted_us);
  uint64_t bus = (uint64_t)((int64_t)predicted_us + off_us) * 1000u + ns + (uint64_t)(int64_t)n->time.rx_offset_ns;
  steer(n, local, bus, (int64_t)(bus - predicted));
  sb_unlock(n);
}

/* ---- Reading ----------------------------------------------------------------- */

uint64_t sb_time_ns(sb_node_t *n)
{
  sb_lock(n);
  uint64_t bus = bus_at(n, local_now(n));
  sb_unlock(n);
  return bus;
}

uint32_t sb_time_micros(sb_node_t *n)
{
  return (uint32_t)(sb_time_ns(n) / 1000u);
}

uint64_t sb_time_at(sb_node_t *n, uint32_t stamp)
{
  sb_lock(n);
  uint64_t bus = bus_at(n, local_at(n, stamp));
  sb_unlock(n);
  return bus;
}

uint32_t sb_time_since_sync(sb_node_t *n)
{
  if (n->time.producer) {
    return 0;   /* we are the clock */
  }
  return n->time.synced ? sb_now(n) - n->time.last_ms : UINT32_MAX;
}

bool sb_time_synced(sb_node_t *n)
{
  uint32_t period = n->time.period_us / 1000u;
  return sb_time_since_sync(n) < 3u * (period ? period : 100u) + 100u;
}
