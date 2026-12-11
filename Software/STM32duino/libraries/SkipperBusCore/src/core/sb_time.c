/*
 * Skipper bus core: bus time, and timers at bus times.
 *
 * The producer (the manager) sends SYNC (080h, no data) every 1006h and
 * notes when each one left the controller. Straight after, it sends its
 * time of that moment on 480h + its node ID:
 *
 *   0-3  bus time in us, low 32 bits (1013h)
 *   4-5  ns past that us (0-999)
 *   6-7  bus time in us, bits 32-47 (so it never wraps between boards)
 *
 * Every other node notes when the SYNC arrived on its own clock. When the
 * time follows, it compares the two and steers its bus clock: a step the
 * first time, or when it is more than 1 ms out, then small rate changes
 * (proportional and integral) that pull it in and keep it there.
 *
 * Bus time is local ticks mapped through a reference point and a rate:
 *   bus ns = map.bus + (ticks - map.ticks) * map.rate
 * with rate in ns per tick << 32. The reference moves up every half second
 * so the difference stays small. There are two maps: the stack writes the
 * spare one and switches over, so the interrupts read a whole one.
 *
 * Timers: the port has an alarm, an interrupt when the ticks reach a given
 * value. Only that interrupt (sb_alarm) runs the timers: it calls the ones
 * that are due and sets the alarm for the next. Everything else asks for
 * it to run (alarm_now).
 */
#include "sb_internal.h"

#define FOLLOW_MAX_MS 50u                 /* time must follow its SYNC within this */
#define STEP_NS       1000000LL           /* further out than this: step */
#define FREQ_LIMIT    (1LL << 26)         /* rate change limit, about 1.6 % */
#define ALARM_AHEAD_NS 100000000ULL       /* alarm at least this often */

enum { TIMER_FREE, TIMER_CLAIMED, TIMER_REQUESTED, TIMER_ACTIVE, TIMER_CANCEL };

static SB_RAM_CODE uint32_t raw_ticks(sb_node_t *n)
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
static uint64_t rate_with(sb_node_t *n, int64_t change)
{
  return (uint64_t)((int64_t)n->time.rate_nominal + (int64_t)(n->time.rate_nominal >> 20) * change / 4096);
}

/* ticks below 2^31 */
static uint64_t scale(uint64_t ticks, uint64_t rate)
{
  return ticks * (rate >> 32) + ((ticks * (rate & 0xFFFFFFFFUL)) >> 32);
}

/* Bus ns at a tick count within a few seconds of the map. */
static uint64_t bus_at(sb_node_t *n, uint32_t ticks)
{
  uint8_t c = n->time.current;
  int32_t d = (int32_t)(ticks - n->time.map[c].ticks);
  uint64_t bus = n->time.map[c].bus;
  return d >= 0 ? bus + scale((uint32_t)d, n->time.map[c].rate) : bus - scale((uint32_t)-d, n->time.map[c].rate);
}

/* Tick count at a bus time up to a second after now (ticks, bus). */
static uint32_t ticks_at(sb_node_t *n, uint32_t ticks, uint64_t now, uint64_t bus)
{
  uint64_t a = bus > now ? bus - now : 0;
  if (a > 1000000000ULL) {
    a = 1000000000ULL;
  }
  /* Rounded up so the alarm is never early. */
  uint64_t rate = n->time.map[n->time.current].rate;
  return ticks + (uint32_t)(((a << 32) + rate - 1u) / rate);
}

/* Switch to a new map. From sb_process() only. */
static void publish(sb_node_t *n, uint32_t ticks, uint64_t bus, uint64_t rate)
{
  uint8_t spare = (uint8_t)(n->time.current ^ 1u);
  n->time.map[spare].ticks = ticks;
  n->time.map[spare].bus = bus;
  n->time.map[spare].rate = rate;
  n->time.current = spare;
}

static void alarm_now(sb_node_t *n)
{
  if (n->alarm_running && n->port.alarm_now) {
    n->port.alarm_now(n->port.context);
  }
}

static void start_clock(sb_node_t *n)
{
  n->time.hz = ticks_hz(n);
  n->time.rate_nominal = (1000000000ULL << 32) / n->time.hz;
  n->time.freq = 0;
  n->time.synced = false;
  n->time.have_previous = false;
  publish(n, raw_ticks(n), 0, n->time.rate_nominal);
}

void sb_time_init(sb_node_t *n)
{
  n->time.period_us = SB_SYNC_PERIOD_US;
  n->time.cob = SB_COB_BUS_TIME;
  n->time.rx_offset_ns = SB_TIME_RX_OFFSET_NS;
  start_clock(n);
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
  if (n->time.hz != ticks_hz(n)) {
    start_clock(n);   /* the clock changed (or the port started it) */
    alarm_now(n);
  }
  uint32_t t = raw_ticks(n);
  uint8_t c = n->time.current;
  if (t - n->time.map[c].ticks >= n->time.hz / 2) {
    publish(n, t, bus_at(n, t), n->time.map[c].rate);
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
    uint64_t bus = bus_at(n, n->time.tx_stamp);
    n->time.tx_pending = 0;
    sb_frame_t f;
    uint64_t us = bus / 1000u;
    sb_frame_init(&f, n->time.cob, 8);
    sb_put32(&f.data[0], (uint32_t)us);
    sb_put16(&f.data[4], (uint16_t)(bus % 1000u));
    sb_put16(&f.data[6], (uint16_t)(us >> 32));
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

static void steer(sb_node_t *n, uint32_t ticks, uint64_t bus, uint64_t predicted)
{
  int64_t error = (int64_t)(bus - predicted);
  if (!n->time.synced || error > STEP_NS || error < -STEP_NS) {
    uint32_t span = ticks - n->time.previous_ticks;
    if (n->time.have_previous && span > 0 && span < 2u * n->time.hz) {
      /* Two SYNCs apart: how fast our clock runs against the bus. */
      int64_t nominal = (int64_t)scale(span, n->time.rate_nominal);
      int64_t actual = (int64_t)(bus - n->time.previous_bus);
      if (nominal > 0) {
        n->time.freq = clamp((actual - nominal) * 4294967296LL / nominal);
      }
    }
    publish(n, ticks, bus, rate_with(n, n->time.freq));
    n->time.steps++;
    n->time_stepped = true;
  } else {
    int64_t span = (int64_t)(bus - n->time.previous_bus);
    if (span < 1000000LL || span > 2000000000LL) {
      span = (int64_t)n->time.period_us * 1000;
      if (span < 1000000LL) span = 1000000LL;
    }
    int64_t e = error * 4294967296LL / span;    /* error per ns, 2^-32 */
    n->time.freq = clamp(n->time.freq + e * 3 / 10);
    /* Carry on from where we were, at the new rate. */
    publish(n, ticks, predicted, rate_with(n, clamp(n->time.freq + e * 7 / 10)));
  }
  n->time.synced = true;
  n->time.have_previous = true;
  n->time.previous_ticks = ticks;
  n->time.previous_bus = bus;
  n->time.error_ns = error > INT32_MAX ? INT32_MAX : error < INT32_MIN ? INT32_MIN : (int32_t)error;
  n->time.last_ms = sb_now(n);
  alarm_now(n);   /* the timers move with the new map */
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
  uint32_t ticks = n->time.rx_stamp;
  uint64_t predicted = bus_at(n, ticks);
  uint64_t full_us;
  if (f->length >= 8) {
    full_us = ((uint64_t)sb_get16(&f->data[6]) << 32) | us;
  } else {
    /* Only the low 32 bits of the us: the rest from our own clock. */
    uint64_t predicted_us = predicted / 1000u;
    full_us = (uint64_t)((int64_t)predicted_us + (int32_t)(us - (uint32_t)predicted_us));
  }
  uint64_t bus = full_us * 1000u + ns + (uint64_t)(int64_t)n->time.rx_offset_ns;
  steer(n, ticks, bus, predicted);
  sb_unlock(n);
}

/* ---- Reading ----------------------------------------------------------------- */

uint64_t sb_time_ns(sb_node_t *n)
{
  sb_lock(n);
  uint64_t bus = bus_at(n, raw_ticks(n));
  sb_unlock(n);
  return bus;
}

uint64_t sb_time_micros(sb_node_t *n)
{
  return sb_time_ns(n) / 1000u;
}

uint64_t sb_time_stamp_ns(sb_node_t *n, uint32_t stamp)
{
  sb_lock(n);
  uint64_t bus = bus_at(n, stamp);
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

/* ---- Timers ------------------------------------------------------------------- */

static int add_timer(sb_node_t *n, uint64_t first, uint64_t period, sb_timer_fn callback, void *arg)
{
  if (n->port.alarm == NULL || n->port.alarm_now == NULL || callback == NULL) {
    return -1;
  }
  for (int i = 0; i < SB_MAX_TIMERS; i++) {
    uint8_t free_state = TIMER_FREE;
    /* The alarm interrupt can add timers too (from a callback). */
    if (__atomic_compare_exchange_n(&n->timers[i].state, &free_state, TIMER_CLAIMED, false, __ATOMIC_SEQ_CST,
                                    __ATOMIC_SEQ_CST)) {
      n->timers[i].next = first;
      n->timers[i].period = period;
      n->timers[i].started = false;
      n->timers[i].callback = callback;
      n->timers[i].arg = arg;
      __atomic_store_n(&n->timers[i].state, TIMER_REQUESTED, __ATOMIC_SEQ_CST);
      n->alarm_running = true;
      n->port.alarm_now(n->port.context);
      return i;
    }
  }
  return -1;
}

int sb_timer_at(sb_node_t *n, uint64_t bus_ns, sb_timer_fn callback, void *arg)
{
  return add_timer(n, bus_ns, 0, callback, arg);
}

int sb_timer_every(sb_node_t *n, uint64_t period_ns, uint64_t first_ns, sb_timer_fn callback, void *arg)
{
  if (period_ns == 0) {
    return -1;
  }
  return add_timer(n, first_ns, period_ns, callback, arg);
}

void sb_timer_cancel(sb_node_t *n, int timer)
{
  if (timer < 0 || timer >= SB_MAX_TIMERS) {
    return;
  }
  uint8_t state = n->timers[timer].state;
  if (state == TIMER_REQUESTED || state == TIMER_ACTIVE) {
    n->timers[timer].state = TIMER_CANCEL;
    alarm_now(n);
  }
}

/* The next time of a repeating timer after now, in step with its first. */
static uint64_t after(uint64_t next, uint64_t period, uint64_t now)
{
  if (next <= now) {
    return next + ((now - next) / period + 1u) * period;
  }
  return next;
}

SB_RAM_CODE void sb_alarm(sb_node_t *n)
{
  uint32_t ticks = raw_ticks(n);
  uint64_t now = bus_at(n, ticks);
  uint64_t soonest = now + ALARM_AHEAD_NS;
  bool stepped = n->time_stepped;
  n->time_stepped = false;

  for (int i = 0; i < SB_MAX_TIMERS; i++) {
    switch (n->timers[i].state) {
    case TIMER_CANCEL:
      n->timers[i].state = TIMER_FREE;
      break;
    case TIMER_REQUESTED:
      if (n->timers[i].period && n->timers[i].next <= now) {
        n->timers[i].next = after(n->timers[i].next, n->timers[i].period, now);
      }
      n->timers[i].state = TIMER_ACTIVE;
      break;
    default:
      break;
    }
  }

  for (int i = 0; i < SB_MAX_TIMERS; i++) {
    if (n->timers[i].state != TIMER_ACTIVE) {
      continue;
    }
    uint64_t period = n->timers[i].period;
    if (stepped && period && n->timers[i].started && n->timers[i].next > now + period) {
      /* Bus time went back (a new manager): keep the step, come back near. */
      n->timers[i].next -= ((n->timers[i].next - now - 1u) / period) * period;
    }
  }

  /* Run the timers due within the lead, earliest first, each after a
   * spin to its exact tick. */
  for (;;) {
    int due = -1;
    for (int i = 0; i < SB_MAX_TIMERS; i++) {
      if (n->timers[i].state == TIMER_ACTIVE && n->timers[i].next <= now + SB_TIMER_LEAD_NS &&
          (due < 0 || n->timers[i].next < n->timers[due].next)) {
        due = i;
      }
    }
    if (due < 0) {
      break;
    }
    uint64_t at = n->timers[due].next;
    sb_timer_fn callback = n->timers[due].callback;
    void *arg = n->timers[due].arg;
    n->timers[due].started = true;
    if (n->timers[due].period) {
      n->timers[due].next = after(at + n->timers[due].period, n->timers[due].period, now);
    } else {
      n->timers[due].state = TIMER_FREE;   /* the callback may take it again */
    }
    uint32_t target = ticks_at(n, ticks, now, at);
    while ((int32_t)(raw_ticks(n) - target) < 0) {
    }
    callback(at, arg);
  }

  for (int i = 0; i < SB_MAX_TIMERS; i++) {
    if (n->timers[i].state == TIMER_ACTIVE && n->timers[i].next < soonest) {
      soonest = n->timers[i].next;
    }
  }
  uint64_t wake = soonest > SB_TIMER_LEAD_NS ? soonest - SB_TIMER_LEAD_NS : 0;
  /* Measured again: the callbacks took time. */
  ticks = raw_ticks(n);
  now = bus_at(n, ticks);
  n->port.alarm(n->port.context, ticks_at(n, ticks, now, wake));
}
