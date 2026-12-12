/*
 * Skipper bus core: the Skipper bus protocol over CAN FD.
 *
 * Plain C99, no HAL and no Arduino: the same files build in the Arduino
 * library and in bare-metal module firmware. Everything hardware specific
 * goes through sb_port_t (send a frame, a millisecond clock, settings
 * storage). See port/sb_stm32h5.c for the STM32H5 FDCAN port.
 *
 * Usage, bare metal:
 *   sb_init(&node, &port);
 *   sb_set_identity(&node, vendor, product, revision, serial);
 *   sb_add_entry(&node, 0x2000, 1, SB_RW, &value, sizeof(value), NULL);
 *   sb_tpdo(&node, 1, &value, sizeof(value), 100);
 *   sb_start(&node, 0);              // 0: node ID from storage / LSS
 *   FDCAN interrupt:  sb_receive(&node, &frame);
 *   every 1 ms:       sb_process(&node);
 *
 * The message layouts are documented in SKIPPER_BUS.md.
 */
#ifndef SB_H
#define SB_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#if defined(__has_include)
#if __has_include("sb_config.h")
#include "sb_config.h"
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Sizes (define before including to change) ------------------------ */

#ifndef SB_MAX_ENTRIES
#define SB_MAX_ENTRIES 32      /* object dictionary entries added with sb_add_entry() */
#endif
#ifndef SB_MAX_PDO
#define SB_MAX_PDO 4           /* transmit and receive PDOs, each */
#endif
#ifndef SB_RX_QUEUE
#define SB_RX_QUEUE 32         /* received frames waiting for sb_process() */
#endif
#ifndef SB_TX_QUEUE
#define SB_TX_QUEUE 16         /* frames waiting for room in the controller */
#endif
#ifndef SB_MAX_TIMERS
#define SB_MAX_TIMERS 4        /* sb_timer_at() / sb_timer_every() at once */
#endif
#ifndef SB_HEARTBEAT_WATCH
#define SB_HEARTBEAT_WATCH 1   /* keep the state of every node on the bus */
#endif

/* ---- Skipper bus constants -------------------------------------------- */

#define SB_VENDOR_ID_DEFAULT    0x55534F4CUL  /* placeholder vendor ID */
#define SB_NOMINAL_BITRATE      100000UL      /* the default bit rates, sb_bitrates[0]: slow, */
#define SB_DATA_BITRATE         1000000UL     /* so a new bus works on long or rough wiring */
#define SB_BITRATE_COUNT        8             /* entries in sb_bitrates */
#define SB_BITRATE_LISTEN_MS    250           /* searching: time on each bit rate */
#define SB_BITRATE_LOST_MS      500           /* errors and no frame for this long: search again */
#define SB_BITRATE_SWITCH_MS    200           /* a requested bit rate: every node switches this long after the request */
#define SB_BITRATE_CONFIRM_MS   1000          /* the requester hears nothing at the new rate this long: goes back */
#define SB_HEARTBEAT_MS         100           /* heartbeat period (1017h default) */
#define SB_HEARTBEAT_TIMEOUT_MS 250           /* a node is lost after this long without one */
#define SB_USDO_TIMEOUT_MS      100           /* per request */
#define SB_LSS_TIMEOUT_MS       10            /* per LSS request */
#define SB_SYNC_PERIOD_US       100000UL      /* SYNC period of a time producer (1006h default) */
#define SB_MANAGER_ID           1             /* fixed: the manager; the others claim theirs */
#define SB_FIRST_CLAIM_ID       2             /* node IDs claimed: 2..127 */
#define SB_CLAIM_LISTEN_MS      250           /* listen this long (and up to 63 ms more) before claiming */
#define SB_HEARTBEAT_LENGTH     6             /* state, serial number (1018h:4), flags */
#define SB_HEARTBEAT_FIXED_ID   0x01          /* flags: the node ID is fixed, it can't move */
#define SB_TIME_LENGTH          17            /* bus time frame: time, producer quality, epoch */
#define SB_TIME_ELECT_SYNCS     3             /* a time producer is gone after this many SYNC periods */
#define SB_TIME_TAKEOVER_MS     2000          /* a better clock waits this long before taking over */

/* Time sources. A clock's quality is one number, lower is better:
 *   priority << 56 | class << 48 | accuracy << 32 | serial number
 * priority: set by the user; SB_TIME_PRIORITY_NEVER: never produces.
 * class: what the clock follows. accuracy: in 0.01 ppm. The serial number
 * settles ties. */
#define SB_TIME_PRIORITY_NEVER   255
#define SB_TIME_PRIORITY_MANAGER 128
#define SB_TIME_PRIORITY_DEFAULT 200   /* every Skipper board (Arduino library), unless set */
#define SB_CLOCK_LOCKED          0    /* locked to GPS, PPS or another reference */
#define SB_CLOCK_HOLDOVER        1    /* was locked, running free since */
#define SB_CLOCK_TCXO            2    /* temperature compensated or oven crystal */
#define SB_CLOCK_CRYSTAL         3
#define SB_CLOCK_RC              4    /* RC oscillator, or not known */
#define SB_UNCONFIGURED         0xFF
#define SB_ALL_NODES            0

/* CAN IDs (11-bit). The protocol uses base frames only, so every 29-bit ID
 * and the 11-bit block SB_COB_USER_FIRST..LAST are free for raw CAN. */
#define SB_COB_NMT          0x000
#define SB_COB_SYNC         0x080
#define SB_COB_EMCY         0x080   /* + node ID */
#define SB_COB_TIME         0x100
#define SB_COB_BUS_TIME     (0x480 + SB_MANAGER_ID)        /* bus time after each SYNC, from any producer */
#define SB_COB_TPDO(n)      (0x180 + 0x100 * ((n) - 1))   /* + node ID, n = 1..4 */
#define SB_COB_RPDO(n)      (0x200 + 0x100 * ((n) - 1))   /* + node ID, n = 1..4 */
#define SB_COB_USDO_SERVER  0x580   /* + server node ID: responses */
#define SB_COB_USDO_CLIENT  0x600   /* + client node ID: requests */
#define SB_COB_USER_FIRST   0x680
#define SB_COB_USER_LAST    0x6DF
#define SB_COB_BITRATE      0x6E0   /* move to another bit rate: [entry, delay ms (u16)] */
#define SB_COB_HEARTBEAT    0x700   /* + node ID */
#define SB_COB_LSS_RESPONSE 0x7E4
#define SB_COB_LSS_REQUEST  0x7E5
#define SB_COB_INVALID      0x80000000UL  /* bit 31 of a PDO COB-ID: PDO off */

/* NMT states, as sent in the heartbeat. */
#define SB_STATE_BOOTUP          0x00
#define SB_STATE_STOPPED         0x04
#define SB_STATE_OPERATIONAL     0x05
#define SB_STATE_PRE_OPERATIONAL 0x7F
#define SB_STATE_UNCONFIGURED    0xFE   /* no node ID yet: only LSS works */
#define SB_STATE_OFFLINE         0xFF   /* remote node: no heartbeat */

/* NMT commands. */
#define SB_NMT_START             0x01
#define SB_NMT_STOP              0x02
#define SB_NMT_PRE_OPERATIONAL   0x80
#define SB_NMT_RESET_NODE        0x81
#define SB_NMT_RESET_COMMUNICATION 0x82

/* Object dictionary access. */
#define SB_RO     0x01
#define SB_WO     0x02
#define SB_RW     0x03
#define SB_DOMAIN 0x04   /* variable length, up to the entry's size */

/* USDO abort codes (one byte). */
#define SB_ABORT_NONE            0x00
#define SB_ABORT_GENERAL         0x10   /* unknown error */
#define SB_ABORT_PROTOCOL        0x11   /* USDO protocol error */
#define SB_ABORT_TIMEOUT         0x12
#define SB_ABORT_COMMAND         0x13   /* unknown command */
#define SB_ABORT_COUNTER         0x14   /* wrong segment counter */
#define SB_ABORT_SIZE            0x15   /* wrong data size */
#define SB_ABORT_OUT_OF_MEMORY   0x16
#define SB_ABORT_DLC             0x1E   /* frame too short */
#define SB_ABORT_SESSION         0x21   /* session ID wrong or unknown */
#define SB_ABORT_WRITE_ONLY      0x31
#define SB_ABORT_READ_ONLY       0x32
#define SB_ABORT_NO_OBJECT       0x33
#define SB_ABORT_NO_SUBINDEX     0x34
#define SB_ABORT_HARDWARE        0x35
#define SB_ABORT_LENGTH          0x36   /* length does not match */
#define SB_ABORT_LENGTH_HIGH     0x37
#define SB_ABORT_LENGTH_LOW      0x38
#define SB_ABORT_VALUE           0x40   /* invalid value */
#define SB_ABORT_STORE           0x60   /* cannot be stored */
#define SB_ABORT_LOCAL           0x61
#define SB_ABORT_STATE           0x62   /* not in the present state */
#define SB_ABORT_BUSY            0x70

/* Data types, as sent in USDO frames. */
#define SB_TYPE_UNKNOWN          0x00
#define SB_TYPE_BOOLEAN          0x01
#define SB_TYPE_INTEGER8         0x02
#define SB_TYPE_INTEGER16        0x03
#define SB_TYPE_INTEGER32        0x04
#define SB_TYPE_UNSIGNED8        0x05
#define SB_TYPE_UNSIGNED16       0x06
#define SB_TYPE_UNSIGNED32       0x07
#define SB_TYPE_REAL32           0x08
#define SB_TYPE_VISIBLE_STRING   0x09
#define SB_TYPE_OCTET_STRING     0x0A
#define SB_TYPE_DOMAIN           0x0F
#define SB_TYPE_REAL64           0x11
#define SB_TYPE_INTEGER64        0x15
#define SB_TYPE_UNSIGNED64       0x1B

/* EMCY error codes. */
#define SB_EMCY_RESET            0x0000   /* no error left */
#define SB_EMCY_GENERIC          0x1000
#define SB_EMCY_CURRENT          0x2000
#define SB_EMCY_VOLTAGE          0x3000
#define SB_EMCY_TEMPERATURE      0x4000
#define SB_EMCY_HARDWARE         0x5000
#define SB_EMCY_SOFTWARE         0x6000
#define SB_EMCY_MONITORING       0x8000
#define SB_EMCY_RX_OVERFLOW      0x8110   /* received frames lost */
#define SB_EMCY_ERROR_PASSIVE    0x8120
#define SB_EMCY_HEARTBEAT        0x8130   /* a watched node stopped sending heartbeats */
#define SB_EMCY_BUS_OFF_RECOVERED 0x8140
#define SB_EMCY_ID_COLLISION     0x8150   /* another node sends heartbeats with our ID */
#define SB_EMCY_USDO_COLLISION   0x8160   /* another node uses our ID for USDO */
#define SB_EMCY_PDO_LENGTH       0x8210   /* RPDO shorter than expected, not used */
#define SB_EMCY_PDO_TOO_LONG     0x8220   /* RPDO longer than expected */
#define SB_EMCY_RPDO_TIMEOUT     0x8250
#define SB_EMCY_HEARTBEAT_NODE(id) (0x8F00 + (id))   /* heartbeat lost from node id */
#define SB_EMCY_DEVICE_SPECIFIC  0xFF00

/* Bus time: the delay from the producer's SYNC sent stamp to a receiver's
 * SYNC received stamp, in ns. Depends on the hardware; added to every
 * time a node receives. */
#ifndef SB_TIME_RX_OFFSET_NS
#define SB_TIME_RX_OFFSET_NS 0
#endif

/* Timers: the alarm interrupt is set this many ns early, and the rest is
 * a spin on the tick counter, so a callback starts on time instead of one
 * interrupt entry late. Make it more than the alarm interrupt's latency. */
#ifndef SB_TIMER_LEAD_NS
#define SB_TIMER_LEAD_NS 2000u
#endif

/* Put on the timer interrupt code (sb_alarm) to run it from RAM, where it
 * runs the same time every time. */
#ifndef SB_RAM_CODE
#define SB_RAM_CODE
#endif

/* PDO transmission types (1400h/1800h sub 2). Only event driven ones so far. */
#define SB_PDO_EVENT             0xFE
#define SB_PDO_EVENT_PROFILE     0xFF

/* ---- Types ------------------------------------------------------------- */

typedef struct {
  uint32_t id;
  uint8_t length;     /* 0..64; frames go out padded to the next CAN FD size */
  uint8_t extended;   /* 29-bit ID */
  uint8_t flags;      /* SB_FRAME_STAMP */
  uint8_t data[64];
  uint32_t stamp;     /* received: port ticks when it arrived (with SB_FRAME_STAMP) */
} sb_frame_t;

/* Received: stamp is valid. Sent: the port calls sb_transmitted() with the
 * ticks when this frame has left. */
#define SB_FRAME_STAMP 0x01

/* The bit rates a Skipper bus can run at. The manager picks one; every
 * other node finds it by listening on each in turn. */
typedef struct {
  uint32_t nominal;   /* arbitration phase, bit/s */
  uint32_t data;      /* data phase (bit rate switch), bit/s */
} sb_bitrate_t;

extern const sb_bitrate_t sb_bitrates[SB_BITRATE_COUNT];

/* Controller modes for port.bitrate. */
#define SB_CAN_NORMAL 0   /* take part in the bus */
#define SB_CAN_LISTEN 1   /* receive and acknowledge valid frames; send nothing else,
                           * not even error flags (restricted operation) */
#define SB_CAN_SILENT 2   /* receive only, never acknowledge (bus monitoring) */

typedef struct sb_node sb_node_t;

/* A timer callback: the bus time (ns) it was set for, and its arg. */
typedef void (*sb_timer_fn)(uint64_t bus_ns, void *arg);

/* What the stack needs from the hardware. Only send and millis are required. */
typedef struct {
  void *context;
  /* Queue a frame for sending. Return false if the controller is full. */
  bool (*send)(void *context, const sb_frame_t *frame);
  uint32_t (*millis)(void *context);
  /* A fast free-running counter for bus time, and its rate. Without it bus
   * time uses millis. */
  uint32_t (*ticks)(void *context);
  uint32_t ticks_hz;
  /* Timers at a bus time: interrupt when ticks reaches this value (at once
   * if it already has), and interrupt now. The interrupt calls sb_alarm(). */
  void (*alarm)(void *context, uint32_t ticks);
  void (*alarm_now)(void *context);
  /* Start the controller at these bit rates in a mode SB_CAN_..., dropping
   * any frames it holds. With it the node sets the bit rate itself, and
   * searches sb_bitrates for the bus's (see sb_set_bitrate). Without it the
   * application starts the controller. */
  bool (*bitrate)(void *context, uint32_t nominal, uint32_t data, uint8_t mode);
  /* Whether the controller saw protocol errors (stuff, form, bit, CRC)
   * since the last call: the bus runs at another bit rate. A missing
   * acknowledge doesn't count. Called from every sb_process(), so the port
   * can also act on a missing acknowledge here: cancel the frame, rather
   * than let the controller send it again and again (see sb_stm32h5.c).
   * Optional. */
  bool (*bus_errors)(void *context);
  /* Settings storage (node ID, heartbeat, PDO IDs, bit rate). */
  bool (*save)(void *context, const void *data, uint16_t length);
  bool (*load)(void *context, void *data, uint16_t length);
  /* Critical section, if sb_process() runs in an interrupt. */
  void (*lock)(void *context);
  void (*unlock)(void *context);
  /* Called while a blocking function (sb_read, sb_lss_*...) waits. */
  void (*idle)(void *context);
  /* NMT reset node. Without it, reset node acts as reset communication. */
  void (*reset)(void *context);
  /* true: blocking functions call sb_process() themselves while waiting
   * (sb_process() runs in the main loop). false: an interrupt runs it. */
  bool process_while_waiting;
} sb_port_t;

typedef struct {
  uint16_t index;
  uint8_t sub;
  uint8_t access;
  uint16_t size;
  uint16_t length;          /* current length (SB_DOMAIN entries) */
  uint8_t type;             /* SB_TYPE_..., for USDO replies */
  volatile void *data;
  void (*on_write)(void);   /* after a USDO write completes */
} sb_entry_t;

typedef struct {
  uint32_t cob_id;          /* 0: predefined ID from the node ID */
  uint32_t cob_default;     /* as set by the application */
  volatile void *data;
  uint8_t size;
  uint8_t used;
  uint16_t interval;        /* TPDO: ms between sends, 0 = only sb_tpdo_send() */
  uint16_t interval_default;/* as set by the application */
  uint16_t inhibit;         /* TPDO: least time between sends, in 100 us */
  uint8_t type;             /* transmission type (sub 2) */
  uint8_t sync_start;       /* TPDO sub 6, kept for later */
  uint8_t length_error;     /* RPDO: length EMCY sent */
  uint32_t last;
  uint32_t last_sent;
  volatile uint8_t send_now;
  void (*callback)(void);   /* RPDO: after new data arrived (in sb_process) */
  volatile uint8_t updated;
  volatile uint8_t seen;
  volatile uint32_t last_rx;
} sb_pdo_t;

typedef struct {
  uint16_t code;            /* SB_EMCY_RESET (0): the sender has no error left */
  uint8_t error_register;   /* 1001h of the sender */
  uint8_t logical_device;
  uint16_t spec;            /* document that defines the code (1301) */
  uint8_t status;
  uint8_t info[5];          /* device specific (sb_emcy() puts 32 bits in 0-3) */
  uint32_t ms;              /* time of day: ms after midnight ... */
  uint16_t days;            /* ... and days since 1984-01-01 (uptime until the bus has TIME) */
} sb_emcy_t;

/* Stored settings. Saved by LSS store and by writing 'save' to 1010h:1. */
typedef struct {
  uint32_t magic;
  uint8_t node_id;
  uint8_t bitrate;          /* index into sb_bitrates found last */
  uint16_t heartbeat_ms;
  uint32_t tpdo_cob[SB_MAX_PDO];
  uint32_t rpdo_cob[SB_MAX_PDO];
  uint16_t tpdo_interval[SB_MAX_PDO];
  uint16_t tpdo_inhibit[SB_MAX_PDO];
  uint8_t tpdo_type[SB_MAX_PDO];
  uint8_t tpdo_sync_start[SB_MAX_PDO];
  uint8_t rpdo_type[SB_MAX_PDO];
  uint32_t crc;
} sb_store_t;

struct sb_node {
  sb_port_t port;

  /* Identity (1018h): vendor, product code, revision, serial number. */
  uint32_t identity[4];
  uint32_t device_type;     /* 1000h */

  volatile uint8_t node_id;
  uint8_t pending_id;       /* claimed or set by LSS: becomes node_id at reset communication */
  uint8_t fixed_id;         /* nonzero: set by the application, never claimed */
  volatile uint8_t state;
  bool auto_start;          /* go operational without NMT start */
  bool sniffer;             /* receive everything, send nothing on its own */
  bool silent;              /* sniffer: never acknowledge */
  bool started;

  /* Bit rate (with port.bitrate): an index into sb_bitrates. */
  struct {
    uint8_t index;          /* in use, or being listened on */
    bool fixed;             /* set with sb_set_bitrate: never searched */
    bool changed;           /* fixed: not the rate stored at the last start */
    volatile bool searching;
    uint8_t first;          /* where this round of the table started */
    bool round_errors;      /* errors seen this round */
    bool errors;            /* errors since the last frame received */
    uint32_t since;         /* ms: on this rate since / last frame received */
    uint16_t extra;         /* searching: ms more on the round's last entry, random */
    uint8_t lost;           /* searches since a frame was last received */
    uint8_t good;           /* the last rate frames were received at */
    bool pending;           /* a switch to next at switch_at */
    bool requested;         /* we asked for it */
    uint8_t next;
    uint32_t switch_at;
    bool confirming;        /* we asked for this rate: go back to good if nobody is here */
    uint32_t confirm_since;
  } rate;
  uint8_t error_register;
  bool collision_reported;
  uint16_t heartbeat_ms;
  uint16_t heartbeat_default;
  uint32_t heartbeat_last;

  sb_entry_t entries[SB_MAX_ENTRIES];
  uint8_t entry_count;
  sb_pdo_t tpdo[SB_MAX_PDO];
  sb_pdo_t rpdo[SB_MAX_PDO];

  sb_store_t stored;
  bool stored_valid;

  /* Queues. */
  sb_frame_t rx[SB_RX_QUEUE];
  volatile uint16_t rx_head, rx_tail;
  volatile uint32_t rx_dropped;
  bool rx_overflow_reported;
  sb_frame_t tx[SB_TX_QUEUE];
  uint16_t tx_head, tx_tail;

#if SB_HEARTBEAT_WATCH
  volatile uint8_t remote_state[128];
  volatile uint32_t remote_last[128];
  volatile uint32_t remote_serial[128];   /* identity[3] from its heartbeat, 0 if not sent */
#endif

  /* Claiming a node ID: listen, then take one nobody uses. */
  struct {
    bool active;              /* listening */
    uint32_t since, wait;     /* ms */
    uint8_t preferred;        /* tried first: stored, or from the serial number */
    uint32_t seen[4];         /* IDs heard in heartbeats since the claim began */
  } claim;

  /* USDO server: one segmented transfer at a time. */
  struct {
    uint8_t active;           /* 0, 'D' download or 'U' upload */
    uint8_t client, session, sub;
    uint16_t index;
    uint8_t counter;          /* expected next segment counter */
    bool counter_set;
    uint32_t total, offset;
    sb_entry_t *entry;
    uint32_t last;            /* ms of the last frame */
  } server;

  /* USDO client: one transfer at a time. */
  struct {
    volatile uint8_t state;   /* 0 idle, 1 busy, 2 done, 3 failed */
    bool upload;
    uint8_t target, session, sub;
    uint16_t index;
    uint8_t step;             /* which reply is expected */
    uint8_t type;             /* data type sent with a write */
    uint8_t counter;
    uint8_t *buffer;
    uint32_t capacity, total, offset;
    volatile uint8_t abort;
    uint32_t sent;
  } client;

  /* LSS slave. */
  struct {
    bool enabled;
    bool configuration;
    uint8_t selective;        /* how many of the 4 selective parts matched */
    uint8_t fastscan_pos;
  } lss;

  /* LSS manager: responses to the last request. */
  struct {
    volatile uint8_t expect;
    volatile uint8_t count;
    uint8_t data[8];
  } lss_reply;

  /* Bus time: bus ns = map.bus + (ticks - map.ticks) * map.rate, rate in
   * ns per tick << 32. Two copies: the stack fills the spare one and then
   * switches, so interrupts can read it at any moment. */
  struct {
    uint32_t hz;
    struct {
      uint32_t ticks;
      uint64_t bus;
      uint64_t rate;
    } map[2];
    volatile uint8_t current;
    uint64_t rate_nominal;
    int64_t freq;              /* rate correction, 2^-32 */
    bool producer;             /* sending SYNC and bus time now */
    uint8_t priority, clock_class;   /* as a time source; priority NEVER: not one */
    uint16_t accuracy;         /* 0.01 ppm */
    uint32_t candidate_since;  /* ms: a source not producing, listening since */
    bool heard_better, heard_worse;
    uint32_t better_ms, worse_ms;   /* ms: last time from a better / worse producer */
    bool has_source;           /* following a producer */
    uint64_t source;           /* its quality */
    uint32_t source_ms;
    uint8_t epoch;             /* deliberate steps of the bus time so far */
    bool epoch_known;
    bool step_pending;         /* for on_time_step, outside the lock */
    int64_t step_ns;
    uint32_t period_us;        /* 1006h */
    uint32_t cob;              /* bus time messages */
    int32_t rx_offset_ns;
    uint32_t sync_last;        /* producer: ms of the last SYNC */
    volatile uint32_t tx_stamp;
    volatile uint8_t tx_pending;
    uint8_t rx_pending;        /* consumer: a SYNC waits for its time */
    uint32_t rx_stamp, rx_ms;
    bool synced, have_previous;
    uint32_t previous_ticks;
    uint64_t previous_bus;
    uint32_t last_ms;
    int32_t error_ns;          /* last measured, before correction */
    uint32_t steps;            /* hard sets */
  } time;

  /* Timers at bus times. Only the alarm interrupt changes an active one. */
  struct {
    volatile uint8_t state;    /* free, claimed, requested, active, cancel */
    bool started;              /* has run at least once */
    uint64_t next, period;     /* bus ns; period 0: once */
    sb_timer_fn callback;
    void *arg;
  } timers[SB_MAX_TIMERS];
  bool alarm_running;
  volatile bool time_stepped;  /* bus time jumped: repeating timers catch up */

  /* Callbacks, all called from sb_process(). */
  void (*on_state)(sb_node_t *node, uint8_t state);                 /* own NMT state */
  void (*on_remote_state)(sb_node_t *node, uint8_t id, uint8_t state);
  /* Bus time jumped by step_ns: the first sync, a new time producer far
   * off, or the producer setting the time (sb_time_set). Timers keep their
   * bus times: an every() stays in step with bus time on every board. */
  void (*on_time_step)(sb_node_t *node, int64_t step_ns);
  void (*on_emcy)(sb_node_t *node, uint8_t id, const sb_emcy_t *emcy);
  void (*on_frame)(sb_node_t *node, const sb_frame_t *frame);       /* raw CAN / sniffer */
  void *user;
};

/* ---- Node ---------------------------------------------------------------- */

void sb_init(sb_node_t *node, const sb_port_t *port);
void sb_set_identity(sb_node_t *node, uint32_t vendor, uint32_t product, uint32_t revision, uint32_t serial);
bool sb_add_entry(sb_node_t *node, uint16_t index, uint8_t sub, uint8_t access,
                  volatile void *data, uint16_t size, void (*on_write)(void));
sb_entry_t *sb_find_entry(sb_node_t *node, uint16_t index, uint8_t sub);
/* The data type a read reports. sb_add_entry() picks one from the size
 * (UNSIGNED8/16/32/64, DOMAIN, OCTET_STRING); change it for signed or
 * float values. */
bool sb_entry_type(sb_node_t *node, uint16_t index, uint8_t sub, uint8_t type);

/* PDOs, number 1..SB_MAX_PDO, static mapping: one block of memory each. */
bool sb_tpdo(sb_node_t *node, uint8_t number, volatile void *data, uint8_t size, uint16_t interval_ms);
bool sb_rpdo(sb_node_t *node, uint8_t number, volatile void *data, uint8_t size, void (*callback)(void));
bool sb_set_pdo_cob(sb_node_t *node, bool transmit, uint8_t number, uint32_t cob_id);
uint32_t sb_pdo_cob(sb_node_t *node, bool transmit, uint8_t number);
bool sb_tpdo_send(sb_node_t *node, uint8_t number);

/* Start. id 1..127 fixes the node ID. 0 claims one: the node listens for
 * SB_CLAIM_LISTEN_MS to see which IDs are in use (every heartbeat carries
 * its sender's serial number), then takes the one it had last time, or
 * the first time one from its serial number, or failing that the next free
 * one, and stores it. If another node turns out to have the same ID, the
 * one with the lower serial number keeps it and the other claims a new one.
 * The real, fixed name of a node is its identity; the node ID is only its
 * address on the bus and may differ from one start to the next.
 *
 * With port.bitrate the node first searches for the bus's bit rate: it
 * listens on each of sb_bitrates in turn, starting with the one it found
 * last, and joins at the first one it receives a frame on. Meanwhile its
 * state is SB_STATE_BOOTUP and it sends nothing. If a whole round of the
 * table is silent (no frames, no errors) it joins at the one it found last,
 * or at the default if it lost the bus twice without hearing anything.
 * Later, errors and no frame for SB_BITRATE_LOST_MS start a new search.
 * No node sets the rate; any node can move the bus to another one with
 * sb_bitrate_request(). */
void sb_start(sb_node_t *node, uint8_t id);
/* silent: never acknowledge, invisible on the bus. */
void sb_start_sniffer(sb_node_t *node, bool silent);

/* Before sb_start(): run at sb_bitrates[index] and never search or follow
 * a change, or -1 to search (the default). false if there is no such entry. */
bool sb_set_bitrate(sb_node_t *node, int index);
/* The index into sb_bitrates the node runs at, -1 while searching. */
int sb_bitrate(sb_node_t *node);
/* The index of these rates in sb_bitrates, or -1. */
int sb_bitrate_find(uint32_t nominal, uint32_t data);
/* Move the whole bus to sb_bitrates[index]: every node switches
 * SB_BITRATE_SWITCH_MS after the request and sends a heartbeat. If this
 * node hears nothing at the new rate within SB_BITRATE_CONFIRM_MS, it goes
 * back to the last rate it heard frames at. false while searching, with a
 * fixed rate, or if there is no such entry. */
bool sb_bitrate_request(sb_node_t *node, int index);
void sb_receive(sb_node_t *node, const sb_frame_t *frame);   /* from the CAN interrupt */
void sb_process(sb_node_t *node);                            /* every ~1 ms */
void sb_reset_communication(sb_node_t *node);

/* Send an emergency (error register bit 0 set), or the reset message
 * (code 0, error register 0) when the error is gone. */
bool sb_emcy(sb_node_t *node, uint16_t code, uint32_t info);
bool sb_emcy_clear(sb_node_t *node, uint32_t info);
bool sb_save(sb_node_t *node);
bool sb_send(sb_node_t *node, const sb_frame_t *frame);      /* raw CAN: user IDs only */

/* ---- Bus time ------------------------------------------------------------ */
/*
 * One node produces: SYNC every 1006h, then its time of that SYNC. Every
 * other node follows. Before the first SYNC a node counts its own clock.
 *
 * Any node can be a time source (sb_time_source). The best one produces:
 * a source listens for SB_TIME_ELECT_SYNCS SYNC periods and starts if it
 * heard no better one, a producer that hears a better one stops, and the
 * others follow the best they hear. A better source that finds a worse one
 * producing waits SB_TIME_TAKEOVER_MS before taking over. The new producer
 * carries on the bus time it was following, so nothing jumps.
 */
/* Become a time source with this quality (see SB_CLOCK_...), or stop being
 * one with priority SB_TIME_PRIORITY_NEVER. Call again when the clock
 * changes, e.g. it lost its GPS lock. */
void sb_time_source(sb_node_t *node, uint8_t priority, uint8_t clock_class, uint16_t accuracy);
/* A time source that produces at once (on), or none (off). 1005h bit 30. */
void sb_time_producer(sb_node_t *node, bool on);
bool sb_time_producing(sb_node_t *node);
uint64_t sb_time_quality(sb_node_t *node);
/* The producer only: step the bus time to bus_ns. Every node steps with it
 * at its next SYNC and calls on_time_step. false if not the producer. */
bool sb_time_set(sb_node_t *node, uint64_t bus_ns);
uint64_t sb_time_ns(sb_node_t *node);
uint64_t sb_time_micros(sb_node_t *node);
/* Bus time of a port tick stamp from the last second or so. */
uint64_t sb_time_stamp_ns(sb_node_t *node, uint32_t stamp);
/* ms since the last bus time from the producer; UINT32_MAX if none yet,
 * 0 on the producer. Without a producer the time keeps counting at the
 * rate it learnt, and drifts slowly. */
uint32_t sb_time_since_sync(sb_node_t *node);
/* The producer, or bus time from it in the last few SYNC periods. */
bool sb_time_synced(sb_node_t *node);
/* From the port's interrupt: a frame sent with SB_FRAME_STAMP has left. */
void sb_transmitted(sb_node_t *node, uint32_t stamp);

/* Call a function at a bus time, or every period from a first time (a
 * first time already past carries on from the next one in step with it).
 * The callback runs in the alarm interrupt and gets the bus time it was
 * set for, and arg. Returns a timer number for sb_timer_cancel(), or -1 if
 * all SB_MAX_TIMERS are in use or the port has no alarm. */
int sb_timer_at(sb_node_t *node, uint64_t bus_ns, sb_timer_fn callback, void *arg);
int sb_timer_every(sb_node_t *node, uint64_t period_ns, uint64_t first_ns, sb_timer_fn callback, void *arg);
void sb_timer_cancel(sb_node_t *node, int timer);
/* From the port's alarm interrupt. */
void sb_alarm(sb_node_t *node);

/* ---- Manager ------------------------------------------------------------- */

bool sb_nmt(sb_node_t *node, uint8_t command, uint8_t target);
uint8_t sb_remote_state(sb_node_t *node, uint8_t id);

/* USDO client. Return an abort code, SB_ABORT_NONE on success. Blocking.
 * type: SB_TYPE_... of the value written, SB_TYPE_UNKNOWN if not known. */
uint8_t sb_read(sb_node_t *node, uint8_t target, uint16_t index, uint8_t sub,
                void *buffer, uint32_t capacity, uint32_t *length);
uint8_t sb_write(sb_node_t *node, uint8_t target, uint16_t index, uint8_t sub,
                 const void *data, uint32_t length, uint8_t type);

/* LSS manager. Blocking. */
bool sb_lss_switch_global(sb_node_t *node, bool configuration);
bool sb_lss_switch_selective(sb_node_t *node, const uint32_t identity[4]);
int sb_lss_set_node_id(sb_node_t *node, uint8_t id);       /* 0 ok, >0 error code, -1 no answer */
int sb_lss_store(sb_node_t *node);                         /* 0 ok, >0 error code, -1 no answer */
bool sb_lss_inquire(sb_node_t *node, uint8_t command, uint32_t *value);
/* Find one unconfigured node; it is left in LSS configuration state. */
bool sb_lss_fastscan(sb_node_t *node, uint32_t identity[4]);

/* Wait, keeping the stack running. */
void sb_wait(sb_node_t *node, uint32_t ms);

/* The node ID of the node with this serial number (1018h:4), from the
 * heartbeats; 0 if none is on the bus. Needs SB_HEARTBEAT_WATCH. */
uint8_t sb_find_node(sb_node_t *node, uint32_t serial);

/* ---- Skipper bus manager --------------------------------------------------- */

typedef struct {
  uint32_t board_id;        /* 1018h:4, printed on the module */
  uint32_t identity[4];     /* filled in once found */
  uint8_t node_id;          /* the ID it claimed */
  bool found;
} sb_bus_module_t;

/* Find the declared modules by board ID, read their identity, and start
 * them. Waits until all are there, or long enough for any module that is
 * starting up to have claimed its ID. Returns the number found. */
int sb_bus_find(sb_node_t *manager, sb_bus_module_t *modules, int count);

/* ---- Helpers --------------------------------------------------------------- */

uint8_t sb_dlc_length(uint8_t length);   /* CAN FD frame size for a payload */

#ifdef __cplusplus
}
#endif

#endif
