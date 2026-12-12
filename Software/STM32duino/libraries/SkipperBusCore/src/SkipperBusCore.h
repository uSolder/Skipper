/*
 * SkipperBusCore - the Skipper bus protocol for the uSolder Skipper.
 *
 * A module (any Skipper that isn't the manager):
 *
 *   volatile int16_t temperature;
 *   Bus.transmitPDO(1, temperature, 100);   // sent every 100 ms
 *   Bus.begin();                            // claims a free node ID
 *
 * The manager (node ID 1):
 *
 *   Bus.beginManager();
 *   Bus.start();                            // every node: operational
 *   Bus.read(5, 0x1018, 4, serial);         // read a value from node 5
 *
 * For modules picked by board ID, see the SkipperBus library.
 *
 * The bus runs CAN FD, by default at 100 kbit/s with 1 Mbit/s in the data
 * phase, slow so that it works on any wiring. No board sets the rate: each one finds it, and remembers it for
 * next time. Any board can move the whole bus to another pair from the
 * table (sb_bitrates in core/sb_rate.c): Bus.setBusRate(1000000, 5000000). It needs a 120 ohm terminator at each end. SkipperCAN and
 * SkipperBusCore both use the CAN controller: use one or the other in a
 * sketch.
 */
#pragma once

#include <Arduino.h>
#include "core/sb.h"
#include <type_traits>

#if !defined(ARDUINO_SKIPPER)
  #error "SkipperBusCore needs the 'uSolder Skipper' board selected."
#endif

#define SKIPPER_PRODUCT_CODE 0x00000001UL   // the Skipper board itself
#define SKIPPER_REVISION     0x00010000UL

#ifndef SKIPPER_CAN_MESSAGE
#define SKIPPER_CAN_MESSAGE
struct CanMessage {
  uint32_t id = 0;         // 11-bit (standard) or 29-bit (extended) ID
  bool extended = false;   // true for a 29-bit ID
  bool fd = false;         // true for a CAN-FD frame
  uint8_t length = 0;      // number of data bytes: 0-8, or up to 64 for CAN-FD
  uint8_t data[64] = {};
};
#endif

struct BusEmergency {
  uint8_t node = 0;         // who sent it
  uint16_t code = 0;        // error code, e.g. 0x5000 (device hardware); 0: errors cleared
  uint8_t errorRegister = 0;
  bool active = false;      // true: error occurred, false: error cleared
  uint32_t info = 0;        // extra information from the sender
};

// The data type code of a C++ type, as the bus reports it.
template <typename T>
constexpr uint8_t busType()
{
  return std::is_same<T, bool>::value ? SB_TYPE_BOOLEAN
       : std::is_floating_point<T>::value ? (sizeof(T) == 4 ? SB_TYPE_REAL32 : sizeof(T) == 8 ? SB_TYPE_REAL64 : SB_TYPE_UNKNOWN)
       : !std::is_integral<T>::value ? SB_TYPE_UNKNOWN
       : std::is_signed<T>::value
         ? (sizeof(T) == 1 ? SB_TYPE_INTEGER8 : sizeof(T) == 2 ? SB_TYPE_INTEGER16 : sizeof(T) == 4 ? SB_TYPE_INTEGER32 : SB_TYPE_INTEGER64)
         : (sizeof(T) == 1 ? SB_TYPE_UNSIGNED8 : sizeof(T) == 2 ? SB_TYPE_UNSIGNED16 : sizeof(T) == 4 ? SB_TYPE_UNSIGNED32 : SB_TYPE_UNSIGNED64);
}

class SkipperBusCore {
public:
  SkipperBusCore() { init(); }

  // ---- Before begin() ------------------------------------------------------

  // Who this node is (1018h). Defaults: Skipper bus vendor ID, the Skipper
  // product code, and a serial number made from the chip's unique ID.
  void identity(uint32_t productCode, uint32_t revision = SKIPPER_REVISION);
  void vendorId(uint32_t id);
  void serialNumber(uint32_t serial);
  uint32_t serialNumber();

  // Go operational without waiting for the manager's NMT start.
  void autoStart(bool on = true);

  // ---- Start ---------------------------------------------------------------
  //
  // A module, or a sniffer, first finds the bus's bit rate: it listens on
  // each rate in the table in turn (a quarter second each, the one it found
  // last first) without sending anything, and joins the bus at the first
  // one it hears a frame on. begin() returns at once; the search goes on in
  // the background, with state() SB_STATE_BOOTUP until it is done. If the
  // bus later goes wrong (errors and nothing received for half a second,
  // e.g. the manager restarted at another rate) it searches again.

  // As a module: claim a node ID. The board's real name is its identity
  // (serial number from the chip ID); the node ID is its address on the
  // bus, picked at start from the free ones (the same as last time if it
  // can) and changed if another board turns out to have it. begin(id)
  // fixes the node ID instead.
  bool begin();
  bool begin(uint8_t nodeId);
  // As the manager: node ID 1, operational at once. It finds the bit rate
  // like every other node; it doesn't set it.
  bool beginManager();
  // Receive every frame on the bus with read(), take no part in the protocol.
  // acknowledge = false: listen only, invisible on the bus.
  bool beginSniffer(bool acknowledge = true);
  void end();

  uint8_t nodeId();         // 255 while claiming one
  uint8_t state();          // SB_STATE_PRE_OPERATIONAL, SB_STATE_OPERATIONAL, ...
  bool operational();
  // The bus's bit rates in bit/s; 0 while still searching.
  uint32_t bitRate();
  uint32_t dataBitRate();
  // Move the whole bus to these rates (a pair from the table): every board
  // switches 200 ms later and remembers them. If this board then hears
  // nobody within a second, it goes back to the last rate it heard others
  // at. false if the pair isn't in the table, or while still searching.
  bool setBusRate(uint32_t nominal, uint32_t data);

  // ---- Bus time ----------------------------------------------------------------
  //
  // One clock for the whole bus. One board, the time producer, sends SYNC
  // every 100 ms with its time; every other board keeps its own clock in
  // step with it. Bus time never stops: before the first SYNC a board
  // counts from its own start, and without a producer it carries on at the
  // rate it learnt.
  //
  //   digitalWrite(LED_BUILTIN, (Bus.micros() / 500000) % 2);   // blinks in step on every board
  //
  // Bus time is 64 bits and doesn't wrap.
  uint64_t micros();
  uint64_t nanos();
  bool timeSynced();        // the producer, or its time arrived in the last ~400 ms
  uint32_t timeSinceSync(); // ms since the producer's time last arrived; 0xFFFFFFFF never

  // Any board can be a time source; the best one on the bus produces. A
  // clock is better by, in order: priority (lower wins, 255 never produces),
  // class (SB_CLOCK_LOCKED to GPS, HOLDOVER, TCXO, CRYSTAL, RC), accuracy,
  // then the lower serial number. Every board is a source by default
  // (priority 200, crystal, 20 ppm; the manager 128), so a bus always has
  // a clock. Call before begin to change that (255: never), or
  // any time the clock changes (lost its GPS lock, say). A source listens
  // for 0.3 s before it produces; a better one that finds a worse one
  // producing waits 2 s, then takes over. Bus time carries on through a
  // change of producer.
  void timeSource(uint8_t priority, uint8_t clockClass = SB_CLOCK_CRYSTAL, float ppm = 20);
  bool timeProducer();      // this board produces the bus time now
  // The producer only: set the bus time (e.g. to the time of day). Every
  // board steps with it at the next SYNC. false if not the producer.
  bool setTime(uint64_t busMicros);
  // Called when this board's bus time jumps: the first time it hears the
  // producer, a producer far off, or setTime(). step is in micros. Timers
  // keep their bus times. Runs in an interrupt: keep it short.
  void onTimeStep(void (*callback)(int64_t step));

  // Run a function at a bus time, on every board at the same moment:
  //
  //   Bus.at(5000000, flash);            // once, at bus time 5 s
  //   Bus.every(1000, 5145134, sample);  // every 1 ms, the first at 5145134
  //
  //   void sample(uint64_t time) { ... }  // time: the bus time it was set for
  //
  // A start time already past carries on in step with it, so
  // Bus.every(500000, 0, blink) runs on every half second of bus time.
  // Times are bus micros, as Bus.micros(). The function runs in an
  // interrupt: keep it short, no delay() or Serial.
  // Returns a timer number for cancel(), or -1 when all 4 are in use.
  int at(uint64_t busMicros, void (*callback)(uint64_t time));
  int every(uint32_t periodMicros, uint64_t startMicros, void (*callback)(uint64_t time));
  void cancel(int timer);

  // ---- Object dictionary -----------------------------------------------------
  //
  // Make a variable readable and writable over the bus at index/sub-index.
  // Skipper bus modules use 0x2000-0x5FFF. onWrite runs inside an interrupt
  // after the manager wrote a new value: keep it short.
  //
  //   volatile uint16_t threshold = 500;
  //   Bus.entry(0x2000, 1, threshold);
  //
  template <typename T>
  bool entry(uint16_t index, uint8_t sub, volatile T &variable, uint8_t access = SB_RW, void (*onWrite)() = nullptr)
  {
    if (!sb_add_entry(&node, index, sub, access, &variable, sizeof(T), onWrite)) {
      return false;
    }
    if (busType<T>() != SB_TYPE_UNKNOWN) {
      sb_entry_type(&node, index, sub, busType<T>());
    }
    return true;
  }
  bool entryBytes(uint16_t index, uint8_t sub, volatile void *data, uint16_t size, uint8_t access = SB_RW,
                  void (*onWrite)() = nullptr)
  {
    return sb_add_entry(&node, index, sub, access, data, size, onWrite);
  }

  // ---- PDOs ------------------------------------------------------------------
  //
  // transmitPDO(): send `variable` as PDO n (1-16) every intervalMs while
  // operational (0: only when sendPDO(n) is called).
  // receivePDO(): `variable` is filled whenever PDO n arrives.
  // PDOs 1-4 use the standard CAN IDs (180h/200h... + node ID); others
  // need an ID from transmitPDOId()/receivePDOId().
  //
  template <typename T>
  bool transmitPDO(uint8_t pdo, volatile T &variable, uint32_t intervalMs = 0)
  {
    static_assert(sizeof(T) <= 64, "a PDO carries at most 64 bytes");
    return sb_tpdo(&node, pdo, &variable, sizeof(T), (uint16_t)intervalMs);
  }
  template <typename T>
  bool receivePDO(uint8_t pdo, volatile T &variable, void (*callback)() = nullptr)
  {
    static_assert(sizeof(T) <= 64, "a PDO carries at most 64 bytes");
    return sb_rpdo(&node, pdo, &variable, sizeof(T), callback);
  }
  bool sendPDO(uint8_t pdo);
  bool transmitPDOId(uint8_t pdo, uint32_t canId);
  bool receivePDOId(uint8_t pdo, uint32_t canId);

  // True once after receivePDO() n got new data; ms since the last one.
  bool updated(uint8_t pdo);
  uint32_t age(uint8_t pdo);
  // Copy a receivePDO() variable without a PDO arriving halfway through.
  template <typename T>
  void copy(volatile T &source, T &destination)
  {
    noInterrupts();
    memcpy(&destination, (const void *)&source, sizeof(T));
    interrupts();
  }

  // ---- Emergencies -----------------------------------------------------------

  bool emergency(uint16_t code, uint32_t info = 0);
  // The error is gone: sends error code 0.
  bool clearEmergency(uint32_t info = 0);
  // Emergencies received from other nodes.
  int emergencyAvailable();
  BusEmergency readEmergency();

  // Save the communication settings (heartbeat, PDO IDs) to flash.
  bool save();

  // ---- Manager ---------------------------------------------------------------

  bool start(uint8_t node = SB_ALL_NODES);
  bool stop(uint8_t node = SB_ALL_NODES);
  bool preOperational(uint8_t node = SB_ALL_NODES);
  bool resetNode(uint8_t node = SB_ALL_NODES);
  bool resetCommunication(uint8_t node = SB_ALL_NODES);

  bool online(uint8_t node);
  uint8_t nodeState(uint8_t node);   // SB_STATE_OFFLINE if no heartbeat
  // Every heartbeat says who sent it: the node ID of the board with this
  // serial number (board ID), and the serial number of a node; 0 if unknown.
  uint8_t findNode(uint32_t serial);
  uint32_t nodeSerial(uint8_t node);
  // Called when another node boots, changes state or goes offline
  // (SB_STATE_OFFLINE). Runs in an interrupt: keep it short.
  void onNodeState(void (*callback)(uint8_t node, uint8_t state));
  // Start this node again whenever it reboots (the manager does this for
  // SkipperBus modules).
  void keepStarted(uint8_t node, bool on = true);

  // Read or write a value on another node. Wait for the answer; false on
  // error (lastError() gives the abort code). Not from an interrupt.
  template <typename T>
  bool read(uint8_t node, uint16_t index, uint8_t sub, T &value)
  {
    uint32_t length = 0;
    T copy;
    lastAbort = sb_read(&this->node, node, index, sub, &copy, sizeof(T), &length);
    if (lastAbort == SB_ABORT_NONE && length != sizeof(T)) {
      lastAbort = length > sizeof(T) ? SB_ABORT_LENGTH_HIGH : SB_ABORT_LENGTH_LOW;
    }
    if (lastAbort == SB_ABORT_NONE) {
      value = copy;
    }
    return lastAbort == SB_ABORT_NONE;
  }
  template <typename T>
  bool write(uint8_t node, uint16_t index, uint8_t sub, const T &value)
  {
    lastAbort = sb_write(&this->node, node, index, sub, &value, sizeof(T), busType<T>());
    return lastAbort == SB_ABORT_NONE;
  }
  // Any length (large values go in 60-byte segments). Returns the number of
  // bytes read, or -1.
  long readBytes(uint8_t node, uint16_t index, uint8_t sub, void *buffer, size_t size);
  bool writeBytes(uint8_t node, uint16_t index, uint8_t sub, const void *data, size_t length);
  uint8_t lastError();   // SB_ABORT_...

  // ---- Raw CAN ---------------------------------------------------------------
  //
  // For IDs the protocol doesn't use: 0x680-0x6DF, and any 29-bit ID.
  bool send(uint32_t id, const uint8_t *data, uint8_t length);
  bool sendExtended(uint32_t id, const uint8_t *data, uint8_t length);
  int available();
  CanMessage read();
  uint32_t droppedMessages();

  // The core, for anything not wrapped here.
  sb_node_t *core() { return &node; }

  // Internal.
  void handleFrame(const sb_frame_t *frame);
  void handleEmergency(uint8_t id, const sb_emcy_t *e);
  void handleRemoteState(uint8_t id, uint8_t state);
  void handleTimeStep(int64_t step);

private:
  void startController(int bitRate);

  sb_node_t node;
  bool initialized = false;
  bool running = false;
  bool serialSet = false;
  uint8_t lastAbort = 0;
  uint32_t restart[4] = {};
  bool timeSourceSet = false;
  uint8_t timePriority = SB_TIME_PRIORITY_DEFAULT, timeClass = SB_CLOCK_CRYSTAL;
  uint16_t timeAccuracy = 2000;
  void (*timeStepCallback)(int64_t step) = nullptr;
  void applyTimeSource();
  void (*nodeStateCallback)(uint8_t node, uint8_t state) = nullptr;

  static const int bufferSize = 32;
  CanMessage buffer[bufferSize];
  volatile int head = 0, tail = 0;
  volatile uint32_t dropped = 0;

  static const int emergencySize = 8;
  BusEmergency emergencies[emergencySize];
  volatile int emergencyHead = 0, emergencyTail = 0;

  void init();
};

extern SkipperBusCore Bus;
