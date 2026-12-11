/*
 * SkipperBusCore - the Skipper bus protocol for the uSolder Skipper.
 *
 * A module (any Skipper that isn't the manager):
 *
 *   volatile int16_t temperature;
 *   Bus.transmitPDO(1, temperature, 100);   // sent every 100 ms
 *   Bus.begin();                            // node ID from the manager (LSS)
 *
 * The manager (node ID 1):
 *
 *   Bus.beginManager();
 *   Bus.start();                            // every node: operational
 *   Bus.read(5, 0x1018, 4, serial);         // read a value from node 5
 *
 * For modules picked by board ID, see the SkipperBus library.
 *
 * The bus runs CAN FD at 500 kbit/s, 5 Mbit/s in the data phase. It needs a
 * 120 ohm terminator at each end. SkipperCAN and SkipperBusCore both use
 * the CAN controller: use one or the other in a sketch.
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

  // Only for buses other than the Skipper bus.
  void bitRates(uint32_t nominal, uint32_t data);

  // ---- Start ---------------------------------------------------------------

  // As a module: wait for the manager to give a node ID (or use the one it
  // gave last time). begin(id) fixes the node ID instead.
  bool begin();
  bool begin(uint8_t nodeId);
  // As the manager: node ID 1, operational at once.
  bool beginManager();
  // Receive every frame on the bus with read(), take no part in the protocol.
  // acknowledge = false: listen only, invisible on the bus.
  bool beginSniffer(bool acknowledge = true);
  void end();

  uint8_t nodeId();         // 255 while unconfigured
  uint8_t state();          // SB_STATE_PRE_OPERATIONAL, SB_STATE_OPERATIONAL, ...
  bool operational();

  // ---- Bus time ----------------------------------------------------------------
  //
  // One clock for the whole bus. The manager sends SYNC every 100 ms with its
  // time; every other node keeps its own clock in step with it. Bus time
  // never stops: before the first SYNC a node counts from its own start,
  // and without a manager it carries on at the rate it learnt. When a
  // manager turns up, the node takes the manager's time.
  //
  //   digitalWrite(LED_BUILTIN, (Bus.micros() / 500000) % 2);   // blinks in step on every board
  //
  // Bus time is 64 bits and doesn't wrap.
  uint64_t micros();
  uint64_t nanos();
  bool timeSynced();        // the manager, or its time arrived in the last ~400 ms
  uint32_t timeSinceSync(); // ms since the manager's time last arrived; 0xFFFFFFFF never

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

  // LSS: find a module that has no node ID yet (false when there are none
  // left), then give it one. It keeps the ID in its flash.
  //
  //   uint32_t identity[4];   // vendor, product, revision, board ID
  //   while (Bus.lssFind(identity)) Bus.lssAssign(nextId++);
  //
  bool lssFind(uint32_t identity[4]);
  bool lssAssign(uint8_t nodeId);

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

private:
  bool startController(bool monitor);

  sb_node_t node;
  bool initialized = false;
  bool running = false;
  uint32_t nominalRate = SB_NOMINAL_BITRATE;
  uint32_t dataRate = SB_DATA_BITRATE;
  bool serialSet = false;
  uint8_t lastAbort = 0;
  uint32_t restart[4] = {};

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
