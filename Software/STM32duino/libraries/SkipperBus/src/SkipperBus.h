/*
 * SkipperBus - modules on the Skipper bus, picked by the board ID printed
 * on them. The Skipper is the bus manager.
 *
 *   SkipperBusModule sensor(0x1234ABCD);   // board ID on the module
 *
 *   void setup() {
 *     sensor.receive(1, reading);           // the module's PDO 1 -> reading
 *     SkipperBus.begin();                   // find the modules, start them
 *   }
 *
 * Modules get node IDs 2, 3, 4 ... in the order they are declared. Modules
 * on the bus that aren't declared are left without a node ID.
 *
 * Built on SkipperBusCore; Bus.* is there for anything not covered.
 */
#pragma once

#include <SkipperBusCore.h>

// ---- Skipper bus profile -----------------------------------------------------

#define SKIPPER_BUS_VENDOR_ID       SB_VENDOR_ID_DEFAULT   // placeholder vendor ID
#define SKIPPER_BUS_NOMINAL_BITRATE SB_NOMINAL_BITRATE      // 500 kbit/s
#define SKIPPER_BUS_DATA_BITRATE    SB_DATA_BITRATE         // 5 Mbit/s
#define SKIPPER_BUS_HEARTBEAT_MS    SB_HEARTBEAT_MS         // 100 ms
#define SKIPPER_BUS_OBJECTS_FIRST   0x2000                  // module objects
#define SKIPPER_BUS_OBJECTS_LAST    0x5FFF
#define SKIPPER_BUS_MANAGER_ID      SB_MANAGER_ID           // the Skipper running SkipperBus
#define SKIPPER_BUS_FIRST_MODULE_ID 2
#define SKIPPER_BUS_MAX_MODULES     32

class SkipperBusModule {
public:
  explicit SkipperBusModule(uint32_t boardId);

  uint32_t boardId() const { return info.board_id; }
  bool found() const { return info.found; }            // found by SkipperBus.begin()
  uint8_t nodeId() const { return info.found ? info.node_id : 0; }
  bool online() const;                                  // heartbeat seen lately
  uint32_t vendorId() const { return info.identity[0]; }
  uint32_t productCode() const { return info.identity[1]; }
  uint32_t revision() const { return info.identity[2]; }

  // Read or write one of the module's values (waits for the answer).
  template <typename T>
  bool read(uint16_t index, uint8_t sub, T &value)
  {
    return found() && Bus.read(nodeId(), index, sub, value);
  }
  template <typename T>
  bool write(uint16_t index, uint8_t sub, const T &value)
  {
    return found() && Bus.write(nodeId(), index, sub, value);
  }

  // What the module sends as its PDO n (1-4) is copied into `variable`.
  template <typename T>
  bool receive(uint8_t pdo, volatile T &variable, void (*callback)() = nullptr)
  {
    static_assert(sizeof(T) <= 64, "a PDO carries at most 64 bytes");
    return addLink(false, pdo, &variable, sizeof(T), 0, callback);
  }
  // `variable` goes to the module's PDO n (1-4) every intervalMs
  // (0: only when send(n) is called).
  template <typename T>
  bool send(uint8_t pdo, volatile T &variable, uint32_t intervalMs = 0)
  {
    static_assert(sizeof(T) <= 64, "a PDO carries at most 64 bytes");
    return addLink(true, pdo, &variable, sizeof(T), intervalMs, nullptr);
  }
  bool send(uint8_t pdo);

  // True once after receive() PDO n got new data; ms since the last one.
  bool updated(uint8_t pdo);
  uint32_t age(uint8_t pdo);

  // Internal.
  sb_bus_module_t info;
  SkipperBusModule *next = nullptr;
  void connect();

private:
  struct Link {
    bool transmit;
    uint8_t pdo;
    uint8_t slot;   // the manager's own PDO number used for it
  };
  static const int maxLinks = 4;
  Link links[maxLinks];
  int linkCount = 0;
  bool addLink(bool transmit, uint8_t pdo, volatile void *data, uint8_t size, uint32_t intervalMs,
               void (*callback)());
  int findLink(bool transmit, uint8_t pdo);
};

class SkipperBusClass {
public:
  // Start as the bus manager, give the declared modules their node IDs and
  // start them. Returns how many were found. Takes about 0.3 s when every
  // module already has its ID, longer when IDs have to be handed out.
  int begin();

  int moduleCount() { return count; }
  SkipperBusModule *module(int i);

  // Internal.
  void add(SkipperBusModule *module);
  uint8_t takeSlot(bool transmit);

private:
  SkipperBusModule *first = nullptr;
  SkipperBusModule *last = nullptr;
  int count = 0;
  uint8_t nextTransmitSlot = SB_MAX_PDO;   // handed out from the top down
  uint8_t nextReceiveSlot = SB_MAX_PDO;
};

extern SkipperBusClass SkipperBus;
