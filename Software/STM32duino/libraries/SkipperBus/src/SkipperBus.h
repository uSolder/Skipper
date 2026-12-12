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
 * Every board claims its own node ID (2-127); SkipperBus finds the declared
 * modules by board ID, whatever ID they have. Modules on the bus that
 * aren't declared run as they are; SkipperBus leaves them alone.
 *
 * Built on SkipperBusCore; Bus.* is there for anything not covered.
 */
#pragma once

#include <SkipperBusCore.h>

// ---- Skipper bus profile -----------------------------------------------------

#define SKIPPER_BUS_VENDOR_ID       SB_VENDOR_ID_DEFAULT   // placeholder vendor ID
#define SKIPPER_BUS_HEARTBEAT_MS    SB_HEARTBEAT_MS         // 100 ms
#define SKIPPER_BUS_OBJECTS_FIRST   0x2000                  // module objects
#define SKIPPER_BUS_OBJECTS_LAST    0x5FFF
#define SKIPPER_BUS_MANAGER_ID      SB_MANAGER_ID           // the Skipper running SkipperBus
#define SKIPPER_BUS_FIRST_MODULE_ID SB_FIRST_CLAIM_ID       // modules claim 2-127
#define SKIPPER_BUS_MAX_MODULES     32

class SkipperBusModule {
public:
  explicit SkipperBusModule(uint32_t boardId);

  uint32_t boardId() const { return info.board_id; }
  bool found() const { return info.found; }            // on the bus
  uint8_t nodeId() const { return info.found ? info.node_id : 0; }   // the ID it claimed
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
  // Start as the bus manager, find the declared modules by board ID and
  // start them. Returns how many were found. Takes as long as finding the
  // bit rate and hearing the slowest module: about half a second when the
  // bus is running, up to about 3 s when everything starts together.
  // Modules that turn up later, or move to another node ID, are found and
  // started then. Bus.setBusRate() moves the bus to another bit rate.
  int begin();

  int moduleCount() { return count; }
  SkipperBusModule *module(int i);

  // Internal.
  void add(SkipperBusModule *module);
  uint8_t takeSlot(bool transmit);
  static void nodeState(uint8_t id, uint8_t state);

private:
  SkipperBusModule *first = nullptr;
  SkipperBusModule *last = nullptr;
  int count = 0;
  uint8_t nextTransmitSlot = SB_MAX_PDO;   // handed out from the top down
  uint8_t nextReceiveSlot = SB_MAX_PDO;
};

extern SkipperBusClass SkipperBus;
