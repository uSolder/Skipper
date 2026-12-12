#include "SkipperBus.h"

SkipperBusClass SkipperBus;

// ---- Module ------------------------------------------------------------------

SkipperBusModule::SkipperBusModule(uint32_t boardId)
{
  memset(&info, 0, sizeof(info));
  info.board_id = boardId;
  SkipperBus.add(this);
}

bool SkipperBusModule::online() const
{
  return info.found && Bus.online(info.node_id);
}

bool SkipperBusModule::addLink(bool transmit, uint8_t pdo, volatile void *data, uint8_t size, uint32_t intervalMs,
                               void (*callback)())
{
  if (pdo < 1 || pdo > 4 || linkCount >= maxLinks || findLink(transmit, pdo) >= 0) {
    return false;
  }
  uint8_t slot = SkipperBus.takeSlot(transmit);
  if (slot == 0) {
    return false;   // the manager has no PDOs left
  }
  sb_node_t *core = Bus.core();
  bool ok = transmit ? sb_tpdo(core, slot, data, size, (uint16_t)intervalMs)
                     : sb_rpdo(core, slot, data, size, callback);
  if (!ok) {
    return false;
  }
  links[linkCount++] = { transmit, pdo, slot };
  connect();
  return true;
}

// Point the manager's PDOs at this module's node ID (off until it's found).
void SkipperBusModule::connect()
{
  for (int i = 0; i < linkCount; i++) {
    const Link &l = links[i];
    uint32_t cob = SB_COB_INVALID;
    if (info.found) {
      // The module's TPDO n is what we receive; its RPDO n is what we send.
      cob = (l.transmit ? SB_COB_RPDO(l.pdo) : SB_COB_TPDO(l.pdo)) + info.node_id;
    }
    sb_set_pdo_cob(Bus.core(), l.transmit, l.slot, cob);
  }
}

int SkipperBusModule::findLink(bool transmit, uint8_t pdo)
{
  for (int i = 0; i < linkCount; i++) {
    if (links[i].transmit == transmit && links[i].pdo == pdo) {
      return i;
    }
  }
  return -1;
}

bool SkipperBusModule::send(uint8_t pdo)
{
  int i = findLink(true, pdo);
  return i >= 0 && Bus.sendPDO(links[i].slot);
}

bool SkipperBusModule::updated(uint8_t pdo)
{
  int i = findLink(false, pdo);
  return i >= 0 && Bus.updated(links[i].slot);
}

uint32_t SkipperBusModule::age(uint8_t pdo)
{
  int i = findLink(false, pdo);
  return i >= 0 ? Bus.age(links[i].slot) : 0xFFFFFFFF;
}

// ---- Bus ------------------------------------------------------------------------

void SkipperBusClass::add(SkipperBusModule *module)
{
  if (count >= SKIPPER_BUS_MAX_MODULES) {
    return;
  }
  // Keep declaration order: it decides the node IDs.
  if (last == nullptr) {
    first = module;
  } else {
    last->next = module;
  }
  last = module;
  count++;
}

SkipperBusModule *SkipperBusClass::module(int i)
{
  SkipperBusModule *m = first;
  while (m != nullptr && i-- > 0) {
    m = m->next;
  }
  return m;
}

uint8_t SkipperBusClass::takeSlot(bool transmit)
{
  uint8_t &next = transmit ? nextTransmitSlot : nextReceiveSlot;
  return next >= 1 ? next-- : 0;
}

int SkipperBusClass::begin()
{
  if (!Bus.beginManager()) {
    return 0;
  }

  static sb_bus_module_t list[SKIPPER_BUS_MAX_MODULES];
  int n = 0;
  for (SkipperBusModule *m = first; m != nullptr; m = m->next) {
    list[n++] = m->info;
  }

  int found = sb_bus_find(Bus.core(), list, n);

  n = 0;
  noInterrupts();   // nodeState() may run meanwhile
  for (SkipperBusModule *m = first; m != nullptr; m = m->next) {
    m->info = list[n++];
    m->connect();
    if (m->info.found) {
      Bus.keepStarted(m->info.node_id);   // start it again if it reboots
    }
  }
  interrupts();
  Bus.onNodeState(nodeState);
  return found;
}

// A node booted: if it is a declared module, maybe one that came late or
// claimed another node ID, point its PDOs at it. Bus then starts it.
void SkipperBusClass::nodeState(uint8_t id, uint8_t state)
{
  if (state != SB_STATE_BOOTUP) {
    return;
  }
  uint32_t serial = Bus.nodeSerial(id);
  for (SkipperBusModule *m = SkipperBus.first; m != nullptr; m = m->next) {
    sb_bus_module_t &info = m->info;
    bool ours = serial != 0 && info.board_id == serial;
    if (ours && (!info.found || info.node_id != id)) {
      if (info.found) {
        Bus.keepStarted(info.node_id, false);
      }
      info.node_id = id;
      info.found = true;
      m->connect();
      Bus.keepStarted(id);
    } else if (!ours && info.found && info.node_id == id) {
      // Another board has this module's old ID: the module moved, or left.
      Bus.keepStarted(id, false);
      info.found = false;
      m->connect();
    }
  }
}
