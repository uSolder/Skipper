/*
 * Skipper bus manager: give the declared modules their node IDs.
 *
 * Module i (in declaration order) gets node ID 2 + i; the manager is 1.
 *
 *  1. Reset communication on all nodes; each sends a boot-up message.
 *  2. Check the serial number (1018h:4) at each declared ID.
 *  3. Any other node with an ID is switched to unconfigured over LSS. If it
 *     isn't declared at all, that is stored, so it stays out of the way.
 *  4. If a declared module is still missing, LSS fastscan finds the
 *     unconfigured nodes; declared ones get their ID, stored.
 *  5. Start the declared modules.
 *
 * When everything is already in place this is steps 1, 2 and 5 only.
 */
#include "sb_internal.h"

#define BOOT_WAIT_MS 300

static bool read_identity(sb_node_t *m, uint8_t id, uint32_t identity[4])
{
  for (uint8_t sub = 1; sub <= 4; sub++) {
    uint8_t data[4];
    uint32_t length = 0;
    if (sb_read(m, id, 0x1018, sub, data, sizeof(data), &length) != SB_ABORT_NONE || length != 4) {
      return false;
    }
    identity[sub - 1] = sb_get32(data);
  }
  return true;
}

/* Present: sent a boot-up or heartbeat since `since`. Nodes with the
 * heartbeat switched off still send the boot-up message. */
static bool present(sb_node_t *m, uint8_t id, uint32_t since)
{
#if SB_HEARTBEAT_WATCH
  return m->remote_state[id] != SB_STATE_OFFLINE
         || (m->remote_last[id] != 0 && (int32_t)(m->remote_last[id] - since) >= 0);
#else
  (void)since;
  return sb_remote_state(m, id) != SB_STATE_OFFLINE;
#endif
}

static int declared_index(sb_bus_module_t *modules, int count, uint32_t board_id)
{
  for (int i = 0; i < count; i++) {
    if (modules[i].board_id == board_id) {
      return i;
    }
  }
  return -1;
}

static void wait_for_bootup(sb_node_t *m, sb_bus_module_t *modules, int count)
{
  uint32_t start = sb_now(m);
  while (sb_now(m) - start < BOOT_WAIT_MS) {
    bool all = true;
    for (int i = 0; i < count; i++) {
      if (modules[i].found && sb_remote_state(m, modules[i].node_id) == SB_STATE_OFFLINE) {
        all = false;
      }
    }
    if (all) {
      return;
    }
    sb_idle(m);
  }
}

int sb_bus_assign(sb_node_t *m, sb_bus_module_t *modules, int count)
{
  static uint32_t found[127][4];

  if (count > 126) {
    count = 126;
  }
  for (int i = 0; i < count; i++) {
    modules[i].node_id = (uint8_t)(2 + i);
    modules[i].found = false;
  }

  /* 1 */
  uint32_t reset_time = sb_now(m);
  sb_nmt(m, SB_NMT_RESET_COMMUNICATION, SB_ALL_NODES);
  sb_wait(m, BOOT_WAIT_MS);

  /* 2 */
  for (int i = 0; i < count; i++) {
    uint32_t identity[4];
    if (present(m, modules[i].node_id, reset_time) && read_identity(m, modules[i].node_id, identity)
        && identity[3] == modules[i].board_id) {
      memcpy(modules[i].identity, identity, sizeof(identity));
      modules[i].found = true;
    }
  }

  /* 3 */
  bool clear_all = false;
#if SB_HEARTBEAT_WATCH
  for (int id = 1; id < 128; id++) {
    int i = id - 2;
    if ((i >= 0 && i < count && modules[i].found) || !present(m, (uint8_t)id, reset_time)) {
      continue;
    }
    if (id == m->node_id) {
      clear_all = true;   /* someone else has our ID: we can't talk to it */
      continue;
    }
    uint32_t identity[4];
    if (!read_identity(m, (uint8_t)id, identity) || !sb_lss_switch_selective(m, identity)) {
      continue;           /* no LSS: an ID fixed in its firmware */
    }
    sb_lss_set_node_id(m, SB_UNCONFIGURED);
    if (declared_index(modules, count, identity[3]) < 0) {
      sb_lss_store(m);
    }
    sb_lss_switch_global(m, false);
  }
#endif
  if (clear_all) {
    sb_lss_switch_global(m, true);
    sb_lss_set_node_id(m, SB_UNCONFIGURED);
    sb_lss_switch_global(m, false);
    for (int i = 0; i < count; i++) {
      modules[i].found = false;
    }
  }

  /* 4 */
  bool missing = false;
  for (int i = 0; i < count; i++) {
    missing |= !modules[i].found;
  }
  if (missing) {
    sb_wait(m, 5);
    /* Each node found stays in configuration state, so the next scan
     * skips it. */
    int total = 0;
    while (total < 127 && sb_lss_fastscan(m, found[total])) {
      total++;
    }
    sb_lss_switch_global(m, false);

    for (int k = 0; k < total; k++) {
      int i = declared_index(modules, count, found[k][3]);
      bool assign = i >= 0 && !modules[i].found;
      if (!assign && !clear_all) {
        continue;         /* already unconfigured: leave it alone */
      }
      if (!sb_lss_switch_selective(m, found[k])) {
        continue;
      }
      if (assign) {
        modules[i].found = true;
        memcpy(modules[i].identity, found[k], sizeof(found[k]));
        sb_lss_set_node_id(m, modules[i].node_id);
      }
      sb_lss_store(m);
      sb_lss_switch_global(m, false);   /* the node takes its new ID now */
    }
    wait_for_bootup(m, modules, count);
  }

  /* 5 */
  int online = 0;
  for (int i = 0; i < count; i++) {
    if (modules[i].found) {
      sb_nmt(m, SB_NMT_START, modules[i].node_id);
      online++;
    }
  }
  sb_wait(m, 2);
  return online;
}
