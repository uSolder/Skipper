/*
 * Skipper bus manager: find the declared modules by board ID.
 *
 * Every node claims its own node ID and sends its identity in each
 * heartbeat, so finding a module is waiting for its heartbeat:
 *
 *  1. Wait until every declared board ID has been heard, or until a module
 *     that is starting up has had time to claim its ID.
 *  2. Read the identity (1018h) of each one found.
 *  3. Start them.
 *
 * Modules that turn up later, or claim another ID, are the application's
 * to follow (SkipperBus does, from their boot-up messages).
 */
#include "sb_internal.h"

/* A module that starts with the manager listens before it claims, then
 * sends its boot-up message. */
#define FIND_WAIT_MS ((uint32_t)SB_CLAIM_LISTEN_MS + 64u + 2u * SB_HEARTBEAT_MS + 50u)
/* Modules looking for the bit rate first take up to one round of the table.
 * They only need to look if the bus isn't at the default rate, where new
 * modules start. */
#define SEARCH_WAIT_MS ((uint32_t)SB_BITRATE_COUNT * SB_BITRATE_LISTEN_MS)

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

int sb_bus_find(sb_node_t *m, sb_bus_module_t *modules, int count)
{
  /* The manager finds the bit rate first, like everyone: at most a round
   * of the table and the random extra on a quiet bus. */
  uint32_t searching = sb_now(m);
  while (m->rate.searching && sb_now(m) - searching < SEARCH_WAIT_MS + 600u) {
    sb_idle(m);
  }

  /* 1 */
  uint32_t wait = FIND_WAIT_MS;
  if (m->rate.index != 0 || m->rate.changed) {
    wait += SEARCH_WAIT_MS;
  }
  uint32_t start = sb_now(m);
  for (;;) {
    bool all = true;
    for (int i = 0; i < count; i++) {
      modules[i].node_id = sb_find_node(m, modules[i].board_id);
      all &= modules[i].node_id != 0;
    }
    if (all || sb_now(m) - start >= wait) {
      break;
    }
    sb_idle(m);
  }

  /* 2, 3 */
  int online = 0;
  for (int i = 0; i < count; i++) {
    sb_bus_module_t *module = &modules[i];
    module->found = module->node_id != 0 && read_identity(m, module->node_id, module->identity)
                    && module->identity[3] == module->board_id;
    if (!module->found) {
      module->node_id = 0;
      continue;
    }
    sb_nmt(m, SB_NMT_START, module->node_id);
    online++;
  }
  sb_wait(m, 2);
  return online;
}
