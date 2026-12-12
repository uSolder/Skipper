/*
 * SkipperBusCore - the Skipper bus protocol for the uSolder Skipper.
 *
 * The protocol work happens in the core (core/), run from the SysTick
 * interrupt every millisecond, so heartbeats and PDOs keep going while
 * loop() is busy or in delay(). Frames arrive through the FDCAN interrupt
 * (port/sb_stm32h5.c).
 */
#include "SkipperBusCore.h"
#include "port/sb_stm32h5.h"

SkipperBusCore Bus;

static volatile bool processing = false;

static uint32_t port_millis(void *)
{
  return HAL_GetTick();
}

static void port_reset(void *)
{
  NVIC_SystemReset();
}

static void on_frame(sb_node_t *, const sb_frame_t *frame)
{
  Bus.handleFrame(frame);
}

static void on_emcy(sb_node_t *, uint8_t id, const sb_emcy_t *e)
{
  Bus.handleEmergency(id, e);
}

static void on_remote_state(sb_node_t *, uint8_t id, uint8_t state)
{
  Bus.handleRemoteState(id, state);
}

void SkipperBusCore::init()
{
  if (initialized) {
    return;
  }
  sb_port_t port = {};
  sb_h5_port(&port);
  port.millis = port_millis;
  port.reset = port_reset;
  port.process_while_waiting = false;   // SysTick runs sb_process()
  sb_init(&node, &port);
  sb_set_identity(&node, SB_VENDOR_ID_DEFAULT, SKIPPER_PRODUCT_CODE, SKIPPER_REVISION, 0);
  node.on_frame = on_frame;
  node.on_emcy = on_emcy;
  node.on_remote_state = on_remote_state;
  initialized = true;
}

// ---- Before begin() ----------------------------------------------------------

void SkipperBusCore::identity(uint32_t productCode, uint32_t revision)
{
  init();
  node.identity[1] = productCode;
  node.identity[2] = revision;
}

void SkipperBusCore::vendorId(uint32_t id)
{
  init();
  node.identity[0] = id;
}

void SkipperBusCore::serialNumber(uint32_t serial)
{
  init();
  node.identity[3] = serial;
  serialSet = true;
}

uint32_t SkipperBusCore::serialNumber()
{
  init();
  return serialSet ? node.identity[3] : sb_h5_serial();
}

void SkipperBusCore::autoStart(bool on)
{
  init();
  node.auto_start = on;
}

// ---- Start -----------------------------------------------------------------------

// The core starts the controller in sb_start(): at bitRate (an index into
// sb_bitrates), or -1 after searching for the bus's rate.
void SkipperBusCore::startController(int bitRate)
{
  init();
  end();
  if (!serialSet) {
    node.identity[3] = sb_h5_serial();
  }
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();   // TIM5 runs at twice PCLK1 if APB1 is divided
  node.port.ticks_hz = pclk1 == HAL_RCC_GetHCLKFreq() ? pclk1 : 2 * pclk1;
  node.time.producer = false;
  __HAL_RCC_FDCAN_CLK_ENABLE();
  pinmap_pinout(digitalPinToPinName(PIN_CAN_TX), PinMap_CAN_TD);
  pinmap_pinout(digitalPinToPinName(PIN_CAN_RX), PinMap_CAN_RD);
  sb_h5_begin(&node, HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN));
  sb_set_bitrate(&node, bitRate);
  running = true;
}

bool SkipperBusCore::begin()
{
  startController(-1);
  sb_start(&node, 0);
  applyTimeSource();
  processing = true;
  return true;
}

bool SkipperBusCore::begin(uint8_t nodeId)
{
  if (nodeId < 1 || nodeId > 127) {
    return false;
  }
  startController(-1);
  sb_start(&node, nodeId);
  applyTimeSource();
  processing = true;
  return true;
}

bool SkipperBusCore::beginManager()
{
  init();
  node.auto_start = true;
  startController(-1);   // finds the bus's rate like every other node
  sb_start(&node, SB_MANAGER_ID);
  if (!timeSourceSet) {
    timePriority = SB_TIME_PRIORITY_MANAGER;   // SYNC and bus time unless a better clock is there
  }
  applyTimeSource();
  processing = true;
  return true;
}

bool SkipperBusCore::setBusRate(uint32_t nominal, uint32_t data)
{
  int index = sb_bitrate_find(nominal, data);
  if (!running || index < 0) {
    return false;
  }
  return sb_bitrate_request(&node, index);
}

bool SkipperBusCore::beginSniffer(bool acknowledge)
{
  startController(-1);
  sb_start_sniffer(&node, !acknowledge);
  processing = true;
  return true;
}

void SkipperBusCore::end()
{
  processing = false;
  if (running) {
    sb_h5_end();
    running = false;
  }
  node.started = false;
}

uint64_t SkipperBusCore::micros()
{
  return sb_time_micros(&node);
}

uint64_t SkipperBusCore::nanos()
{
  return sb_time_ns(&node);
}

bool SkipperBusCore::timeSynced()
{
  return sb_time_synced(&node);
}

static void on_time_step(sb_node_t *, int64_t step)
{
  Bus.handleTimeStep(step);
}

void SkipperBusCore::handleTimeStep(int64_t step)
{
  if (timeStepCallback != nullptr) {
    timeStepCallback(step / 1000);
  }
}

void SkipperBusCore::applyTimeSource()
{
  node.on_time_step = on_time_step;
  sb_time_source(&node, timePriority, timeClass, timeAccuracy);
}

void SkipperBusCore::timeSource(uint8_t priority, uint8_t clockClass, float ppm)
{
  init();
  timeSourceSet = true;
  timePriority = priority;
  timeClass = clockClass;
  float accuracy = ppm * 100.0f + 0.5f;
  timeAccuracy = accuracy < 0 ? 0 : accuracy > 65535.0f ? 65535 : (uint16_t)accuracy;
  if (running) {
    applyTimeSource();
  }
}

bool SkipperBusCore::timeProducer()
{
  return sb_time_producing(&node);
}

bool SkipperBusCore::setTime(uint64_t busMicros)
{
  return sb_time_set(&node, busMicros * 1000u);
}

void SkipperBusCore::onTimeStep(void (*callback)(int64_t step))
{
  timeStepCallback = callback;
}

uint32_t SkipperBusCore::timeSinceSync()
{
  return sb_time_since_sync(&node);
}

// Timer times are whole micros, so ns / 1000 is exact: shift out the 8 and
// multiply by the inverse of 125 (mod 2^64). Much quicker than a division,
// and it runs before the sketch's callback.
static SB_RAM_CODE void callMicros(uint64_t busNs, void *callback)
{
  reinterpret_cast<void (*)(uint64_t)>(callback)((busNs >> 3) * 0x1CAC083126E978D5ULL);
}

int SkipperBusCore::at(uint64_t busMicros, void (*callback)(uint64_t time))
{
  if (callback == nullptr) {
    return -1;
  }
  return sb_timer_at(&node, busMicros * 1000u, callMicros, reinterpret_cast<void *>(callback));
}

int SkipperBusCore::every(uint32_t periodMicros, uint64_t startMicros, void (*callback)(uint64_t time))
{
  if (callback == nullptr) {
    return -1;
  }
  return sb_timer_every(&node, (uint64_t)periodMicros * 1000u, startMicros * 1000u, callMicros,
                        reinterpret_cast<void *>(callback));
}

void SkipperBusCore::cancel(int timer)
{
  sb_timer_cancel(&node, timer);
}

uint8_t SkipperBusCore::nodeId()
{
  return node.node_id;
}

uint8_t SkipperBusCore::state()
{
  return node.state;
}

bool SkipperBusCore::operational()
{
  return node.state == SB_STATE_OPERATIONAL;
}

uint32_t SkipperBusCore::bitRate()
{
  int index = sb_bitrate(&node);
  return running && index >= 0 ? sb_bitrates[index].nominal : 0;
}

uint32_t SkipperBusCore::dataBitRate()
{
  int index = sb_bitrate(&node);
  return running && index >= 0 ? sb_bitrates[index].data : 0;
}

// ---- PDOs ----------------------------------------------------------------------------

bool SkipperBusCore::sendPDO(uint8_t pdo)
{
  return sb_tpdo_send(&node, pdo);
}

bool SkipperBusCore::transmitPDOId(uint8_t pdo, uint32_t canId)
{
  return sb_set_pdo_cob(&node, true, pdo, canId);
}

bool SkipperBusCore::receivePDOId(uint8_t pdo, uint32_t canId)
{
  return sb_set_pdo_cob(&node, false, pdo, canId);
}

bool SkipperBusCore::updated(uint8_t pdo)
{
  if (pdo < 1 || pdo > SB_MAX_PDO || !node.rpdo[pdo - 1].updated) {
    return false;
  }
  node.rpdo[pdo - 1].updated = 0;
  return true;
}

uint32_t SkipperBusCore::age(uint8_t pdo)
{
  if (pdo < 1 || pdo > SB_MAX_PDO || !node.rpdo[pdo - 1].seen) {
    return 0xFFFFFFFF;
  }
  return millis() - node.rpdo[pdo - 1].last_rx;
}

// ---- Emergencies -----------------------------------------------------------------------

bool SkipperBusCore::emergency(uint16_t code, uint32_t info)
{
  return sb_emcy(&node, code, info);
}

bool SkipperBusCore::clearEmergency(uint32_t info)
{
  return sb_emcy_clear(&node, info);
}

void SkipperBusCore::handleEmergency(uint8_t id, const sb_emcy_t *e)
{
  int next = (emergencyHead + 1) % emergencySize;
  if (next == emergencyTail) {
    return;
  }
  BusEmergency &slot = emergencies[emergencyHead];
  slot.node = id;
  slot.code = e->code;
  slot.errorRegister = e->error_register;
  slot.active = e->code != SB_EMCY_RESET;
  slot.info = (uint32_t)e->info[0] | ((uint32_t)e->info[1] << 8) | ((uint32_t)e->info[2] << 16)
            | ((uint32_t)e->info[3] << 24);
  emergencyHead = next;
}

int SkipperBusCore::emergencyAvailable()
{
  return (emergencyHead - emergencyTail + emergencySize) % emergencySize;
}

BusEmergency SkipperBusCore::readEmergency()
{
  BusEmergency e;
  if (emergencyHead != emergencyTail) {
    e = emergencies[emergencyTail];
    emergencyTail = (emergencyTail + 1) % emergencySize;
  }
  return e;
}

bool SkipperBusCore::save()
{
  return sb_save(&node);
}

// ---- Manager -----------------------------------------------------------------------------

bool SkipperBusCore::start(uint8_t target)
{
  return sb_nmt(&node, SB_NMT_START, target);
}

bool SkipperBusCore::stop(uint8_t target)
{
  return sb_nmt(&node, SB_NMT_STOP, target);
}

bool SkipperBusCore::preOperational(uint8_t target)
{
  return sb_nmt(&node, SB_NMT_PRE_OPERATIONAL, target);
}

bool SkipperBusCore::resetNode(uint8_t target)
{
  return sb_nmt(&node, SB_NMT_RESET_NODE, target);
}

bool SkipperBusCore::resetCommunication(uint8_t target)
{
  return sb_nmt(&node, SB_NMT_RESET_COMMUNICATION, target);
}

bool SkipperBusCore::online(uint8_t target)
{
  return sb_remote_state(&node, target) != SB_STATE_OFFLINE;
}

uint8_t SkipperBusCore::nodeState(uint8_t target)
{
  return sb_remote_state(&node, target);
}

void SkipperBusCore::keepStarted(uint8_t target, bool on)
{
  if (target < 1 || target > 127) {
    return;
  }
  uint32_t bit = 1UL << (target % 32);
  if (on) {
    restart[target / 32] |= bit;
  } else {
    restart[target / 32] &= ~bit;
  }
}

uint8_t SkipperBusCore::findNode(uint32_t serial)
{
  return sb_find_node(&node, serial);
}

uint32_t SkipperBusCore::nodeSerial(uint8_t target)
{
  if (target == node.node_id) {
    return node.identity[3];
  }
  return target >= 1 && target <= 127 && sb_remote_state(&node, target) != SB_STATE_OFFLINE
           ? node.remote_serial[target] : 0;
}

void SkipperBusCore::onNodeState(void (*callback)(uint8_t node, uint8_t state))
{
  nodeStateCallback = callback;
}

void SkipperBusCore::handleRemoteState(uint8_t id, uint8_t state)
{
  if (nodeStateCallback != nullptr) {
    nodeStateCallback(id, state);   // first: it may ask for keepStarted()
  }
  if (state == SB_STATE_BOOTUP && (restart[id / 32] & (1UL << (id % 32)))) {
    sb_nmt(&node, SB_NMT_START, id);
  }
}

long SkipperBusCore::readBytes(uint8_t target, uint16_t index, uint8_t sub, void *buffer, size_t size)
{
  uint32_t length = 0;
  lastAbort = sb_read(&node, target, index, sub, buffer, size, &length);
  return lastAbort == SB_ABORT_NONE ? (long)length : -1;
}

bool SkipperBusCore::writeBytes(uint8_t target, uint16_t index, uint8_t sub, const void *data, size_t length)
{
  lastAbort = sb_write(&node, target, index, sub, data, length, SB_TYPE_UNKNOWN);
  return lastAbort == SB_ABORT_NONE;
}

uint8_t SkipperBusCore::lastError()
{
  return lastAbort;
}

// ---- Raw CAN -------------------------------------------------------------------------------

bool SkipperBusCore::send(uint32_t id, const uint8_t *data, uint8_t length)
{
  sb_frame_t f = {};
  if (length > 64 || (length > 0 && data == nullptr)) {
    return false;
  }
  f.id = id;
  f.length = length;
  memcpy(f.data, data, length);
  return sb_send(&node, &f);
}

bool SkipperBusCore::sendExtended(uint32_t id, const uint8_t *data, uint8_t length)
{
  sb_frame_t f = {};
  if (length > 64 || (length > 0 && data == nullptr)) {
    return false;
  }
  f.id = id;
  f.extended = 1;
  f.length = length;
  memcpy(f.data, data, length);
  return sb_send(&node, &f);
}

void SkipperBusCore::handleFrame(const sb_frame_t *frame)
{
  int next = (head + 1) % bufferSize;
  if (next == tail) {
    dropped++;
    return;
  }
  CanMessage &m = buffer[head];
  m.id = frame->id;
  m.extended = frame->extended;
  m.fd = true;
  m.length = frame->length;
  memcpy(m.data, frame->data, frame->length);
  head = next;
}

int SkipperBusCore::available()
{
  return (head - tail + bufferSize) % bufferSize;
}

CanMessage SkipperBusCore::read()
{
  CanMessage m;
  if (head != tail) {
    m = buffer[tail];
    tail = (tail + 1) % bufferSize;
  }
  return m;
}

uint32_t SkipperBusCore::droppedMessages()
{
  return dropped + node.rx_dropped;
}

// STM32duino calls this from the SysTick interrupt every millisecond.
extern "C" void HAL_SYSTICK_Callback(void)
{
  if (processing) {
    sb_process(Bus.core());
  }
}
