/*
 * STM32H5 port for the Skipper bus core. Registers only, no HAL.
 */
#if defined(STM32H5xx) || defined(STM32H523xx) || defined(STM32H533xx)

#include "sb_stm32h5.h"
#include "stm32h5xx.h"
#include <string.h>

/* ---- FDCAN message RAM (fixed layout on the H5, per controller) ---------- */

#define RAM_STD_FILTERS 0x000u   /* 28 x 4 bytes */
#define RAM_EXT_FILTERS 0x070u   /* 8 x 8 bytes */
#define RAM_RX_FIFO0    0x0B0u   /* 3 x 72 bytes */
#define RAM_RX_FIFO1    0x188u
#define RAM_TX_EVENT    0x260u
#define RAM_TX_FIFO     0x278u   /* 3 x 72 bytes */
#define RAM_SIZE        0x350u
#define RAM_ELEMENT     72u

#define ELEMENT_XTD (1UL << 30)
#define ELEMENT_RTR (1UL << 29)
#define ELEMENT_BRS (1UL << 20)
#define ELEMENT_FDF (1UL << 21)
#define ELEMENT_EFC (1UL << 23)          /* TX: store a TX event */
#define ELEMENT_MM_STAMP (0x5BUL << 24)  /* TX event marker: report with sb_transmitted() */
#define RAM_EVENT_ELEMENT 8u

/* The interrupt runs from RAM: from flash, whether its first instructions
 * are in the cache changes when the time stamp is taken by tens of ns. */
#define RAM_CODE __attribute__((section(".RamFunc"), noinline))

static sb_node_t *active_node;
static sb_node_t *port_node;   /* from sb_h5_begin, for port.bitrate */
static uint32_t port_clock_hz;
static void alarm_start(void);
static bool bit_rate_switch;
static volatile uint32_t bus_off_count;
static volatile bool errors_seen;
static volatile uint32_t unheard_count;   /* frames cancelled for want of an acknowledge */

static const uint8_t dlc_bytes[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };

static uint32_t length_to_dlc(uint8_t length)
{
  for (uint32_t dlc = 0; dlc < 16; dlc++) {
    if (dlc_bytes[dlc] >= length) {
      return dlc;
    }
  }
  return 15;
}

typedef struct {
  uint32_t prescaler, seg1, seg2;
} timing_t;

/* Exact bit rate, as many time quanta as allowed, sample point near
 * sample_point (per mille). */
static bool find_timing(uint32_t clock, uint32_t rate, uint32_t max_prescaler, uint32_t max_seg1, uint32_t max_seg2,
                        uint32_t sample_point, timing_t *t)
{
  if (rate == 0) {
    return false;
  }
  for (uint32_t prescaler = 1; prescaler <= max_prescaler; prescaler++) {
    if (clock % (prescaler * rate) != 0) {
      continue;
    }
    uint32_t quanta = clock / (prescaler * rate);
    if (quanta < 4 || quanta > 1 + max_seg1 + max_seg2) {
      continue;
    }
    uint32_t seg2 = (quanta * (1000 - sample_point) + 500) / 1000;
    if (seg2 < 1) seg2 = 1;
    if (seg2 > max_seg2) seg2 = max_seg2;
    uint32_t seg1 = quanta - 1 - seg2;
    if (seg1 < 1 || seg1 > max_seg1) {
      continue;
    }
    t->prescaler = prescaler;
    t->seg1 = seg1;
    t->seg2 = seg2;
    return true;
  }
  return false;
}

static bool wait_bit(volatile uint32_t *reg, uint32_t mask, bool set)
{
  for (uint32_t i = 0; i < 1000000; i++) {
    if (((*reg & mask) != 0) == set) {
      return true;
    }
  }
  return false;
}

/* PSR's last error codes read as 7 (no change) after each read, so every
 * read goes through here. Stuff, form, bit and CRC errors count; 3 (no
 * acknowledge) only means nobody else is listening.
 *
 * A frame with a bit rate switch reports a missing acknowledge in DLEC.
 *
 * Nobody listening: cancel what is waiting to go. CAN would send the frame
 * again and again with a few recessive bits between tries, and a node
 * joining at a slower bit rate waits for 11 of its own recessive bits
 * before it can take part: it never would, and never acknowledge. */
static RAM_CODE uint32_t read_psr(FDCAN_GlobalTypeDef *can)
{
  uint32_t psr = can->PSR;
  uint32_t lec = (psr & FDCAN_PSR_LEC) >> FDCAN_PSR_LEC_Pos;
  uint32_t dlec = (psr & FDCAN_PSR_DLEC) >> FDCAN_PSR_DLEC_Pos;
  if ((lec != 0 && lec != 3 && lec != 7) || (dlec != 0 && dlec != 3 && dlec != 7)) {
    errors_seen = true;
  }
  if ((lec == 3 || dlec == 3) && can->TXBRP != 0) {
    can->TXBCR = can->TXBRP;
    unheard_count++;
  }
  return psr;
}

static bool start(sb_node_t *node, uint32_t clock_hz, uint32_t nominal_rate, uint32_t data_rate, uint8_t mode)
{
  timing_t nominal, data = { 1, 1, 1 };
  if (!find_timing(clock_hz, nominal_rate, 512, 256, 128, 875, &nominal)) {
    return false;
  }
  bit_rate_switch = data_rate > nominal_rate;
  if (bit_rate_switch && !find_timing(clock_hz, data_rate, 32, 32, 16, 750, &data)) {
    return false;
  }

  sb_h5_end();
  RCC->APB1HENR |= RCC_APB1HENR_FDCANEN;
  (void)RCC->APB1HENR;
  /* From reset: error counts and bus-off from another bit rate don't carry
   * over. Bus-off recovery counts recessive bits at the new rate, and at a
   * wrong one it may never finish. */
  RCC->APB1HRSTR |= RCC_APB1HRSTR_FDCANRST;
  RCC->APB1HRSTR &= ~RCC_APB1HRSTR_FDCANRST;

  FDCAN_GlobalTypeDef *can = FDCAN1;
  can->CCCR &= ~FDCAN_CCCR_CSR;
  if (!wait_bit(&can->CCCR, FDCAN_CCCR_CSA, false)) return false;
  can->CCCR |= FDCAN_CCCR_INIT;
  if (!wait_bit(&can->CCCR, FDCAN_CCCR_INIT, true)) return false;
  can->CCCR |= FDCAN_CCCR_CCE;
  FDCAN_CONFIG->CKDIV = 0;

  uint32_t cccr = can->CCCR;
  cccr &= ~(FDCAN_CCCR_DAR | FDCAN_CCCR_TXP | FDCAN_CCCR_TEST | FDCAN_CCCR_MON | FDCAN_CCCR_ASM | FDCAN_CCCR_BRSE);
  cccr |= FDCAN_CCCR_PXHD | FDCAN_CCCR_FDOE;
  if (bit_rate_switch) cccr |= FDCAN_CCCR_BRSE;
  if (mode == SB_CAN_SILENT) cccr |= FDCAN_CCCR_MON;
  /* Restricted operation: acknowledges valid frames, sends no frames and
   * no error flags, so trying a bit rate never disturbs the bus. */
  if (mode == SB_CAN_LISTEN) cccr |= FDCAN_CCCR_ASM;
  can->CCCR = cccr;

  can->NBTP = ((nominal.seg2 - 1) << FDCAN_NBTP_NSJW_Pos) | ((nominal.seg1 - 1) << FDCAN_NBTP_NTSEG1_Pos)
              | ((nominal.seg2 - 1) << FDCAN_NBTP_NTSEG2_Pos) | ((nominal.prescaler - 1) << FDCAN_NBTP_NBRP_Pos);
  uint32_t dbtp = ((data.seg2 - 1) << FDCAN_DBTP_DSJW_Pos) | ((data.seg1 - 1) << FDCAN_DBTP_DTSEG1_Pos)
                  | ((data.seg2 - 1) << FDCAN_DBTP_DTSEG2_Pos) | ((data.prescaler - 1) << FDCAN_DBTP_DBRP_Pos);
  if (bit_rate_switch && data_rate >= 1000000) {
    /* Fast data phases need the transceiver's loop delay compensated. */
    uint32_t offset = data.prescaler * data.seg1;
    if (offset > 127) offset = 127;
    can->TDCR = offset << FDCAN_TDCR_TDCO_Pos;
    dbtp |= FDCAN_DBTP_TDC;
  }
  can->DBTP = dbtp;

  can->TXBC = 0;   /* TX FIFO mode */
  /* No filters: everything into RX FIFO 0, remote frames rejected. */
  can->RXGFC = FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE;

  volatile uint32_t *ram = (volatile uint32_t *)SRAMCAN_BASE;
  for (uint32_t i = 0; i < RAM_SIZE / 4; i++) {
    ram[i] = 0;
  }

  active_node = node;
  can->IR = 0xFFFFFFFFUL;
  can->IE = FDCAN_IE_RF0NE | FDCAN_IE_TEFNE | FDCAN_IE_BOE;
  can->ILS = 0;
  can->ILE = FDCAN_ILE_EINT0;
  /* Top priority: the interrupt takes the time stamps for bus time. The
   * stack's lock only holds back SysTick (see sb_h5_lock). */
  NVIC_SetPriority(FDCAN1_IT0_IRQn, 0);
  NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
  alarm_start();
  if (TIM5->DIER & TIM_DIER_CC1IE) {
    /* An alarm that came while active_node was NULL was missed: run it. */
    NVIC_SetPendingIRQ(TIM5_IRQn);
  }

  can->CCCR &= ~FDCAN_CCCR_INIT;
  bool ok = wait_bit(&can->CCCR, FDCAN_CCCR_INIT, false);
  read_psr(can);
  errors_seen = false;
  return ok;
}

void sb_h5_begin(sb_node_t *node, uint32_t clock_hz)
{
  port_node = node;
  port_clock_hz = clock_hz;
}

bool sb_h5_bitrate(void *context, uint32_t nominal_rate, uint32_t data_rate, uint8_t mode)
{
  (void)context;
  if (port_node == NULL) {
    return false;
  }
  return start(port_node, port_clock_hz, nominal_rate, data_rate, mode);
}

bool sb_h5_bus_errors(void *context)
{
  (void)context;
  if (active_node == NULL) {
    return false;
  }
  read_psr(FDCAN1);
  bool seen = errors_seen;
  errors_seen = false;
  return seen;
}

void sb_h5_end(void)
{
  if (active_node == NULL) {
    return;
  }
  NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
  FDCAN1->CCCR |= FDCAN_CCCR_INIT;
  wait_bit(&FDCAN1->CCCR, FDCAN_CCCR_INIT, true);
  FDCAN1->IE = 0;
  active_node = NULL;
}

bool sb_h5_send(void *context, const sb_frame_t *f)
{
  (void)context;
  FDCAN_GlobalTypeDef *can = FDCAN1;
  if (active_node == NULL || f->length > 64 || (can->TXFQS & FDCAN_TXFQS_TFQF)) {
    return false;
  }
  if (can->CCCR & FDCAN_CCCR_INIT) {
    return false;   /* bus-off and not back yet */
  }
  uint32_t index = (can->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
  volatile uint32_t *e = (volatile uint32_t *)(SRAMCAN_BASE + RAM_TX_FIFO + index * RAM_ELEMENT);

  uint32_t dlc = length_to_dlc(f->length);
  uint8_t size = dlc_bytes[dlc];
  uint8_t data[64];
  memcpy(data, f->data, f->length);
  memset(&data[f->length], 0, size - f->length);   /* pad with zeros */

  e[0] = f->extended ? (ELEMENT_XTD | (f->id & 0x1FFFFFFFUL)) : ((f->id & 0x7FFUL) << 18);
  e[1] = (dlc << 16) | ELEMENT_FDF | (bit_rate_switch ? ELEMENT_BRS : 0)
         | ((f->flags & SB_FRAME_STAMP) ? (ELEMENT_EFC | ELEMENT_MM_STAMP) : 0);
  for (uint32_t i = 0; i < size; i += 4) {
    e[2 + i / 4] = (uint32_t)data[i] | ((uint32_t)data[i + 1] << 8) | ((uint32_t)data[i + 2] << 16)
                   | ((uint32_t)data[i + 3] << 24);
  }
  can->TXBAR = 1UL << index;
  return true;
}

RAM_CODE void sb_h5_irq(void)
{
  /* First thing: when the frame was received or sent, as near as we get. */
  uint32_t stamp = TIM5->CNT;
  FDCAN_GlobalTypeDef *can = FDCAN1;
  uint32_t ir = can->IR;
  can->IR = ir;

  /* A TX event that came in after the stamp waits for the next interrupt,
   * which stamps it again. */
  while ((ir & FDCAN_IR_TEFN) && (can->TXEFS & FDCAN_TXEFS_EFFL)) {
    uint32_t index = (can->TXEFS & FDCAN_TXEFS_EFGI) >> FDCAN_TXEFS_EFGI_Pos;
    volatile const uint32_t *e = (volatile const uint32_t *)(SRAMCAN_BASE + RAM_TX_EVENT + index * RAM_EVENT_ELEMENT);
    if ((e[1] & (0xFFUL << 24)) == ELEMENT_MM_STAMP && active_node != NULL) {
      sb_transmitted(active_node, stamp);
    }
    can->TXEFA = index;
  }

  /* The stamp fits a frame only if it was the one and only frame that
   * brought us here. */
  bool fresh = (ir & FDCAN_IR_RF0N) && (can->RXF0S & FDCAN_RXF0S_F0FL) == 1;

  if ((read_psr(can) & FDCAN_PSR_BO) && (can->CCCR & FDCAN_CCCR_INIT)) {
    /* Bus-off: start again. The controller waits 128 x 11 recessive bits. */
    can->CCCR &= ~FDCAN_CCCR_INIT;
    bus_off_count++;
  }

  while (can->RXF0S & FDCAN_RXF0S_F0FL) {
    uint32_t index = (can->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
    volatile const uint32_t *e = (volatile const uint32_t *)(SRAMCAN_BASE + RAM_RX_FIFO0 + index * RAM_ELEMENT);
    uint32_t w0 = e[0], w1 = e[1];
    if (!(w0 & ELEMENT_RTR) && active_node != NULL) {
      sb_frame_t f;
      f.flags = fresh ? SB_FRAME_STAMP : 0;
      f.stamp = stamp;
      f.extended = (w0 & ELEMENT_XTD) ? 1 : 0;
      f.id = f.extended ? (w0 & 0x1FFFFFFFUL) : ((w0 >> 18) & 0x7FFUL);
      f.length = dlc_bytes[(w1 >> 16) & 0x0F];
      for (uint32_t i = 0; i < f.length; i += 4) {
        uint32_t w = e[2 + i / 4];
        f.data[i] = (uint8_t)w;
        f.data[i + 1] = (uint8_t)(w >> 8);
        f.data[i + 2] = (uint8_t)(w >> 16);
        f.data[i + 3] = (uint8_t)(w >> 24);
      }
      sb_receive(active_node, &f);
    }
    can->RXF0A = index;
    fresh = false;
  }
}

#ifndef SB_H5_NO_IRQ_HANDLER
RAM_CODE void FDCAN1_IT0_IRQHandler(void)
{
  sb_h5_irq();
}
#endif

uint32_t sb_h5_bus_off_count(void)
{
  return bus_off_count;
}

uint32_t sb_h5_unheard_count(void)
{
  return unheard_count;
}

/* ---- Clock and alarm for bus time: TIM5 --------------------------------------------- */
/*
 * TIM5 counts freely at the timer clock; its compare channel 1 is the alarm
 * for sb_timer_at() / sb_timer_every(). The Arduino core has its own
 * TIM5_IRQHandler, so the vector table is copied to RAM and TIM5's entry
 * points here instead (it also starts faster from RAM).
 */

#define VECTORS 256u   /* more than any STM32H5 has */
static uint32_t ram_vectors[VECTORS] __attribute__((aligned(1024)));

static RAM_CODE void alarm_irq(void)
{
  TIM5->SR = ~TIM_SR_CC1IF;
  if (active_node != NULL) {
    sb_alarm(active_node);
  }
}

static void clock_start(void)
{
  if (TIM5->CR1 & TIM_CR1_CEN) {
    return;
  }
  RCC->APB1LENR |= RCC_APB1LENR_TIM5EN;
  (void)RCC->APB1LENR;
  TIM5->PSC = 0;
  TIM5->ARR = 0xFFFFFFFFUL;
  TIM5->EGR = TIM_EGR_UG;
  TIM5->SR = 0;
  TIM5->CR1 = TIM_CR1_CEN;
}

static void alarm_start(void)
{
  if (SCB->VTOR != (uint32_t)ram_vectors) {
    const uint32_t *flash = (const uint32_t *)SCB->VTOR;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (uint32_t i = 0; i < VECTORS; i++) {
      ram_vectors[i] = flash[i];
    }
    ram_vectors[16 + TIM5_IRQn] = (uint32_t)alarm_irq;
    __DSB();
    SCB->VTOR = (uint32_t)ram_vectors;
    __DSB();
    __ISB();
    __set_PRIMASK(primask);
  }
  /* Just below the FDCAN interrupt, so frames are still stamped on time. */
  NVIC_SetPriority(TIM5_IRQn, 1);
  NVIC_EnableIRQ(TIM5_IRQn);
}

RAM_CODE uint32_t sb_h5_ticks(void *context)
{
  (void)context;
  return TIM5->CNT;
}

void sb_h5_alarm(void *context, uint32_t ticks)
{
  (void)context;
  TIM5->CCR1 = ticks;
  TIM5->DIER |= TIM_DIER_CC1IE;
  if ((int32_t)(ticks - TIM5->CNT) <= 8) {
    NVIC_SetPendingIRQ(TIM5_IRQn);   /* there already, or about to be */
  }
}

void sb_h5_alarm_now(void *context)
{
  (void)context;
  NVIC_SetPendingIRQ(TIM5_IRQn);
}

/* ---- Critical sections (nestable) ------------------------------------------------ */
/*
 * The stack runs from SysTick, so the lock holds back SysTick and anything
 * at its priority or lower (BASEPRI), and leaves the FDCAN interrupt free:
 * that only queues frames (sb_receive) and notes times. If SysTick has the
 * top priority there is no level to mask at, and all interrupts are off.
 */

static uint32_t lock_depth;
static uint32_t lock_saved;

static uint32_t lock_level(void)
{
  return NVIC_GetPriority(SysTick_IRQn) << (8U - __NVIC_PRIO_BITS);
}

/* In an interrupt above SysTick (the timer callbacks) nothing the lock
 * guards against can happen, and taking it there would upset the saved
 * level of the code it interrupted. */
static bool above_lock(void)
{
  uint32_t exception = __get_IPSR();
  return exception != 0 && NVIC_GetPriority((IRQn_Type)((int32_t)exception - 16)) < NVIC_GetPriority(SysTick_IRQn);
}

void sb_h5_lock(void *context)
{
  (void)context;
  if (above_lock()) {
    return;
  }
  uint32_t level = lock_level();
  uint32_t saved;
  if (level == 0) {
    saved = __get_PRIMASK();
    __disable_irq();
  } else {
    saved = __get_BASEPRI();
    __set_BASEPRI_MAX(level);
  }
  if (lock_depth++ == 0) {
    lock_saved = saved;
  }
}

void sb_h5_unlock(void *context)
{
  (void)context;
  if (above_lock()) {
    return;
  }
  if (lock_depth > 0 && --lock_depth == 0) {
    if (lock_level() == 0) {
      __set_PRIMASK(lock_saved);
    } else {
      __set_BASEPRI(lock_saved);
    }
  }
}

/* ---- Settings in the last flash sector ------------------------------------------- */
/*
 * Records are appended one after another; the last one written counts.
 * When the sector is full it is erased and writing starts again at the top.
 * Each record takes a whole number of 16-byte flash words.
 */

#define KEY1 0x45670123UL
#define KEY2 0xCDEF89ABUL
#define SECTOR_SIZE 0x2000UL
#define SR_ERRORS (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR | FLASH_SR_INCERR)

/* The STM32H523ZE has 512 KB. CMSIS's FLASH_SIZE reads it from the
 * read-only area, which faults while the instruction cache is on. */
#ifndef SB_H5_FLASH_SIZE
#define SB_H5_FLASH_SIZE (512UL * 1024UL)
#endif

static uint32_t sector_address(void)
{
  return FLASH_BASE + SB_H5_FLASH_SIZE - SECTOR_SIZE;
}

static uint32_t slot_size(uint16_t length)
{
  return ((uint32_t)length + 15u) & ~15u;
}

static bool erased(uint32_t address, uint32_t length)
{
  for (uint32_t i = 0; i < length; i += 4) {
    if (*(volatile const uint32_t *)(address + i) != 0xFFFFFFFFUL) {
      return false;
    }
  }
  return true;
}

static bool flash_wait(void)
{
  for (uint32_t i = 0; i < 50000000; i++) {
    if (!(FLASH->NSSR & (FLASH_SR_BSY | FLASH_SR_WBNE | FLASH_SR_DBNE))) {
      uint32_t errors = FLASH->NSSR & SR_ERRORS;
      FLASH->NSCCR = errors | FLASH_CCR_CLR_EOP;
      return errors == 0;
    }
  }
  return false;
}

static bool flash_unlock(void)
{
  if (FLASH->NSCR & FLASH_CR_LOCK) {
    FLASH->NSKEYR = KEY1;
    FLASH->NSKEYR = KEY2;
  }
  return !(FLASH->NSCR & FLASH_CR_LOCK);
}

static bool flash_erase_sector(void)
{
  uint32_t sector = (FLASH_BANK_SIZE / SECTOR_SIZE) - 1;
  bool bank2 = !(FLASH->OPTSR_CUR & FLASH_OPTSR_SWAP_BANK);   /* the top of flash is bank 2 unless swapped */
  FLASH->NSCR = FLASH_CR_SER | (sector << FLASH_CR_SNB_Pos) | (bank2 ? FLASH_CR_BKSEL : 0);
  FLASH->NSCR |= FLASH_CR_START;
  bool ok = flash_wait();
  FLASH->NSCR = 0;
  return ok;
}

static bool flash_program(uint32_t address, const uint8_t *data, uint32_t length)
{
  FLASH->NSCR = FLASH_CR_PG;
  bool ok = true;
  for (uint32_t i = 0; i < length && ok; i += 16) {
    uint32_t words[4];
    memcpy(words, data + i, 16);
    volatile uint32_t *dest = (volatile uint32_t *)(address + i);
    for (int w = 0; w < 4; w++) {
      dest[w] = words[w];
    }
    ok = flash_wait();
  }
  FLASH->NSCR = 0;
  return ok;
}

/* Flash writes, and reads of the read-only area (unique ID), must not go
 * through the instruction cache. Returns whether it was on. */
static bool icache_off(void)
{
  bool on = (ICACHE->CR & ICACHE_CR_EN) != 0;
  if (on) {
    ICACHE->CR &= ~ICACHE_CR_EN;
    while (ICACHE->SR & ICACHE_SR_BUSYF) {
    }
  }
  return on;
}

static void icache_on(bool was_on)
{
  if (was_on) {
    ICACHE->CR |= ICACHE_CR_CACHEINV;
    while (ICACHE->SR & ICACHE_SR_BUSYF) {
    }
    ICACHE->CR |= ICACHE_CR_EN;
  }
}

bool sb_h5_save(void *context, const void *data, uint16_t length)
{
  (void)context;
  uint32_t size = slot_size(length);
  if (size == 0 || size > SECTOR_SIZE) {
    return false;
  }
  uint8_t record[256];
  if (size > sizeof(record)) {
    return false;
  }
  memset(record, 0xFF, size);
  memcpy(record, data, length);

  uint32_t base = sector_address();
  uint32_t address = base;
  while (address + size <= base + SECTOR_SIZE && !erased(address, size)) {
    address += size;
  }
  bool need_erase = address + size > base + SECTOR_SIZE;

  sb_h5_lock(NULL);
  bool icache = icache_off();
  bool ok = flash_wait() && flash_unlock();
  if (ok && need_erase) {
    ok = flash_erase_sector();
    address = base;
  }
  if (ok) {
    ok = flash_program(address, record, size);
  }
  FLASH->NSCR = FLASH_CR_LOCK;
  icache_on(icache);
  sb_h5_unlock(NULL);

  return ok && memcmp((const void *)address, record, size) == 0;
}

bool sb_h5_load(void *context, void *data, uint16_t length)
{
  (void)context;
  uint32_t size = slot_size(length);
  uint32_t base = sector_address();
  uint32_t last = 0;
  for (uint32_t address = base; address + size <= base + SECTOR_SIZE; address += size) {
    if (erased(address, size)) {
      break;
    }
    last = address;
  }
  if (last == 0) {
    return false;
  }
  memcpy(data, (const void *)last, length);
  return true;
}

void sb_h5_port(sb_port_t *port)
{
  port->send = sb_h5_send;
  port->save = sb_h5_save;
  port->load = sb_h5_load;
  port->lock = sb_h5_lock;
  port->unlock = sb_h5_unlock;
  port->bitrate = sb_h5_bitrate;
  port->bus_errors = sb_h5_bus_errors;
  /* TIM5 is the clock for bus time, and its alarm. */
  clock_start();
  port->ticks = sb_h5_ticks;
  port->ticks_hz = SystemCoreClock;   /* the timer clock; set it if APB1 is divided */
  port->alarm = sb_h5_alarm;
  port->alarm_now = sb_h5_alarm_now;
}

/* ---- Identity and pins -------------------------------------------------------------- */

uint32_t sb_h5_serial(void)
{
  /* FNV-1a over the 96-bit unique ID. The ID area only takes 32-bit reads,
   * and not through the cache: anything else is a bus fault. */
  uint32_t words[3];
  sb_h5_lock(NULL);
  bool icache = icache_off();
  for (int i = 0; i < 3; i++) {
    words[i] = ((const volatile uint32_t *)UID_BASE)[i];
  }
  icache_on(icache);
  sb_h5_unlock(NULL);

  uint32_t hash = 2166136261UL;
  for (int i = 0; i < 12; i++) {
    hash ^= (uint8_t)(words[i / 4] >> (8 * (i % 4)));
    hash *= 16777619UL;
  }
  return hash;
}

void sb_h5_pins_pd0_pd1(void)
{
  RCC->AHB2ENR |= RCC_AHB2ENR_GPIODEN;
  (void)RCC->AHB2ENR;
  GPIOD->AFR[0] = (GPIOD->AFR[0] & ~0xFFUL) | (9UL << 0) | (9UL << 4);
  GPIOD->OSPEEDR |= 0xFUL;                                   /* very high speed */
  GPIOD->PUPDR &= ~0xFUL;
  GPIOD->MODER = (GPIOD->MODER & ~0xFUL) | 0xAUL;            /* alternate function */
}

#endif
