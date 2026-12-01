/*
 *******************************************************************************
 * Copyright (c) 2026, uSolder
 *
 * This software component is licensed under the BSD 3-Clause license,
 * the "License"; You may not use this file except in compliance with the
 * License. You may obtain a copy of the License at:
 *                        opensource.org/licenses/BSD-3-Clause
 *
 *******************************************************************************
 */
/*
 * microSD low-level layer for Skipper, used underneath STM32SD and FatFs.
 *
 * It follows ST's STM32CubeH5 SD reference (STM32H573I-DK, sd_diskio_dma):
 * - Blocks move with HAL_SD_ReadBlocks_DMA / HAL_SD_WriteBlocks_DMA (SDMMC
 *   internal DMA).
 * - The SDMMC1 interrupt is enabled and SDMMC1_IRQHandler calls
 *   HAL_SD_IRQHandler (through a pointer set by BSP_SD_MspInit). Completion comes from HAL_SD_RxCpltCallback,
 *   HAL_SD_TxCpltCallback and HAL_SD_ErrorCallback.
 * - The card state (CMD13) is only checked after the transfer-complete
 *   callback, with a timeout, and never back-to-back.
 *
 * How it is hooked in: variant_SKIPPER.h renames BSP_SD_ReadBlocks,
 * BSP_SD_WriteBlocks and BSP_SD_GetCardState to the SkipperSD_ versions
 * below, but only inside FatFs's sources. That is decided at compile time, so
 * it works with every optimize option including LTO. STM32SD's own
 * BSP_SD_Init etc. are unchanged, and this file is only linked into sketches
 * that use FatFs/STM32SD.
 *
 * BSP_SD_MspInit/MspDeInit (weak in STM32SD) are replaced here: they keep the
 * SD pins at medium speed and turn the SDMMC1 interrupt on and off.
 *
 * Do not define SD_HW_FLOW_CTRL for this board.
 */
#if defined(ARDUINO_SKIPPER)
#include "pins_arduino.h"

#if defined(HAL_SD_MODULE_ENABLED)
#include <stdbool.h>
#include <string.h>
#include "clock.h"
#include "PeripheralPins.h"
#include "PortNames.h"
#include "stm32yyxx_ll_gpio.h"

/* Longest wait for one transfer, and for the card to become ready after it */
#ifndef SKIPPER_SD_TIMEOUT_MS
#define SKIPPER_SD_TIMEOUT_MS   2000U
#endif

/* Minimum time between CMD13 card-state checks while the card is busy */
#ifndef SKIPPER_SD_POLL_US
#define SKIPPER_SD_POLL_US      200U
#endif

/* SDMMC1 interrupt priority: below UART (1) so Serial isn't held up */
#ifndef SKIPPER_SD_IRQ_PRIO
#define SKIPPER_SD_IRQ_PRIO     2U
#endif

/* Same values as MSD_OK / MSD_ERROR and SD_TRANSFER_OK / _BUSY in STM32SD */
#define SKIPPER_SD_OK           ((uint8_t)0x00)
#define SKIPPER_SD_ERROR        ((uint8_t)0x01)

#define SKIPPER_SD_BLOCK_SIZE   512U

/* Kept out of line so the call path stays visible in the .elf with LTO */
#define SKIPPER_SD_NOINLINE     __attribute__((noinline))

uint8_t BSP_SD_GetCardState(void);

static SD_HandleTypeDef *sdHandle;

/*
 * The core archive is linked whole, so SDMMC1_IRQHandler is always in the
 * vector table. It reaches HAL_SD_IRQHandler through this pointer, which only
 * BSP_SD_MspInit sets; sketches without SD then don't pull in the HAL SD code.
 */
static void (*volatile sdIrqHandler)(SD_HandleTypeDef *hsd);

static volatile bool rxDone;
static volatile bool txDone;
static volatile bool xferError;

/* IDMA needs word-aligned buffers; unaligned FatFs buffers go through this. */
static uint32_t alignedBlock[SKIPPER_SD_BLOCK_SIZE / 4U];

/* ---------------------------------------------------------------------------
 * MSP: pins, clock, interrupt
 */
static PinName sdPins[6];

static void sdPinInit(PinName pin, const PinMap *map)
{
  pinmap_pinout(pin, map);
  LL_GPIO_SetPinSpeed(get_GPIO_Port(STM_PORT(pin)), STM_LL_GPIO_PIN(pin),
                      LL_GPIO_SPEED_FREQ_MEDIUM);
}

SKIPPER_SD_NOINLINE void BSP_SD_MspInit(SD_HandleTypeDef *hsd, void *Params)
{
  (void)Params;
  sdHandle = hsd;

  sdPins[0] = digitalPinToPinName(SDX_D0);
  sdPins[1] = digitalPinToPinName(SDX_D1);
  sdPins[2] = digitalPinToPinName(SDX_D2);
  sdPins[3] = digitalPinToPinName(SDX_D3);
  sdPins[4] = digitalPinToPinName(SDX_CMD);
  sdPins[5] = digitalPinToPinName(SDX_CK);

  sdPinInit(sdPins[0], PinMap_SD_DATA0);
  sdPinInit(sdPins[1], PinMap_SD_DATA1);
  sdPinInit(sdPins[2], PinMap_SD_DATA2);
  sdPinInit(sdPins[3], PinMap_SD_DATA3);
  sdPinInit(sdPins[4], PinMap_SD_CMD);
  sdPinInit(sdPins[5], PinMap_SD_CK);

  __HAL_RCC_SDMMC1_CLK_ENABLE();

  sdIrqHandler = HAL_SD_IRQHandler;
  HAL_NVIC_SetPriority(SDMMC1_IRQn, SKIPPER_SD_IRQ_PRIO, 0);
  HAL_NVIC_EnableIRQ(SDMMC1_IRQn);
}

SKIPPER_SD_NOINLINE void BSP_SD_MspDeInit(SD_HandleTypeDef *hsd, void *Params)
{
  (void)hsd;
  (void)Params;

  HAL_NVIC_DisableIRQ(SDMMC1_IRQn);
  for (uint32_t i = 0; i < 6U; i++) {
    HAL_GPIO_DeInit(get_GPIO_Port(STM_PORT(sdPins[i])), STM_GPIO_PIN(sdPins[i]));
  }
  __HAL_RCC_SDMMC1_CLK_DISABLE();
}

/* ---------------------------------------------------------------------------
 * Interrupt and HAL callbacks
 */
SKIPPER_SD_NOINLINE void SDMMC1_IRQHandler(void)
{
  void (*handler)(SD_HandleTypeDef *hsd) = sdIrqHandler;

  if ((handler != NULL) && (sdHandle != NULL)) {
    handler(sdHandle);
  }
}

SKIPPER_SD_NOINLINE void HAL_SD_RxCpltCallback(SD_HandleTypeDef *hsd)
{
  (void)hsd;
  rxDone = true;
}

SKIPPER_SD_NOINLINE void HAL_SD_TxCpltCallback(SD_HandleTypeDef *hsd)
{
  (void)hsd;
  txDone = true;
}

SKIPPER_SD_NOINLINE void HAL_SD_ErrorCallback(SD_HandleTypeDef *hsd)
{
  (void)hsd;
  xferError = true;
}

/* ---------------------------------------------------------------------------
 * Card state (CMD13)
 *
 * Interrupts are off only for the command and its response (tens of
 * microseconds); HAL's response wait counts CPU cycles, so it still times out.
 * While the card is busy, checks are at least SKIPPER_SD_POLL_US apart.
 */
SKIPPER_SD_NOINLINE static HAL_SD_CardStateTypeDef cardState(void)
{
  static uint32_t lastPollUs;
  static bool lastBusy;
  HAL_SD_CardStateTypeDef state;
  uint32_t primask;

  if (lastBusy) {
    while ((getCurrentMicros() - lastPollUs) < SKIPPER_SD_POLL_US) {
    }
  }

  primask = __get_PRIMASK();
  __disable_irq();
  state = HAL_SD_GetCardState(sdHandle);
  __set_PRIMASK(primask);

  lastPollUs = getCurrentMicros();
  lastBusy = (state != HAL_SD_CARD_TRANSFER);
  return state;
}

/* After a transfer completes, wait (bounded) until the card is ready again. */
static uint8_t waitCardReady(void)
{
  uint32_t start = HAL_GetTick();

  while (cardState() != HAL_SD_CARD_TRANSFER) {
    if ((HAL_GetTick() - start) >= SKIPPER_SD_TIMEOUT_MS) {
      return SKIPPER_SD_ERROR;
    }
  }
  return SKIPPER_SD_OK;
}

/* ---------------------------------------------------------------------------
 * Transfers
 */
SKIPPER_SD_NOINLINE static uint8_t waitDone(volatile bool *done)
{
  uint32_t start = HAL_GetTick();

  while (!*done && !xferError) {
    if ((HAL_GetTick() - start) >= SKIPPER_SD_TIMEOUT_MS) {
      HAL_SD_Abort(sdHandle);
      return SKIPPER_SD_ERROR;
    }
  }
  if (xferError) {
    return SKIPPER_SD_ERROR;
  }
  return waitCardReady();
}

SKIPPER_SD_NOINLINE static uint8_t readDMA(uint8_t *buf, uint32_t block, uint32_t count)
{
  rxDone = false;
  xferError = false;
  if (HAL_SD_ReadBlocks_DMA(sdHandle, buf, block, count) != HAL_OK) {
    return SKIPPER_SD_ERROR;
  }
  return waitDone(&rxDone);
}

SKIPPER_SD_NOINLINE static uint8_t writeDMA(const uint8_t *buf, uint32_t block, uint32_t count)
{
  txDone = false;
  xferError = false;
  if (HAL_SD_WriteBlocks_DMA(sdHandle, (uint8_t *)buf, block, count) != HAL_OK) {
    return SKIPPER_SD_ERROR;
  }
  return waitDone(&txDone);
}

/* ---------------------------------------------------------------------------
 * Replacements for STM32SD's BSP_SD_ReadBlocks/WriteBlocks/GetCardState,
 * called by FatFs's sd_diskio.c (see variant_SKIPPER.h).
 * The Timeout argument (0xFFFFFFFF ms from FatFs) is replaced by
 * SKIPPER_SD_TIMEOUT_MS.
 */
SKIPPER_SD_NOINLINE uint8_t SkipperSD_ReadBlocks(uint32_t *pData, uint32_t ReadAddr,
                             uint32_t NumOfBlocks, uint32_t Timeout)
{
  uint8_t *dst = (uint8_t *)pData;
  (void)Timeout;

  if (sdHandle == NULL) {
    return SKIPPER_SD_ERROR;
  }
  if (((uint32_t)dst & 3U) == 0U) {
    return readDMA(dst, ReadAddr, NumOfBlocks);
  }
  for (uint32_t i = 0; i < NumOfBlocks; i++) {
    if (readDMA((uint8_t *)alignedBlock, ReadAddr + i, 1U) != SKIPPER_SD_OK) {
      return SKIPPER_SD_ERROR;
    }
    memcpy(dst + (i * SKIPPER_SD_BLOCK_SIZE), alignedBlock, SKIPPER_SD_BLOCK_SIZE);
  }
  return SKIPPER_SD_OK;
}

SKIPPER_SD_NOINLINE uint8_t SkipperSD_WriteBlocks(uint32_t *pData, uint32_t WriteAddr,
                              uint32_t NumOfBlocks, uint32_t Timeout)
{
  const uint8_t *src = (const uint8_t *)pData;
  (void)Timeout;

  if (sdHandle == NULL) {
    return SKIPPER_SD_ERROR;
  }
  if (((uint32_t)src & 3U) == 0U) {
    return writeDMA(src, WriteAddr, NumOfBlocks);
  }
  for (uint32_t i = 0; i < NumOfBlocks; i++) {
    memcpy(alignedBlock, src + (i * SKIPPER_SD_BLOCK_SIZE), SKIPPER_SD_BLOCK_SIZE);
    if (writeDMA((const uint8_t *)alignedBlock, WriteAddr + i, 1U) != SKIPPER_SD_OK) {
      return SKIPPER_SD_ERROR;
    }
  }
  return SKIPPER_SD_OK;
}

SKIPPER_SD_NOINLINE uint8_t SkipperSD_GetCardState(void)
{
  if (sdHandle == NULL) {
    return BSP_SD_GetCardState();
  }
  return (cardState() == HAL_SD_CARD_TRANSFER) ? SKIPPER_SD_OK : SKIPPER_SD_ERROR;
}

#endif /* HAL_SD_MODULE_ENABLED */
#endif /* ARDUINO_SKIPPER */
