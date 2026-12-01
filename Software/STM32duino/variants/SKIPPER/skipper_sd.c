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
 * microSD support for the STM32SD library on Skipper.
 *
 * STM32SD moves block data by polling the SDMMC FIFO with the CPU. Any
 * interrupt that lands in the middle of a block (Serial, CAN, SysTick) can
 * starve the FIFO, and on the prototype that froze the whole MCU. Here the
 * block transfers go through the SDMMC's own DMA (IDMA) instead, so the data
 * keeps moving while interrupts run.
 *
 * - BSP_SD_ReadBlocks/WriteBlocks/GetCardState are not weak in STM32SD, so boards.txt
 *   redirects them here with -Wl,--wrap.
 * - BSP_SD_MspInit (weak in STM32SD) hands us the SD handle and sets the pins
 *   up at medium speed.
 * - Completion is found by polling the SDMMC status flags. The SDMMC
 *   interrupt is never enabled, so sketches without SD are not affected.
 *   This file is only linked in when a sketch uses STM32SD.
 * - Each transfer gives up after SKIPPER_SD_TIMEOUT_MS and aborts, instead
 *   of the library's 0xFFFFFFFF ms.
 * - BSP_SD_GetCardState (CMD13) is wrapped too, see cardState() below.
 *
 * Do not define SD_HW_FLOW_CTRL for this board, it made the freeze worse.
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

#ifndef SKIPPER_SD_TIMEOUT_MS
#define SKIPPER_SD_TIMEOUT_MS   2000U
#endif

/* Minimum time between CMD13 status polls while the card is busy */
#ifndef SKIPPER_SD_POLL_US
#define SKIPPER_SD_POLL_US      200U
#endif

/* Same values as MSD_OK / MSD_ERROR in STM32SD's bsp_sd.h */
#define SKIPPER_SD_OK           ((uint8_t)0x00)
#define SKIPPER_SD_ERROR        ((uint8_t)0x01)

#define SKIPPER_SD_BLOCK_SIZE   512U

#define SKIPPER_SD_DONE_FLAGS   (SDMMC_FLAG_DATAEND | SDMMC_FLAG_DCRCFAIL | \
                                 SDMMC_FLAG_DTIMEOUT | SDMMC_FLAG_RXOVERR | \
                                 SDMMC_FLAG_TXUNDERR)

static SD_HandleTypeDef *sdHandle;

/* IDMA needs word-aligned buffers; unaligned FatFs buffers go through this. */
static uint32_t alignedBlock[SKIPPER_SD_BLOCK_SIZE / 4U];

static void sdPinInit(PinName pin, const PinMap *map)
{
  pinmap_pinout(pin, map);
  LL_GPIO_SetPinSpeed(get_GPIO_Port(STM_PORT(pin)), STM_LL_GPIO_PIN(pin),
                      LL_GPIO_SPEED_FREQ_MEDIUM);
}

void BSP_SD_MspInit(SD_HandleTypeDef *hsd, void *Params)
{
  (void)Params;
  sdHandle = hsd;

  sdPinInit(digitalPinToPinName(SDX_D0), PinMap_SD_DATA0);
  sdPinInit(digitalPinToPinName(SDX_D1), PinMap_SD_DATA1);
  sdPinInit(digitalPinToPinName(SDX_D2), PinMap_SD_DATA2);
  sdPinInit(digitalPinToPinName(SDX_D3), PinMap_SD_DATA3);
  sdPinInit(digitalPinToPinName(SDX_CMD), PinMap_SD_CMD);
  sdPinInit(digitalPinToPinName(SDX_CK), PinMap_SD_CK);

  __HAL_RCC_SDMMC1_CLK_ENABLE();
}

static uint32_t timeoutMs(uint32_t requested)
{
  return (requested < SKIPPER_SD_TIMEOUT_MS) ? requested : SKIPPER_SD_TIMEOUT_MS;
}

static uint8_t abortTransfer(void)
{
  HAL_SD_Abort(sdHandle);
  return SKIPPER_SD_ERROR;
}

/*
 * Ask the card for its state (CMD13). FatFs calls this in a tight loop while
 * the card programs after a write.
 *
 * On the prototype the MCU froze inside the CMD13 response poll
 * (SDMMC_GetCmdResp1, stalled on the SDMMC1->STA read) when an interrupt
 * landed during it. So interrupts are off for the command and its response
 * only, which takes tens of microseconds. The response loop counts CPU
 * cycles rather than using HAL_GetTick, so it still times out with
 * interrupts off.
 *
 * While the card is busy, CMD13 goes out at most every SKIPPER_SD_POLL_US
 * instead of back-to-back (one write used to cause thousands of them).
 */
static HAL_SD_CardStateTypeDef cardState(void)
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

uint8_t __real_BSP_SD_GetCardState(void);

uint8_t __wrap_BSP_SD_GetCardState(void)
{
  if (sdHandle == NULL) {
    return __real_BSP_SD_GetCardState();
  }
  /* SD_TRANSFER_OK / SD_TRANSFER_BUSY in STM32SD's bsp_sd.c */
  return (cardState() == HAL_SD_CARD_TRANSFER) ? 0U : 1U;
}

/* The card is busy for a while after each write; wait until it takes data. */
static uint8_t waitCardReady(uint32_t start, uint32_t timeout)
{
  while (cardState() != HAL_SD_CARD_TRANSFER) {
    if ((HAL_GetTick() - start) >= timeout) {
      return SKIPPER_SD_ERROR;
    }
  }
  return SKIPPER_SD_OK;
}

/* Poll for the end of an IDMA transfer and let the HAL finish it. */
static uint8_t waitTransfer(uint32_t start, uint32_t timeout)
{
  while (sdHandle->State == HAL_SD_STATE_BUSY) {
    if (__HAL_SD_GET_FLAG(sdHandle, SDMMC_FLAG_IDMATE)) {
      /* IDMA bus error, which the HAL does not handle */
      __HAL_SD_CLEAR_FLAG(sdHandle, SDMMC_FLAG_IDMATE);
      return abortTransfer();
    }
    if (__HAL_SD_GET_FLAG(sdHandle, SKIPPER_SD_DONE_FLAGS)) {
      HAL_SD_IRQHandler(sdHandle);
    } else if ((HAL_GetTick() - start) >= timeout) {
      return abortTransfer();
    }
  }
  return (sdHandle->ErrorCode == HAL_SD_ERROR_NONE) ? SKIPPER_SD_OK : SKIPPER_SD_ERROR;
}

static uint8_t readDMA(uint8_t *buf, uint32_t block, uint32_t count, uint32_t timeout)
{
  uint32_t start = HAL_GetTick();
  if (waitCardReady(start, timeout) != SKIPPER_SD_OK) {
    return SKIPPER_SD_ERROR;
  }
  if (HAL_SD_ReadBlocks_DMA(sdHandle, buf, block, count) != HAL_OK) {
    return SKIPPER_SD_ERROR;
  }
  return waitTransfer(start, timeout);
}

static uint8_t writeDMA(const uint8_t *buf, uint32_t block, uint32_t count, uint32_t timeout)
{
  uint32_t start = HAL_GetTick();
  if (waitCardReady(start, timeout) != SKIPPER_SD_OK) {
    return SKIPPER_SD_ERROR;
  }
  if (HAL_SD_WriteBlocks_DMA(sdHandle, (uint8_t *)buf, block, count) != HAL_OK) {
    return SKIPPER_SD_ERROR;
  }
  return waitTransfer(start, timeout);
}

uint8_t __wrap_BSP_SD_ReadBlocks(uint32_t *pData, uint32_t ReadAddr,
                                 uint32_t NumOfBlocks, uint32_t Timeout)
{
  uint8_t *dst = (uint8_t *)pData;
  uint32_t timeout = timeoutMs(Timeout);

  if (sdHandle == NULL) {
    return SKIPPER_SD_ERROR;
  }
  if (((uint32_t)dst & 3U) == 0U) {
    return readDMA(dst, ReadAddr, NumOfBlocks, timeout);
  }
  for (uint32_t i = 0; i < NumOfBlocks; i++) {
    if (readDMA((uint8_t *)alignedBlock, ReadAddr + i, 1U, timeout) != SKIPPER_SD_OK) {
      return SKIPPER_SD_ERROR;
    }
    memcpy(dst + (i * SKIPPER_SD_BLOCK_SIZE), alignedBlock, SKIPPER_SD_BLOCK_SIZE);
  }
  return SKIPPER_SD_OK;
}

uint8_t __wrap_BSP_SD_WriteBlocks(uint32_t *pData, uint32_t WriteAddr,
                                  uint32_t NumOfBlocks, uint32_t Timeout)
{
  const uint8_t *src = (const uint8_t *)pData;
  uint32_t timeout = timeoutMs(Timeout);

  if (sdHandle == NULL) {
    return SKIPPER_SD_ERROR;
  }
  if (((uint32_t)src & 3U) == 0U) {
    return writeDMA(src, WriteAddr, NumOfBlocks, timeout);
  }
  for (uint32_t i = 0; i < NumOfBlocks; i++) {
    memcpy(alignedBlock, src + (i * SKIPPER_SD_BLOCK_SIZE), SKIPPER_SD_BLOCK_SIZE);
    if (writeDMA((const uint8_t *)alignedBlock, WriteAddr + i, 1U, timeout) != SKIPPER_SD_OK) {
      return SKIPPER_SD_ERROR;
    }
  }
  return SKIPPER_SD_OK;
}

#endif /* HAL_SD_MODULE_ENABLED */
#endif /* ARDUINO_SKIPPER */
