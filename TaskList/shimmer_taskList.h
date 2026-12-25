/*
 * Copyright (c) 2013, Shimmer Research, Ltd.
 * All rights reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *
 *    * Redistributions of source code must retain the above copyright
 *      notice, this list of conditions and the following disclaimer.
 *    * Redistributions in binary form must reproduce the above
 *      copyright notice, this list of conditions and the following
 *      disclaimer in the documentation and/or other materials provided
 *      with the distribution.
 *    * Neither the name of Shimmer Research, Ltd. nor the names of its
 *      contributors may be used to endorse or promote products derived
 *      from this software without specific prior written permission.
 *    * You may not use or distribute this Software or any derivative works
 *      in any form for commercial purposes with the exception of commercial
 *      purposes when used in conjunction with Shimmer products purchased
 *      from Shimmer or their designated agent or with permission from
 *      Shimmer.
 *      Examples of commercial purposes would be running business
 *      operations, licensing, leasing, or selling the Software, or
 *      distributing the Software for use with commercial products.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * @author Weibo Pan
 * @date May, 2013
 */

#ifndef S4_TASKLIST_H
#define S4_TASKLIST_H

#include <stdint.h>

#if defined(SHIMMER3R)
#include "shimmer_definitions.h"
#include <shimmer_include.h>
#endif

#if USE_FREERTOS
#define ShimTask_init    S4_RTOS_Task_init
#define ShimTask_manage  S4_RTOS_Task_manage
#define ShimTask_popNext S4_RTOS_Task_getCurrent
#define ShimTask_clear   S4_RTOS_Task_clear
#define ShimTask_set     S4_RTOS_Task_set
#define ShimTask_getList S4_RTOS_Task_getList
#else
#define ShimTask_init    ShimTask_NORM_init
#define ShimTask_manage  ShimTask_NORM_manage
#define ShimTask_popNext ShimTask_NORM_popNext
#define ShimTask_clear   ShimTask_NORM_clear
#define ShimTask_set     ShimTask_NORM_set
#define ShimTask_getList ShimTask_NORM_getList
#endif //USE_FREERTOS

/* task stuck detection */
#define TASK_STUCK_TIMEOUT_S       5  /* consider task stuck after 5s */
#define TASK_STUCK_RESET_TIMEOUT_S 10 /* reset after 10s */
#if defined(SHIMMER3)
#define TASK_STUCK_TIMEOUT (TASK_STUCK_TIMEOUT_S * 32768UL) /* in ticks */
#define TASK_STUCK_RESET_TIMEOUT \
  (TASK_STUCK_RESET_TIMEOUT_S * 32768UL) /* in ticks */
#else
#define TASK_STUCK_TIMEOUT (TASK_STUCK_TIMEOUT_S * 1000UL) /* in ms */
#define TASK_STUCK_RESET_TIMEOUT \
  (TASK_STUCK_RESET_TIMEOUT_S * 1000UL) /* in ticks */
#endif

#define TASK_SIZE 32

/* In order of priority */
typedef enum TaskId_Tag
{
  TASK_NONE = 0,
  TASK_SETUP_DOCK = (0x00000001UL << 0U),
  TASK_BATT_READ = (0x00000001UL << 1U),
  TASK_DOCK_PROCESS_CMD = (0x00000001UL << 2U),
  TASK_DOCK_RESPOND = (0x00000001UL << 3U),
  TASK_BT_PROCESS_CMD = (0x00000001UL << 4U),
#if defined(SHIMMER3R)
  TASK_USB_PROCESS_CMD = (0x00000001UL << 5U),
#endif
#if defined(SHIMMER3)
  /* The RN4x driver's next set-up or connect step (BT_runCommandStep()).
   * The Bluetooth receive interrupt queues it when the module's reply
   * arrives, instead of building and sending the next command itself: done
   * there, a step held the sample timer back by several ticks (DEV-1486). Up
   * here, above the data path, so logging does not slow a radio start that SD
   * sync allows a few seconds for. Bit 5 was TASK_CFGCH, which nothing set. */
  TASK_BT_CMD_STEP = (0x00000001UL << 5U),
#endif
  TASK_BT_RESPOND = (0x00000001UL << 6U),
  TASK_RCCENTERR1 = (0x00000001UL << 7U),
  TASK_RCNODER10 = (0x00000001UL << 8U),
#if defined(SHIMMER3)
  TASK_SAMPLE_MPU9150_MAG = (0x00000001UL << 9U),
  TASK_SAMPLE_BMPX80_PRESS = (0x00000001UL << 10U),
#endif
#if defined(SHIMMER3R)
  /* The sound level of each 128 ms microphone block, for the SOUND_LEVEL
   * channel (Audio/shimmer_audio.h, DEV-1413). Set by the capture's DMA
   * interrupt. Up here, unlike TASK_AUDIO, because packets read its result:
   * it must stay current while the card or the data path is slow. About
   * 1.5 ms a block. */
  TASK_AUDIO_LEVEL = (0x00000001UL << 9U),
  /* SD sync's one-second tick (SDSync/shimmer_sd_sync.h). The RTC's Alarm B
   * interrupt only counts the tick and queues this, because that interrupt is
   * shared with the sample timer and any work in it delays sample stamps
   * (DEV-1466). Above the data path so a slow card does not hold the sync
   * schedule back; a tick that does stop or connect the radio takes a few
   * hundred microseconds. */
  TASK_SD_SYNC_TICK = (0x00000001UL << 10U),
#endif
  TASK_GATHER_DATA = (0x00000001UL << 11U),
  TASK_STOPSENSING = (0x00000001UL << 12U),
  TASK_SDLOG_CFG_UPDATE = (0x00000001UL << 13U),
  TASK_STARTSENSING = (0x00000001UL << 14U),
  /* Above the data path on purpose. The sampling interrupts queue
   * TASK_SAVEDATA, so whenever a pass of the main loop outlasts a sample
   * period it is pending again by the end of the pass. Below it, a dock or a
   * USB plug-in waited behind every one of those passes: on the bench a
   * Shimmer3R whose card had slowed kept logging on its dock for hours
   * (DEV-99). The task only reads the pins and queues TASK_SETUP_DOCK. */
  TASK_DOCK_OR_USB_STATE_CHANGE = (0x00000001UL << 15U),
  TASK_SAVEDATA = (0x00000001UL << 16U),
  TASK_SDWRITE = (0x00000001UL << 17U),
  TASK_FACTORY_TEST = (0x00000001UL << 18U),
  TASK_BT_TX_BUF_CLEAR = (0x00000001UL << 19U),
  TASK_BT_TURN_ON_AFTER_BOOT = (0x00000001UL << 20U),
#if defined(SHIMMER3R)
  TASK_JUMP_TO_BOOT_LOADER = (0x00000001UL << 21U),
#endif
#if defined(SHIMMER3)
  /* Re-checks the radio against the configuration after a disconnect. The
   * disconnect is seen in an interrupt on Shimmer3, so the check, which can
   * stop and start the module, is queued here rather than run there. */
  TASK_BT_MODE_CHECK = (0x00000001UL << 21U),
  TASK_WRITE_RADIO_DETAILS = (0x00000001UL << 22U),
#endif
#if defined(SHIMMER3R)
  /* Deliberately below TASK_SDWRITE and TASK_DOCK_OR_USB_STATE_CHANGE so
   * logging and SD-ownership handovers always pre-empt a file transfer */
  TASK_SD_FILE_TRANSFER = (0x00000001UL << 23U),
#endif
  /* Re-phases the LED blink against the real-world clock once a second. Last,
   * because it measures how long ago the blink timer fired and so does not
   * mind waiting behind any other task. */
  TASK_LED_PHASE_SYNC = (0x00000001UL << 24U),
  /* Sends a command reply that was held back because the BT TX ring was full
   * (Comms/shimmer_bt_reply.h); re-arms itself until the reply is out. Below
   * everything else on purpose: data packets are refused while a reply is
   * held, so nothing competes with it for the ring. */
  TASK_BT_REPLY_RETRY = (0x00000001UL << 25U),
  /* Button edges queued by the interrupt, and the event file's open, split and
   * sync (Events/shimmer_events.h). Last of all: edges carry their own times,
   * so waiting costs nothing, and the event file must never delay the data
   * file. */
  TASK_EVENT_CHANNEL = (0x00000001UL << 26U),
#if defined(SHIMMER3R)
  /* Audio recording's file work (Audio/shimmer_audio.h): moving the capture
   * ring to the card, opening and splitting its files. Set by the capture's
   * DMA interrupt every 128 ms. Last: the ring holds 8 s, so audio can wait
   * behind everything, and the escape hatch in the platform's main loop
   * writes one block regardless if the ring ever passes half full. */
  TASK_AUDIO = (0x00000001UL << 27U),
#if defined(FWU_LAYOUT) && (FWU_LAYOUT == 2)
  /* DEV-699 option 2 (copy-install): the firmware update's backup copy, a
   * few pages per run (FwUpdate/option2_copy/shimmer_fwu_session.c) */
  TASK_FW_UPDATE = (0x00000001UL << 28U),
#endif
#endif
} TaskId_t;
//return the task id of the current task

void ShimTask_NORM_init(void);

void ShimTask_NORM_manage(void);

TaskId_t ShimTask_NORM_popNext(void);

//clear the task from the tasklist
void ShimTask_NORM_clear(TaskId_t task_id);

//add the task to the tasklist
uint8_t ShimTask_NORM_set(TaskId_t task_id);

//return the whole tasklist
uint32_t ShimTask_NORM_getList(void);

#if TEST_TASK_MONITOR
void ShimTask_executionStart(void);
void ShimTask_executionEnd(void);
uint32_t ShimTask_getExecStartTick(void);
#endif //TEST_TASK_MONITOR
uint32_t ShimTask_getExecutingTask(void);

/* For the platform's SD driver to call on every pass of its waits on the card:
 * for it to be ready, and for the data of a sector it reads (a log's write
 * reads FAT and directory sectors too). A card can hold the main loop for tens
 * to hundreds of milliseconds in a single write, and on a platform whose
 * samples are completed by a read in the main loop (Shimmer3's I2C and SPI
 * sensors), every sample due meanwhile was lost. While TASK_SDWRITE is the task
 * running and sensing is on, this runs the sampling tasks that are queued (the
 * pre-sample starts and the gather) and drains the sample ring into whichever
 * SD buffers are free. It never touches the card or the buffer being written.
 * Returns 1 if it did any work, so the caller can count that pass against its
 * timeout without adding its usual delay; 0 at once otherwise, so it costs
 * nothing outside a log. Main loop only: never call it from an interrupt. */
uint8_t ShimTask_serviceSamplingWhileSdBusy(void);

void ShimTask_setStartLoggingIfReady(void);
void ShimTask_setStartStreamingIfReady(void);
void ShimTask_setStartStreamingAndLoggingIfReady(void);
void ShimTask_setStopSensing(void);
void ShimTask_setStopLogging(void);
void ShimTask_setStopStreaming(void);
void ShimTask_setInitialiseBluetooth(void);
void ShimTask_setDockOrUsbStateChange(void);

#endif //S4_TASKLIST_H
