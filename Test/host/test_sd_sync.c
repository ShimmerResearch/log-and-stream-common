/*
 * Host-side test for SDSync/shimmer_sd_sync.c: when an SD-sync centre sends its
 * connect command, against when its Bluetooth module is ready for one.
 *
 * Built against the stub platform in Test/host/stubs - see stubs/README.md.
 * Run by .github/workflows/host-tests.yml.
 *
 * WHAT THIS IS FOR. The centre switches its radio on at tick 1 of a sync cycle
 * and connects to the first node at tick 4. The radio start is queued behind
 * the main loop, so a main loop that is busy, as it is while ExG starts,
 * brings the radio on late while the connect still goes out on its tick. A
 * Shimmer3R's module takes about 2.6 s to boot and be set up, so half a second
 * was enough: the command went to a module that could not answer, and that
 * whole radio window was lost (DEV-1920). The cases below check that no connect
 * is ever sent before the module is ready, that the wait costs no node its
 * turn, and that a module that never comes up is still restarted.
 *
 * THE MODEL. One tick is one second. The radio start runs startDelayMs after
 * the schedule asks for it, and the module is ready READY_MS after that. A node
 * answers a connect before the next tick.
 *
 * Built once, as Shimmer3R. The centre's schedule is the same code on both
 * platforms; the rest of the file needs TI's compiler on Shimmer3 (timer
 * registers and its interrupt).
 *
 * WHY THE GUARD BELOW - do not remove it. Both consuming firmware projects add
 * this repository as a source-path root with no exclusions, so every .c file
 * under it is compiled into the firmware. This file defines main(). Only the
 * host-test build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_stubs.h"
#include "host_test.h"
#include "log_and_stream_includes.h"

/* Radio on to set-up done, as measured on a Shimmer3R (IF820) */
#define READY_MS     2580U
#define TICK_MS      1000U
#define NOT_RUNNING  0xFFFFFFFFU
#define MAX_CONNECTS 16U

/* ---- the radio ----------------------------------------------------------- */

static uint32_t nowMs;
static uint32_t startDelayMs;  /* how long the main loop holds the next start */
static uint32_t startDueMs;    /* a queued start, or NOT_RUNNING */
static uint32_t onSinceMs;     /* radio on since, or NOT_RUNNING */
static uint32_t deadBoots;     /* how many of the next starts never come up */
static uint8_t moduleDead;     /* this start is one of them */
static uint32_t starts, stops; /* radio starts that ran, and stops */

static uint32_t connects;         /* connect commands sent */
static uint32_t connectsTooEarly; /* ... to a module that was not ready */
static uint32_t connectTick[MAX_CONNECTS]; /* ticks since the log start */
static uint8_t connectNode[MAX_CONNECTS];  /* last byte of the address */
static uint8_t nodeAnswers;
static uint8_t linkPending;
static uint32_t ticks;

static void radioStartCb(void)
{
  startDueMs = nowMs + startDelayMs;
  startDelayMs = 0;
}

static void radioStopCb(uint8_t isCalledFromMain)
{
  (void) isCalledFromMain;
  if (shimmerStatus.btPowerOn)
  {
    stops++;
  }
  onSinceMs = NOT_RUNNING;
  shimmerStatus.btPowerOn = 0;
  shimmerStatus.btIsInitialised = 0;
  linkPending = 0;
}

uint8_t BT_connect(uint8_t *addr)
{
  if (connects < MAX_CONNECTS)
  {
    connectTick[connects] = ticks;
    connectNode[connects] = addr[5];
  }
  connects++;
  if (!shimmerStatus.btIsInitialised)
  {
    /* No reply, and nothing else is sent until the next radio restart */
    connectsTooEarly++;
    moduleDead = 1;
  }
  else if (nodeAnswers)
  {
    linkPending = 1;
  }
  return 0;
}

uint8_t BT_disconnect(void)
{
  return 0;
}

/* What the main loop and the module do up to the given time */
static void runUntil(uint32_t ms)
{
  if ((startDueMs != NOT_RUNNING) && (startDueMs <= ms))
  {
    if (!shimmerStatus.btPowerOn)
    {
      onSinceMs = startDueMs;
      shimmerStatus.btPowerOn = 1;
      starts++;
      moduleDead = (deadBoots > 0U);
      deadBoots -= (deadBoots > 0U);
    }
    startDueMs = NOT_RUNNING;
  }
  if ((onSinceMs != NOT_RUNNING) && !moduleDead && (onSinceMs + READY_MS <= ms))
  {
    shimmerStatus.btIsInitialised = 1;
  }
  nowMs = ms;
}

/* The node's side of a sync: one reply asking for the next packet, which moves
 * the centre's time-out on, then the one that ends it. */
static void nodeReplies(void)
{
  uint8_t more = 0x01, finished = SYNC_FINISHED;

  if (linkPending)
  {
    linkPending = 0;
    ShimSdSync_syncRespSet(&more, 1);
    ShimSdSync_centerR1();
    ShimSdSync_syncRespSet(&finished, 1);
    ShimSdSync_centerR1();
  }
}

static void tick(void)
{
  runUntil(nowMs + TICK_MS);
  ticks++;
  ShimSdSync_handleSyncTimerTriggers(1);
  nodeReplies();
}

static void runTicks(uint32_t n)
{
  while (n-- > 0U)
  {
    tick();
  }
}

/* ---- the rest of what the module links to -------------------------------- */

uint8_t ShimBt_writeToTxBufAndSend(uint8_t *buf, uint16_t len, btResponseType responseType)
{
  (void) buf;
  (void) len;
  (void) responseType;
  return 0;
}

void RTC_setupAndStartSdSyncAlarm(void)
{
}

void RTC_stopSdSyncAlarm(void)
{
}

/* ---- a recording --------------------------------------------------------- */

static void logStart(uint8_t nodes, uint16_t estLenMin, uint32_t firstStartDelayMs)
{
  uint8_t config[NV_NUM_RWMEM_BYTES];
  uint8_t i;

  memset(config, 0xFF, sizeof(config));
  for (i = 0; i < nodes; i++)
  {
    memset(&config[NV_NODE0 + i * 6U], 0, 6);
    config[NV_NODE0 + i * 6U + 5U] = i + 1U;
  }

  nowMs = 0;
  ticks = 0;
  startDueMs = NOT_RUNNING;
  onSinceMs = NOT_RUNNING;
  deadBoots = 0;
  moduleDead = 0;
  starts = 0;
  stops = 0;
  connects = 0;
  connectsTooEarly = 0;
  linkPending = 0;
  nodeAnswers = 1;
  startDelayMs = firstStartDelayMs;
  shimmerStatus.btPowerOn = 0;
  shimmerStatus.btIsInitialised = 0;
  shimmerStatus.sensing = 1;

  ShimSdSync_init(radioStartCb, radioStopCb);
  ShimSdSync_parseSyncNodeNamesFromConfig(config);
  ShimSdSync_start(1, estLenMin);
}

/* ---- cases --------------------------------------------------------------- */

static void test_moduleUpInTime(void)
{
  testCase("module ready in time: the connect goes out at tick 4, as before");
  logStart(1, 10, 0);
  runTicks(4);
  expectU("connects", connects, 1);
  expectU("sent too early", connectsTooEarly, 0);
  expectU("tick of the connect", connectTick[0], 4);
  expectU("radio starts", starts, 1);
}

static void test_lateRadioStart(void)
{
  testCase(
      "late radio start: the connect waits for the module, in the same window");
  logStart(1, 10, 600);
  runTicks(4);
  expectU("connects while the module boots", connects, 0);
  runTicks(5);
  expectU("connects", connects, 1);
  expectU("sent too early", connectsTooEarly, 0);
  expectU("tick of the connect", connectTick[0], 9);
  expectU("radio starts", starts, 1);
  expectU("radio stops", stops, 0);
}

/* The wait runs while syncCurrNode counts past 2 to 5, and the last cycle's
 * sync left the time-out at 5. Left in place, it would end the node's turn
 * there: radio off, and the next node's turn, with no connect sent. */
static void test_lateRadioStartInLaterCycle(void)
{
  uint32_t i, before;

  testCase(
      "late radio start in a later cycle: the last cycle's time-out is gone");
  logStart(1, 5, 0);
  for (i = 0; (i < 40U) && !ShimSdSync_syncSuccCenterGet(); i++)
  {
    tick();
  }
  expectU("first cycle synced", ShimSdSync_syncSuccCenterGet(), 1);
  before = connects;
  starts = 0;
  stops = 0;
  startDelayMs = 600;
  for (i = 0; (i < 20U) && (connects == before); i++)
  {
    tick();
  }
  expectU("connects in the second cycle", connects - before, 1);
  expectU("sent too early", connectsTooEarly, 0);
  expectU("radio starts", starts, 1);
  expectU("radio stops", stops, 0);
}

static void test_moduleNeverBoots(void)
{
  testCase("module that does not come up: restarted, then connected to");
  logStart(1, 10, 0);
  deadBoots = 1;
  runTicks(20);
  expectTrue("a connect was sent", connects >= 1U);
  expectU("sent too early", connectsTooEarly, 0);
  expectTrue("the radio was restarted", starts >= 2U);
  expectU("the node's turn was kept", connectNode[0], 1);
}

/* A main loop held for seconds: the ticks it missed all
 * run in one call, before the radio start that is queued behind them. */
static void test_ticksPileUp(void)
{
  uint32_t held;

  testCase("main loop held for seconds: the missed ticks connect to nothing");
  for (held = 2; held <= 12U; held++)
  {
    logStart(1, 10, 0);
    runUntil(held * TICK_MS);
    ticks += held;
    ShimSdSync_handleSyncTimerTriggers(held);
    expectU("connects in the held ticks", connects, 0);
    runTicks(20);
    expectTrue("a connect was sent", connects >= 1U);
    expectU("sent too early", connectsTooEarly, 0);
    expectU("the node's turn was kept", connectNode[0], 1);
  }
}

static void test_everyNodeGetsItsTurn(void)
{
  uint32_t i, seen;

  testCase("late radio start with three nodes: each is connected to, in order");
  logStart(3, 10, 600);
  nodeAnswers = 0;
  for (i = 0; (i < 90U) && (connects < 3U); i++)
  {
    tick();
  }
  expectU("connects", connects, 3);
  expectU("sent too early", connectsTooEarly, 0);
  for (seen = 0; seen < 3U; seen++)
  {
    expectU("node", connectNode[seen], seen + 1U);
  }
}

int main(void)
{
  test_moduleUpInTime();
  test_lateRadioStart();
  test_lateRadioStartInLaterCycle();
  test_moduleNeverBoots();
  test_ticksPileUp();
  test_everyNodeGetsItsTurn();

  hostTestSilenceUnused();
  return hostTestReport("SD sync centre, connect timing (Shimmer3R)");
}

#endif /* SHIMMER_HOST_TEST */
