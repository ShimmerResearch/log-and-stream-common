# Shimmer3 / Shimmer3R SD Sync

Multi-device time synchronisation for SD logging. One device acts as the
**centre** and periodically connects to each **node** over Bluetooth to
exchange clock readings; each node records its own offset from the centre so
that separately logged files can be aligned afterwards.

The offset is **recorded, never applied to any clock or timestamp**. No device
adjusts its clock, and logged timestamps are left as read. Sync produces a
per-node correction that host software applies when combining files. The
firmware's only use of it is to phase its LEDs with the centre's (§7).

> **Verified against** — the revisions these claims were read from. A pinned
> commit is a citation, not a claim of currency.
>
> - **Firmware:** `log-and-stream-common` @ `f3cf73e` —
>   `SDSync/shimmer_sd_sync.{h,c}` in full, plus `log_and_stream_definitions.h`
>   (`MAX_NODES`, `MAX_CHARS`). The LED use of the offset in §7, and the
>   `ledPhaseOffset` copy it reads, postdate `f3cf73e`. They were read from
>   `ShimSdSync_ledPhaseOffsetPtrGet` in `SDSync/shimmer_sd_sync.c` and
>   `ShimLeds_getLedTime` in `LEDs/shimmer_leds.c`. §6.3 also postdates it;
>   it was read from `ShimSdSync_startBtForSync`, each platform's
>   `ShimSdSync_init` call and its `BtStop()`. §6.2.1 was read at `e689112`:
>   `ShimSens_startSdLog` in `Sensing/shimmer_sensing.c`, and
>   `ShimSdSync_start`, `ShimSdSync_handleSyncTimerTriggerCenter` and
>   `ShimSdSync_handleSyncTimerTriggerNode` in `SDSync/shimmer_sd_sync.c`.
> - **Platform firmware:** `shimmer3-firmware` @ `2765ff4`;
>   `shimmer3r-firmware` @ `a8f105e5`. §6.3's Shimmer3 side postdates `2765ff4`,
>   whose `ShimSdSync_init` start callback is still `InitialiseBtAfterBoot`. It
>   was read at `shimmer3-firmware` @ `ac30299`, where the callback is
>   `ShimTask_setInitialiseBluetooth` and `BtStop()` clears a queued
>   `TASK_BT_TURN_ON_AFTER_BOOT`. Shimmer3R already queues the start at
>   `a8f105e5`. §6.3's Shimmer3R tick task was read from DEV-1466's change:
>   `Core/Src/rtc.c` (`RTC_setupAndStartSdSyncAlarm`,
>   `HAL_RTCEx_AlarmBEventCallback`, `RTC_takeSdSyncTicks`) and
>   `TaskList/shimmer_taskList.c` (`TASK_SD_SYNC_TICK`). §6.3's queued set-up
>   and connect steps on Shimmer3 (DEV-1486) were read from the DEV-1486
>   branches: `Shimmer_Driver/RN4X/RN4X.c` in `shimmer3-firmware`, and
>   `ShimBt_dmaConversionDone` and `ShimBt_stopCommon` here.
>   §6.1's wait for the module and §6.2.1's start after the sensors were read
>   from DEV-1920's changes to `ShimSdSync_handleSyncTimerTriggerCenter` and
>   `ShimSens_startSensing`.
> - **Where a host reads the offset (§7) and single-touch start (§4.2):**
>   `log-and-stream-common` @ `e689112` — `ShimSdDataFile_writeToBuff` in
>   `SDCard/shimmer_sd_data_file.c`, `ShimSdHead_config2SdHead` in
>   `SDCard/shimmer_sd_header.c`, `IS_SUPPORTED_SINGLE_TOUCH` in
>   `log_and_stream_definitions.h`, `ShimSdSync_nodeR10`. Only those claims
>   were checked at this revision; both were already so at `f3cf73e`.

> **How to read this document.** **S3** = Shimmer3 (MSP430); **S3R** =
> Shimmer3R (STM32U5). LogAndStream only. All times are in 32768 Hz ticks
> unless stated.

**Source references:**

| Layer | File |
|---|---|
| Protocol, scheduling, offset selection | `SDSync/shimmer_sd_sync.c` |
| Constants and packet layout | `SDSync/shimmer_sd_sync.h` |
| Node table in configuration | [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §9 |
| `sdlog.cfg` keys | [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) §5.3 |
| LED indication | [SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §3.4 |

---

## 1. Roles and configuration

| Role | Set by | Behaviour |
|---|---|---|
| **Centre** | `masterEnable`, configuration byte 217 bit 1 | Initiates connections to each node in turn |
| **Node** | `masterEnable` clear | Waits to be connected to |

Both require `syncEnable` (byte 217 bit 2). Sync is mutually exclusive with
normal log-and-stream operation: `ShimConfig_checkBtModeFromConfig` sets
`sdSyncEnabled` only when Bluetooth is enabled *and* `syncEnable` is set, and
the radio is then owned by the sync state machine rather than by a host.

> **A device in SD-sync mode is not available for host connections in the usual
> way.** The upper LED reflects this with a different set of patterns
> ([SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §3.4).

### 1.1 The node table

Up to `MAX_NODES` = **20** nodes, each a 6-byte Bluetooth address plus a name
of up to `MAX_CHARS` = 13 characters.

Addresses live in configuration bytes 256-381
([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §9),
which has room for 21 entries — the centre address plus 20 nodes.

> **The configuration table holds 21 addresses but `MAX_NODES` is 20.** The
> first entry is the centre; the remaining 20 match the node array. A host that
> writes a 21st node has nowhere for the firmware to put it.

`ShimSdSync_parseSyncNodeNamesFromConfig` and
`ShimSdSync_parseSyncCenterNameFromConfig` populate the runtime arrays from
configuration; `ShimSdSync_parseSyncNodeNameFromCfgFile` and
`...CenterNameFromCfgFile` do the same from `sdlog.cfg`'s repeated `node=`
lines and single `center=` line.

`ShimSdSync_checkSyncCenterName` runs as part of
`ShimConfig_checkAndCorrectConfig`.

## 2. Estimated experiment length drives everything

`ShimSdSync_setSyncEstExpLen(est_exp_len)` takes a value in **minutes** from
configuration bytes 220-221 and derives the whole schedule:

```c
if (est_exp_len < 10) { shortExpFlag = 1; est_exp_len = 0xffff; }
else                  { shortExpFlag = 0; if (est_exp_len > 180) est_exp_len = 180; }
estLen  = est_exp_len * 60;    // seconds
estLen3 = estLen / 3;
```

The source documents the intended values as **5** for a short trial (under an
hour), **45** for medium (under three hours) and **180** for long (over three
hours).

> **Anything below 10 minutes is not "10 minutes" — it becomes 0xFFFF.** The
> short-trial branch replaces the value with 65535, giving
> `estLen = 3,932,100` seconds and `estLen3 = 1,310,700`. That is not a length
> estimate at all; it is a sentinel that makes the sync window effectively
> unbounded, combined with the `shortExpFlag` behaviour in §4.2. A configuration
> of "9 minutes" and one of "1 minute" behave identically.

> **Above 180 minutes the value is clamped**, so a 10-hour trial is scheduled as
> if it were three hours.

Two derived limits are then clamped at start:

```c
rcWindowC    = min(SYNC_WINDOW_C, estLen3 - SYNC_BOOT)      // 800
rcNodeReboot = min(SYNC_NODE_REBOOT, estLen3 / SYNC_WINDOW_N)  // 17
```

## 3. Constants

| Constant | Value | Meaning |
|---|---:|---|
| `SYNC_PERIOD` | 32768 | Sync timer period — one tick per second |
| `SYNC_FACTOR` | 1 | `32768 / SYNC_PERIOD` |
| `SYNC_INT_C` | 54 | Minimum broadcast interval, seconds |
| `SYNC_BOOT` | 3 | Settling period before the centre starts |
| `SYNC_CD` | 2 | Cool-down between connection attempts |
| `SYNC_EXTEND` | 4 | Window extension on activity |
| `SYNC_T_EACHNODE_C` | 12 | Seconds the centre allows per node |
| `SYNC_WINDOW_C` | 800 | Centre sync window |
| `SYNC_WINDOW_N` | 50 | Node sync window |
| `SYNC_NODE_REBOOT` | 17 | Node reboot threshold |
| `SYNC_TRANS_IN_ONE_COMM` | 50 | Clock exchanges per connection |
| `SYNC_NEXT2MATCH` | 2 | |
| `BT_SD_SYNC_CRC_MODE` | `CRC_1BYTE_ENABLED` | Sync packets always carry a 1-byte CRC |

`btIntervalSecs` (configuration byte 219) is clamped to at least `SYNC_INT_C`
when `syncEnable` is set — see
[SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.3.

> **The source requires `SYNC_BOOT > SYNC_CD`** (3 > 2), noted in a comment
> beside the definitions. Changing either without preserving that relation
> breaks the scheduler.

## 4. The exchange

### 4.1 Packets

**Centre to node** — 10 bytes plus CRC, built by `ShimSdSync_centerT10`:

| Offset | Constant | Size | Content |
|---:|---|---:|---|
| 0 | `SYNC_PACKET_CMD_IDX` | 1 | `SET_SD_SYNC_COMMAND` |
| 1 | `SYNC_PACKET_FLG_IDX` | 1 | The centre's `sensing` flag |
| 2-9 | `SYNC_PACKET_TIME_IDX` | 8 | Centre's real-world clock, ticks, **LSB order** |
| 10 | — | 1 | CRC |

**Node to centre** — 3 bytes, built by `ShimSdSync_nodeT1`:

| Offset | Content |
|---:|---|
| 0 | `ACK_COMMAND_PROCESSED` |
| 1 | `SD_SYNC_RESPONSE` |
| 2 | `SYNC_PACKET_RESEND` (`0x01`) or `SYNC_FINISHED` (`0xFF`) |

> **The node response carries no CRC**, despite `BT_SD_SYNC_CRC_MODE` being
> enabled. Only the centre-to-node direction is protected. A corrupted node
> response is indistinguishable from a real one, and `0x01` versus `0xFF`
> differ in every bit, so a heavily corrupted response is more likely to be read
> as "resend" than as "finished" — which fails safe.

### 4.2 One connection is 50 exchanges

For each node, the centre opens a Bluetooth connection and then repeats:

1. Centre sends a 10-byte sync packet with its current clock.
2. Node validates the CRC. On failure it replies `SYNC_PACKET_RESEND` without
   recording anything.
3. On success the node computes the offset against the local time it saved when
   the packet arrived, and stores it in `myTimeDiffArr[]` with a sign flag in
   `myTimeDiffFlagArr[]`.
4. If fewer than `SYNC_TRANS_IN_ONE_COMM` = 50 samples have been collected, the
   node replies `SYNC_PACKET_RESEND` and the centre sends another.
5. On the 50th, the node runs the outlier rejection of §5, replies
   `SYNC_FINISHED`, and the centre moves on.

The sign flag exists because the offset is stored as an unsigned 64-bit
magnitude:

```c
if (myLocalTimeLong > myCenterTimeLong) { flag = 0; diff = local - centre; }
else                                    { flag = 1; diff = centre - local; }
```

**Flag 0 means the node is ahead of the centre; flag 1 means behind.**

> **The centre's `sensing` flag in byte 1 was meant for single-touch start, and
> no build acts on it.** The node-side handler — a node with
> `singleTouchStart` set, not sensing, that receives a set flag byte calls
> `ShimTask_setStartLoggingIfNotAlready` — is inside
> `#if IS_SUPPORTED_SINGLE_TOUCH`, and `log_and_stream_definitions.h` defines
> that as 0 on both platforms. Starting the centre does not start the nodes.
> The centre still sends the byte, and the configuration correction clears
> `singleTouchStart` ([CONFIGURATION_INFOMEM](SHIMMER3_CONFIGURATION_INFOMEM.md)
> §8.3).

### 4.3 The first result is discarded

`firstOutlier` is initialised at sync start:

| Role | Initial value |
|---|---|
| Centre | `nodeSuccFull` — every node's bit set |
| Node | 1 |

A node only publishes its offset when `firstOutlier` is zero:

```c
if (!firstOutlier) { rcFirstOffsetRxed = 1; rcFindSmallest(); ... }
```

and the centre clears a node's bit on that node's first success rather than
counting it:

```c
if (firstOutlier & nodeShift(syncNodeCnt)) firstOutlier &= ~nodeShift(...);
else                                       nodeSucc     |= nodeShift(...);
```

> **The first complete sync with each node is deliberately thrown away.** It is
> treated as a warm-up whose timing is unrepresentative — radio connection
> setup dominates. A trial that only ever achieves one sync round therefore has
> **no** recorded offset at all, and the node's blue LED stays in the
> "waiting for first offset" pattern for the whole trial.

## 5. Outlier rejection and offset selection

`ShimSdSync_rcFindSmallest` reduces the 50 samples to one. Two passes.

**Pass 1 — blacklist.** For each sample `i`, compare it against the next five
samples cyclically. Count how many differ by more than **3277 ticks** (0.1 s).
If four or more of the five are that far away, blacklist `i`. Up to 20 samples
can be blacklisted.

**Pass 2 — pick the extreme.** Walk the non-blacklisted samples and keep the
one that is "smallest" in a sign-aware sense:

| Stored sign | New sample sign | Rule |
|---|---|---|
| positive | positive | Keep the smaller magnitude |
| positive | negative | **Replace** — a negative always beats a positive |
| negative | positive | Ignore |
| negative | negative | Keep the **larger** magnitude |

Read as a signed number, all four rules reduce to "keep the algebraically
smallest offset" — the sample where the node's clock read least ahead of the
centre's.

> **Taking the minimum rather than the mean is deliberate.** Each measurement is
> the true offset plus a non-negative transport delay, so the minimum is the
> sample with the least delay and therefore the best estimate. Averaging would
> bias the result by the mean latency.

> **The blacklist threshold is 0.1 s, which is enormous** relative to the
> sub-millisecond synchronisation being attempted. It rejects gross outliers —
> a retransmitted packet, a radio stall — not measurement noise. The minimum
> selection in pass 2 is what actually finds the good sample.

> **`black` is not reset when the inner loop breaks on a match.** It is set to 1
> inside the loop and cleared at the top of the `if (black)` branch on the next
> iteration, which happens to work, but a reader tracing the flag will find its
> lifetime confusing.

The winner is published as 9 bytes in `myTimeDiff[]`:

| Offset | Content |
|---:|---|
| 0 | Sign flag — 0 = node ahead, 1 = node behind |
| 1-8 | Magnitude, 64-bit, LSB order |

`ShimSdSync_myTimeDiffPtrGet()` exposes it. This is what a host must apply to
align that node's file against the centre's.

## 6. Scheduling

`ShimSdSync_handleSyncTimerTrigger` runs once per second and dispatches to the
centre or node handler.

Every `estLen3` seconds the counter resets and a new sync round begins, with
`syncThis` counting rounds. The comment "*can stop syncing after certain #*"
guards `syncThis > 3` — after four rounds the behaviour changes.

### 6.1 Centre

Active only while `sensing` and with at least one node configured.

| `syncCnt` | Action |
|---|---|
| 1 | Start |
| `> SYNC_BOOT` and `< SYNC_WINDOW_C` | Attempt each node in turn |

Within the window, while `nodeSucc != nodeSuccFull` and there are nodes left,
the centre:

1. Skips nodes whose success bit is already set.
2. Starts Bluetooth and attempts a connection, allowing
   `SYNC_T_EACHNODE_C` = 12 seconds. It connects only once the module is ready
   (`btIsInitialised`, below).
3. On success or timeout, **stops Bluetooth** (`btStopCb(0)`) before moving to
   the next node.
4. Waits `SYNC_CD` = 2 seconds before the next attempt.

> **The centre waits for its module before it connects.** The first connect of a
> cycle is due three ticks after the radio start, and the module takes about
> 2.6 s of that on Shimmer3R. On a Shimmer3 with an RN4678 v1.23 a recording's
> first radio start took 3.2 s, longer than the three ticks, because it also
> changes the module's baud rate; later starts took 2.1 s (bench, 1 Jan 2027;
> RN42 not measured). If the module is not ready by then, the centre checks
> again on the next three ticks, as it does after each restart inside a cycle.
> Once it is ready the connect follows four ticks later. If it never is, the
> radio is restarted.
>
> Earlier firmware made no such check before a cycle's first connect. From
> v1.01.029 on Shimmer3R and v1.01.012 on Shimmer3, it also started the sync
> schedule before the sensors (§6.2.1). ExG takes over a second to start, which
> held the radio start up (§6.3). On Shimmer3R the connect then went to a module
> that was still booting, and the first window was lost (DEV-1920). On Shimmer3
> the missing check alone was enough: that 3.2 s start lost the first window
> with or without ExG's wait.

> **Bluetooth is stopped and restarted for every node.** That is what makes a
> full round take so long — 12 seconds of allowance plus a radio restart per
> node, so twenty nodes is on the order of five minutes even when every one
> succeeds first time.

> **`shortExpFlag` makes the centre declare success without one.** In the short
> branch, `nodeSucc |= nodeShift(syncNodeCnt)` is set on *timeout* as well as
> on success. A short trial therefore reports every node as synced whether or
> not any packet was exchanged. Combined with §2's 0xFFFF substitution, "short
> trial" means "do not block on sync", not "sync quickly".
>
> Earlier firmware wrote that as `1 << syncNodeCnt`, a 16-bit shift on Shimmer3.
> From node 15 on it set the wrong bits of the 32-bit mask, so a short trial
> with 16 or more nodes could never reach `nodeSuccFull`, and the search for the
> next unsynced node could then loop without end.

### 6.2 Node

The node is passive: it waits for a connection, responds, and maintains its own
window. `syncNodeWinExpire` extends by `SYNC_EXTEND` on each response while
below the limit, so a node in active conversation keeps its window open.

`rcNodeReboot` bounds how long a node waits before restarting its radio.

### 6.2.1 When each unit's radio comes on

Every unit counts its sync cycle from the moment it starts logging, not from a
time it shares with the others. `ShimSens_startSensing()`
(`Sensing/shimmer_sensing.c`) calls `ShimSdSync_start()` last, once the log's
file is open and the sensors are running, and that zeroes `syncCnt`
(`ShimSdSync_resetSyncVariablesDuringSyncStart()`). When a log starts on leaving
the dock, the cycle starts at the undock. From there:

| Unit | Radio on |
|---|---|
| Centre | At `syncCnt` = 1 of every cycle, for the whole log. It then works through the node table from `SYNC_BOOT` (§6.1) |
| Node, before it has synced | At `syncCnt` = `SYNC_CD`, for `SYNC_WINDOW_N` seconds at a time, with `SYNC_CD` off between windows (the restarts at `SYNC_CD * (n + 1) + SYNC_WINDOW_N * n`). It is listening almost all the time |
| Node that has synced | Off, then on again about one cycle after the centre last reached it (below) |

**A node is re-timed from each sync.** Its first result is discarded (§4.3),
and it listens again at once. After the next, it turns its radio off and moves
`syncCnt` to `SYNC_CD * rcNodeReboot + SYNC_WINDOW_N * (SYNC_NEXT2MATCH - 1)`.
Its next cycle therefore starts `estLen3` minus that after the sync, and its
radio comes on `SYNC_CD` later. With a 200 s cycle (`rcNodeReboot` 4, so
`syncCnt` 58), that is 144 s after the sync. The node expects the centre about
one cycle after it was last reached, and opens its window early in case the
centre's pass takes longer.

What this does:

- **Radios start at different times.** In the first cycle each node's radio
  comes on `SYNC_CD` after its own log start. A group undocked one after
  another lights the blue indication (LED_FEEDBACK §3.4) on a different second
  on each unit. From a node's first sync on, its radio follows the time the
  centre reached it, which differs from node to node by the centre's order
  through the table.
- **The time between one node's offsets varies around `estLen3`.** It depends
  on when in each pass the centre reaches that node, and whether the node is
  between two windows then. On the bench (Nov 2026) the group was six units,
  four Shimmer3s lifted out by hand and two Shimmer3Rs undocked together, with
  a 200 s cycle. The time between one node's offsets ranged from 2.5 to 4.6 min.
  In a 30 min log three nodes had nine offsets and one had eight.

### 6.3 Starting and stopping the radio

Where the schedule runs differs:

- **S3:** in the sync timer's interrupt, `TIMER0_A1_ISR`.
- **S3R:** in `TASK_SD_SYNC_TICK`, from the main loop. RTC alarm B fires on
  every whole second while the sync timer runs. Its callback only counts the
  tick and queues the task, which runs `ShimSdSync_handleSyncTimerTriggers()`
  once per counted tick. Stopping the timer drops any tick not yet run.

On S3R the schedule used to run in the alarm B callback itself (DEV-1466). That
interrupt is shared with the sample timer, which stamps each sample when its
own callback runs. On a tick that stopped the radio or opened a connection, the
callback held the sample timer off for 6-8 ticks. A sample due in that time was
stamped that much late
([SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §2.1).

The radio is not handled the same way in both directions:

- **Start is queued.** `ShimSdSync_startBtForSync` calls the start callback.
  On both platforms that callback only queues `TASK_BT_TURN_ON_AFTER_BOOT`, and
  `InitialiseBtAfterBoot()` runs from the main loop. On S3 the timer interrupt
  wakes the main loop when it has queued anything.
- **Stop is immediate.** The stop callback is `BtStop()`, called from the
  schedule: in the interrupt on S3, in the task on S3R. It hands the TX-buffer
  reset to `TASK_BT_TX_BUF_CLEAR` in both cases. On S3, `BtStop()` also drops a
  start that is still queued, so a start requested before a stop cannot run
  after it. It drops a queued set-up or connect step too (below).
- **On S3, the module's set-up and connect steps are queued as well.** The
  RN4x driver sends one command, then waits for the module's reply before
  sending the next. Each reply now queues the next step as `TASK_BT_CMD_STEP`,
  which sends it from the main loop (DEV-1486). Before, the Bluetooth receive
  interrupt built and sent it, and held the sample timer back while the radio
  restarted: by up to 6 ticks on the RN4678 units measured. The first step of
  each sequence still runs in an interrupt: the set-up's from the millisecond
  clock, and the centre's connect or disconnect from the sync timer's
  interrupt, through `BT_connect()` or `BT_disconnect()`.

> **The queued start waits only for the main loop.** It sits behind any
> higher-priority task, such as an SD write, which normally means milliseconds.
> That is small beside the one-second tick and the module's own bring-up of
> over two seconds. It is not free, though: anything that holds the main loop
> for about half a second leaves the first connect of a cycle with no time to
> spare, so the centre checks the module before it (§6.1). After a restart, the
> centre checks `btIsInitialised` on the next three ticks and restarts the
> radio again if it is still not up. A main loop held for a large part of a
> second would show up there first. On S3 each set-up step now waits for the
> main loop the same way, one pass per step, so a slow main loop lengthens the
> set-up too. `TASK_BT_CMD_STEP` sits above the data path to keep that short.

## 7. What a host must do

1. Read each node's 9-byte offset (§5) from its SD data file. While the trial
   has sync enabled, the firmware writes the node's current offset at the
   start of every block, before its first record, and then resets it to all
   `0xFF` until the next sync round publishes a new one
   ([SD_CARD_FORMAT](SHIMMER3_SD_CARD_FORMAT.md) §2.1). An all-`0xFF` head
   means no new offset since the previous block. No Bluetooth command returns
   the offset, and the header's `SDH_RTC_DIFF` bytes hold the real-world-clock
   offset ([TIMEKEEPING](SHIMMER3_TIMEKEEPING.md)), not the sync offset.
2. Convert: `offsetTicks = magnitude`, negated when the sign flag is 0
   (node ahead).
3. Add the offset to that node's timestamps to place them on the centre's
   timeline.
4. **Check `rcFirstOffsetRxed`.** A node that never got past its first sync has
   no valid offset, and its data cannot be aligned.

Absolute time still comes from the real-world clock; sync only relates the
devices to each other. See
[SHIMMER3_TIMEKEEPING.md](SHIMMER3_TIMEKEEPING.md).

> **The offset includes the one-way radio delay.** The node stamps the centre's
> packet when it arrives, and nothing subtracts the time it spent in transit.
> On Shimmer3R that time depends on the centre's Bluetooth module firmware.
> Infineon's test builds of IF820 v1.4.18.18 hold a short write about 30 ms to
> fill an RFCOMM frame. With such a centre, every node's offset came out about
> 50 ms too large, against 1-3 ms with a v1.4.16.16 centre (DEV-1468). Shimmer3R
> firmware now turns the hold off on module builds that support it
> ([SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md)
> §2.1). On the bench (Nov 2026), a centre on the newest test build gave
> offsets of 2.5-3.5 ms with a Shimmer3R node. A Shimmer3 node's offset came
> out at 6.7-9.6 ms, within the run-to-run spread Shimmer3 offsets show anyway.

The firmware's one use of the offset is the LEDs. Once `rcFirstOffsetRxed` is
set, a node converts the clock reading its blink phase is taken from into the
centre's time, so the whole group flashes in step
([SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §2.1). The clock itself
is still left alone.

> **The LEDs read a copy, not `myTimeDiff`.** `myTimeDiff` is a one-shot slot.
> The SD writer puts it at the head of the next fresh buffer, then marks it
> consumed by filling it with `0xFF` (`ShimSdSync_resetMyTimeDiff`), so between
> sync rounds it holds no offset. `ledPhaseOffset` is written from it at the same
> moment it is published and is never consumed;
> `ShimSdSync_ledPhaseOffsetPtrGet()` returns it.

## 8. Diagnostics

| Accessor | Reports |
|---|---|
| `ShimSdSync_isBtSdSyncRunning()` | Sync state machine active |
| `ShimSdSync_syncSuccCenterGet()` | `syncSuccC` |
| `ShimSdSync_syncSuccNodeGet()` | `syncSuccN` |
| `ShimSdSync_syncCntGet()` | Rounds completed |
| `ShimSdSync_rcFirstOffsetRxedGet()` | Whether this node has a usable offset |
| `ShimSdSync_syncNodeNumGet()` | Configured node count |

The blue upper LED reflects `rcFirstOffsetRxed` while sensing — see
[SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §3.4.

## Still unverified / not found in code

- **The achieved synchronisation accuracy.** Nothing in the firmware states a
  target or a measured figure. The 0.1 s blacklist threshold and the
  minimum-selection strategy bound the *algorithm*, not the result. The one
  bench figure is Shimmer3R's: offsets within 1-3 ms with an IF820 v1.4.16.16
  centre, on LogAndStream v1.01.026 in November 2026 (§7).
- **What happens after `syncThis > 3`.** The branch is empty apart from the
  comment "*can stop syncing after certain #*"; the `else` increments
  `syncThis`. The intended behaviour is not implemented or not obvious.
- ~~`SYNC_NEXT2MATCH` (2)~~ — **correction**: it is referenced once, in the
  node's reschedule after a successful, non-outlier sync in a normal-length
  experiment: `syncCnt = (SYNC_CD × rcNodeReboot + SYNC_WINDOW_N ×
  (SYNC_NEXT2MATCH − 1)) × SYNC_FACTOR`. With the value 2 it adds exactly one
  node-window length to the centre's reboot spacing, i.e. the node aims to
  listen one window later than the earliest the centre could return.
- **The commented-out original parameters** at the top of the header
  (`RC_AHD`, `RC_WINDOW_N`, `RC_WINDOW_C`, `RC_INT_N`, `RC_CLK_N`, `RC_CLK_C`,
  `RC_FACTOR_N`, `RC_FACTOR_C`) and the note "*all node time must \*2 in use,
  all center time must \*4 in use*". Whether those multipliers still apply to
  the current constants was not established, and no code applies them.
- ~~How `syncSuccC` and `syncSuccN` are consumed~~ — resolved: they are not.
  The sync code sets them (`syncSuccN = 1` on a good node sync) and the only
  readers, `getSyncSuccC()` / `getSyncSuccN()`, appear solely inside the
  commented-out LED logic in `shimmer_leds.c`. They are write-only diagnostics
  at this revision.
- ~~Whether a node ever reboots its radio in practice~~ — resolved: "reboot"
  here is a **scheduling term, not a radio reset**. `nReboot` is set to 1 when
  a node's window expires with `firstOutlier` set and cleared on success; its
  only effect is the next `syncCnt` (`(SYNC_CD × nReboot + SYNC_WINDOW_N ×
  nReboot) × SYNC_FACTOR`), i.e. how many window-lengths to skip before
  listening again. The radio is stopped with the ordinary `btStopCb(0)`; no
  module reset is issued by `SDSync/`.
- ~~Recovery when the centre itself has no valid real-world clock~~ —
  confirmed: there is none. `shimmer_sd_sync.c` never calls
  `RTC_isRwcTimeSet` or reads `rtcSetByBt`; the centre broadcasts whatever
  `RTC_get64()` holds, and nodes align to it. An unset centre synchronises the
  group to a clock that is consistent but meaningless.
