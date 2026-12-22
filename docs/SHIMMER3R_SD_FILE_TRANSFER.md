# Shimmer3R SD File Transfer

Reading logged data files off the SD card over the Bluetooth link, without
docking the device or removing the card. Also directory listing, file stat,
free space and delete.

> **Shimmer3R only.** The Shimmer3 build compiles the same file with empty
> function bodies. A Shimmer3 silently ignores the opcodes, so hosts must gate
> on the firmware version rather than probing.

> **Verified against** — the revisions these claims were read from. A pinned
> commit is a citation, not a claim of currency.
>
> - **Firmware:** `log-and-stream-common` @ `f3cf73e` —
>   `Comms/shimmer_sd_file_transfer.{h,c}`, `Comms/shimmer_bt_uart.h`
>   (opcodes), `TaskList/shimmer_taskList.h` (`TASK_SD_FILE_TRANSFER`).
> - **Platform firmware:** `shimmer3r-firmware` @ `a8f105e5`.

**Source references:**

| Layer | File |
|---|---|
| State machine, framing, access control | `Comms/shimmer_sd_file_transfer.c` |
| Constants and status codes | `Comms/shimmer_sd_file_transfer.h` |
| Opcodes | `Comms/shimmer_bt_uart.h` |
| What the transferred files contain | [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) |
| Command framing in general | [SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) |

---

## 1. Opcodes

| Constant | Value | Direction |
|---|---:|---|
| `SD_LIST_DIR_COMMAND` | `0xCC` | Host → device |
| `SD_LIST_DIR_RESPONSE` | `0xC1` | Device → host |
| `SD_FILE_STAT_COMMAND` | `0xC2` | Host → device |
| `SD_FILE_STAT_RESPONSE` | `0xC3` | Device → host |
| `SD_FILE_READ_COMMAND` | `0xC4` | Host → device |
| `SD_FILE_DATA_RESPONSE` | `0xC5` | Device → host |
| `SD_FILE_STATUS_RESPONSE` | `0xC6` | Device → host |
| `SD_TRANSFER_ABORT_COMMAND` | `0xC7` | Host → device |
| `SD_FREE_SPACE_COMMAND` | `0xC8` | Host → device |
| `SD_FREE_SPACE_RESPONSE` | `0xC9` | Device → host |
| `SD_DELETE_COMMAND` | `0xCA` | Host → device |
| `SD_DELETE_RESPONSE` | `0xCB` | Device → host |

> **`SD_LIST_DIR_COMMAND` is `0xCC`, breaking the otherwise contiguous block,
> and the reason is a hardware constraint.** Command opcodes must avoid `0x80`,
> `0xC0` and `0xD0` because the CYW20820 UART receive demux treats those as
> EZ-Serial binary start-of-frame bytes and routes them to the EZ-Serial parser
> instead of the Shimmer command parser. `0xC0` was the natural choice and is
> unusable. Anyone adding an opcode here must observe the same rule.

## 2. Access control

`sdFtAccessCheck` runs before any operation:

| Condition | Result |
|---|---|
| Docked, USB plugged in, card not owned by the MCU, no card, or bad card | `SD_FT_STATUS_SD_UNAVAILABLE` (`0xF0`) |
| Sensing, logging or streaming | `SD_FT_STATUS_BUSY` (`0xF1`) |
| Card was off and the bring-up (§2.1) fails, or the link dropped during it | `SD_FT_STATUS_SD_UNAVAILABLE` (`0xF0`) |
| Otherwise | `SD_FT_STATUS_OK` (`0x00`) |

The access check itself returns only those three codes. `SD_FT_STATUS_BAD_ARGS`
(`0xF2`) is produced by the *callers* — the list, stat and delete builders
when no path has been staged, and delete when the path is not deletable — and
never by the read path, which answers an argument fault with
`SD_FT_XFER_DENIED`. The status-code notes in the appendix and in *Still
unverified* say where each code can and cannot appear.

> **Transfer is idle-only.** Any sensing activity blocks it, and the check is
> `sensing || sdLogging || btStreaming` — so a device streaming without logging
> also refuses. A host must stop the trial before retrieving files.

> **Docking blocks transfer too**, because the card is then the host's over
> mass storage, not the MCU's. The two retrieval routes are mutually exclusive
> by design.

### 2.1 Card power bring-up

**The transfer holds the card for its session, and switches it off at the end
only if nothing else holds it.** Every user of the card takes a hold before it
touches FatFs and gives it back after (`SDCard/shimmer_sd_power.h`,
[SHIMMER3_POWER_MANAGEMENT.md](SHIMMER3_POWER_MANAGEMENT.md) §4.1). The access
check takes the transfer's hold, `SD_HOLD_FILE_TRANSFER`, on every command; a
hold already held costs nothing.

A Shimmer3R keeps the card powered and mounted from the undock onwards, under
the undock's own hold, so the access check normally finds it on and leaves its
power alone, and the card is still on after the Bluetooth connection drops.

If the card is off — inserted after the undock, or switched off at the end of
an earlier session that powered it — taking the hold performs a **full
bring-up** through `LogAndStream_sdPowerOnForMcu()`, not just a rail restore
and remount. Re-registering the FatFs volume alone leaves the SDMMC peripheral
holding state from before the card lost power — `sdPeripheralInit` stays 1 and
the handle stays `READY` — so the peripheral and the card disagree about what
has happened. That card is switched off again when the connection drops, since
nothing else holds it.

**The release runs in the task loop, not the interrupt.** The disconnect
arrives in the UART interrupt (`ShimSdFileTransfer_onBtDisconnect()`), where
neither FatFs nor the SDMMC HAL may run: FatFs is not reentrant
(`_FS_REENTRANT` is 0), and the interrupt can land in the middle of the task
loop's own FatFs call. So the interrupt only flags the release and schedules
`TASK_SD_FILE_TRANSFER`. The task loop closes the open file, gives the hold
back and, if that switches the card off, does so through
`LogAndStream_sdPowerOffForMcu()`: unmount, abort and de-initialise SDMMC1,
then the rail. Every other entry point (a command, an abort) completes a
release still waiting first, so one connection's release never acts on the
next connection's window or card. A read pass that finds the release waiting
sends no further frame.

The release never switches the card off while sensing or logging, nor while the
card is the dock's or USB's, whatever the holds say.

> **Two failures came from this.** A Shimmer3R went unresponsive until a power
> cycle after a second connection using these commands, until the access check
> re-initialised the peripheral rather than assume it was still valid. And a
> unit that had run any transfer command went silent for about 2 minutes on the
> next SD log start, then logged with the SD error set: the transfer used to
> take the card's power whatever it found, and switch it off at every
> disconnect, and the log start restored only the rail. Anything touching this
> path needs testing across repeated connect/disconnect cycles, with a transfer
> in each and a log start after. The HIL rig's `smoke.sd_log_after_transfer`
> does that on every Shimmer3R release candidate
> ([SHIMMER3_TEST_PROCEDURE.md](SHIMMER3_TEST_PROCEDURE.md) §10.4).

## 3. Reading a file

### 3.1 The request

`SD_FILE_READ_COMMAND` arguments:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 4 | Start offset, LE |
| 4 | 4 | Window length, LE |
| 8 | 2 | Block payload length, LE |
| 10 | 1 | Path length |
| 11 | *n* | Path, up to `SD_FT_MAX_PATH_LEN` = 96 |

Block payload length is bounded by `SD_FT_BLOCK_PAYLOAD_MIN` = 64 and
`SD_FT_BLOCK_PAYLOAD_MAX` = 1024, defaulting to
`SD_FT_BLOCK_PAYLOAD_DEFAULT` = 512, and is **masked to a word boundary**
(`&= ~3`) — see §5.

### 3.2 Windows and sessions

A read requests a **window** — a byte range — rather than a whole file. The
device streams that range as a sequence of data frames and then sends a status
frame saying how it ended. The host then requests the next window.

Each window gets a `sessionId` from an incrementing counter. Every frame
carries it, so a host can tell frames of the current window from stragglers of
a previous one.

> **Starting a read while one is in flight supersedes it.** The old window is
> terminated with `SD_FT_XFER_SUPERSEDED` and a *new* session id is issued.
> Frames already queued for the old session may still arrive after the status
> frame — match on session id, do not assume ordering.

### 3.3 Data frame

`SD_FT_DATA_FRAME_HEADER_LEN` = 7:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 1 | `INSTREAM_CMD_RESPONSE` |
| 1 | 1 | `SD_FILE_DATA_RESPONSE` (`0xC5`) |
| 2 | 1 | Session id |
| 3-4 | 2 | Block sequence number, LE |
| 5-6 | 2 | Payload byte count, LE |
| 7 | *n* | Payload |
| 7+*n* | 2 | CRC-16 over the header and payload, LE |

Data frames are sent as `SENSOR_DATA`, so they share the stream path with
sensor packets rather than the command path.

### 3.4 Status frame

`SD_FT_STATUS_FRAME_LEN` = 10:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 1 | `INSTREAM_CMD_RESPONSE` |
| 1 | 1 | `SD_FILE_STATUS_RESPONSE` (`0xC6`) |
| 2 | 1 | Session id |
| 3 | 1 | Transfer status |
| 4-7 | 4 | Next offset, LE |
| 8-9 | 2 | CRC-16 over the first 8 bytes, LE |

Status frames go on the `SHIMMER_CMD` path.

| Status | Value | Meaning |
|---|---:|---|
| `SD_FT_XFER_WINDOW_COMPLETE` | 0 | Window delivered; request the next from *next offset* |
| `SD_FT_XFER_EOF` | 1 | End of file reached |
| `SD_FT_XFER_HOST_ABORT` | 2 | Host sent `SD_TRANSFER_ABORT_COMMAND` |
| `SD_FT_XFER_SD_LOST` | 3 | Card became unavailable mid-transfer |
| `SD_FT_XFER_FS_ERROR` | 4 | FatFs error |
| `SD_FT_XFER_SUPERSEDED` | 5 | A newer read replaced this window |
| `SD_FT_XFER_DENIED` | 6 | Access check failed, or a bad path |
| `SD_FT_XFER_NOT_FOUND` | 7 | Path does not exist |

**Every window ends with exactly one status frame**, whatever the outcome. A
host that has not seen one has not finished.

> **`nextOffset` is where to resume**, not how much was sent. On an error it is
> the offset the failure occurred at, so a host can retry from there rather
> than restarting the file.

## 4. Flow control

The transfer runs as `TASK_SD_FILE_TRANSFER`, deliberately placed at bit 23 —
below `TASK_SDWRITE` and `TASK_DOCK_OR_USB_STATE_CHANGE` — so a bulk transfer
can never starve logging or a dock event
([SHIMMER3_ARCHITECTURE_OVERVIEW.md](SHIMMER3_ARCHITECTURE_OVERVIEW.md) §4.1).

Two mechanisms keep the link responsive:

**A transmit reserve.** `SD_FT_TX_RESERVE` = 256 bytes of the Bluetooth
transmit buffer are kept free at all times:

```c
if (ShimBt_getSpaceInBtTxBuf() < frameLen + SD_FT_TX_RESERVE) {
    waitingForTxSpace = 1;
    return;
}
```

so command responses and status frames always have room even with a window in
flight.

**A per-pass block cap.** `SD_FT_BLOCKS_PER_PASS` = 4 bounds how many blocks
one task execution emits, so the cooperative scheduler is not held for the
whole window.

When the buffer fills, `waitingForTxSpace` is set and
`ShimSdFileTransfer_txSpaceAvailableEvent` re-arms the task from the
transmit-complete path.

> **A frame that fails to send is re-read, not lost.** `readOffset` advances
> only after a successful push, and the file pointer is re-synchronised with
> `f_tell()` / `f_lseek()` on the next pass. The cost is a repeated `f_read`;
> the benefit is that partial sends cannot corrupt the stream.

## 5. The alignment problem

The transmit buffer is a union with a deliberate one-byte offset:

```c
static union {
    uint32_t align;
    uint8_t  bytes[1 + SD_FT_DATA_FRAME_HEADER_LEN + SD_FT_BLOCK_PAYLOAD_MAX + SD_FT_FRAME_CRC_LEN];
} xferBufStorage;

static uint8_t *const xferBuf = &xferBufStorage.bytes[1];
```

Because the header is 7 bytes, payload written at `xferBuf[7]` would land at
absolute offset 7 — not word-aligned. Offsetting the buffer by 1 inside a
word-aligned union puts the payload at absolute offset **8**.

Why it matters: an unaligned destination made the SD DMA path shift the block
content and leave three stale bytes at the tail. The frame CRC is computed
*afterwards*, so it covered the corruption faithfully and **the host could not
detect it**.

Four `_Static_assert`s lock the invariant in place:

```c
_Static_assert((1 + SD_FT_DATA_FRAME_HEADER_LEN) % 4 == 0, ...);
_Static_assert(SD_FT_BLOCK_PAYLOAD_MIN % 4 == 0, ...);
_Static_assert(SD_FT_BLOCK_PAYLOAD_DEFAULT % 4 == 0, ...);
_Static_assert(SD_FT_BLOCK_PAYLOAD_MAX % 4 == 0, ...);
```

> **Changing `SD_FT_DATA_FRAME_HEADER_LEN` breaks the build, by design.** If
> you add a field to the data frame header you must also change the `1 +`
> offset so the sum stays a multiple of 4. The assertion is the only thing
> standing between a header change and silent, CRC-blessed data corruption.

> **The `&= ~3` clamp on the requested block length depends on
> `SD_FT_BLOCK_PAYLOAD_MIN` being word-granular** — masking must not drop a
> minimum-length request below the minimum. That is what the second assertion
> protects.

The diskio scratch-buffer slow path remains as a backstop for destinations that
still end up misaligned, such as a resume from a non-word-aligned byte offset.

## 6. Directory listing, stat, free space, delete

| Constant | Value |
|---|---:|
| `SD_FT_LIST_MAX_ENTRIES` | 16 |
| `SD_FT_LIST_NAME_MAX` | 64 |
| `SD_FT_MAX_PATH_LEN` | 96 |

Entry attribute flags:

| Flag | Value | Meaning |
|---|---:|---|
| `SD_FT_ATTR_DIR` | `1 << 0` | Entry is a directory |
| `SD_FT_ATTR_NAME_TRUNCATED` | `1 << 1` | Name exceeded 64 characters and was cut |

> **A listing returns at most 16 entries per call.** A session directory with
> more files than that needs several calls. `SD_FT_ATTR_NAME_TRUNCATED` marks
> a name the host cannot use verbatim to open the file — it will not match.

`ShimSdFileTransfer_stagePath` serves both stat and delete, so both share the
96-byte path limit.

Delete is limited to paths under `data/` and the companion roots beside it, in
any case and with no `..` (`sdFtIsDeletablePath`), so a host bug cannot remove
`sdlog.cfg` or the calibration file. The roots are the table
`sdFtDeletableRoots`. Its companion roots are `events/`, which holds the event
files, and `audio/`, which holds the audio files ([SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md));
a companion file sits at its data file's path under its own root ([SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md) §4.1). Listing and
reading are not limited.

## 7. Host retrieval flow

1. Check the firmware version supports the commands.
2. Stop sensing; ensure the device is undocked and not on USB.
3. `SD_FREE_SPACE_COMMAND` for an overall picture.
4. `SD_LIST_DIR_COMMAND` down from `/data`, repeating for directories with more
   than 16 entries.
5. `SD_FILE_STAT_COMMAND` for each file's size.
6. `SD_FILE_READ_COMMAND` in windows, following `nextOffset` from each status
   frame until `SD_FT_XFER_EOF`.
7. Verify each data frame's CRC; on failure re-request that window from the
   status frame's `nextOffset`.
8. Optionally `SD_DELETE_COMMAND`.

> **Mirror the on-card directory structure host-side, and name the backup
> folder by the device's MAC address rather than its Shimmer name.** Names are
> user-editable and not unique; the MAC is neither.

The retrieved bytes are exactly the on-card file — header plus records as
described in [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md).

## Appendix A. Response payload layouts

From the four builders in `Comms/shimmer_sd_file_transfer.c`. Offsets are into
the response *payload* (after the framing described in §3); multi-byte integers
are little-endian. `status` is `SD_FT_STATUS_OK` (`0`) or a FatFs `FRESULT`
code, except where noted.

### `SD_LIST_DIR_RESPONSE`

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `SD_LIST_DIR_RESPONSE` |
| 1 | 1 | status — `SD_FT_STATUS_BAD_ARGS` if no path was staged, else the access check, else the `f_opendir`/`f_readdir` result |
| 2 | 2 | `startIdx` echoed from the request |
| 4 | 2 | `entriesLen` — total bytes of entries that follow |
| 6 | 1 | `nEntries` |
| 7 | 1 | flags — bit 0 `hasMore` (stopped at `maxEntries` or at the response budget) |
| 8 | … | `nEntries` entries |

Each entry: `attr` (1 byte: bit 0 `SD_FT_ATTR_DIR`, bit 1
`SD_FT_ATTR_NAME_TRUNCATED`), `fsize` u32, `fdate` u16, `ftime` u16 (FatFs
packed date/time), `nameLen` u8, then `nameLen` bytes of name (no NUL, capped at
`SD_FT_LIST_NAME_MAX` = 64). Dot entries are skipped; entries before `startIdx`
are counted but not emitted.

### `SD_FILE_STAT_RESPONSE`

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `SD_FILE_STAT_RESPONSE` |
| 1 | 1 | status |
| 2 | 4 | `fsize` (zero on error) |
| 6 | 2 | `fdate` |
| 8 | 2 | `ftime` |
| 10 | 1 | `attr` — bit 0 `SD_FT_ATTR_DIR` |

### `SD_FREE_SPACE_RESPONSE`

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `SD_FREE_SPACE_RESPONSE` |
| 1 | 1 | status |
| 2 | 4 | free space in **KiB** (`clusters × sectors-per-cluster / 2`, saturating at `0xFFFFFFFF`) |
| 6 | 4 | total space in KiB (`(n_fatent − 2) × csize / 2`, saturating) |

Both figures are computed in 64-bit so large exFAT cards do not overflow, then
clamped.

### `SD_DELETE_RESPONSE`

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `SD_DELETE_RESPONSE` |
| 1 | 1 | status — `SD_FT_STATUS_BAD_ARGS` if no path was staged **or the path is not deletable** (`sdFtIsDeletablePath`), else the `f_unlink` result |

Delete first closes the cached transfer handle, because with `_FS_LOCK` FatFs
refuses to unlink an open file (`FR_LOCKED`). `BAD_ARGS` is reachable from this
builder and from list/stat when no path was staged — see the status-code
appendix, which says where each code can and cannot appear.

## Still unverified / not found in code

- ~~Payload layouts of the list, stat, free-space and delete responses~~ —
  resolved: see the appendix below.
- **Behaviour when three statuses are pending at once.** `pendingStatus[]` is
  **two** deep, and `sdFtQueueStatus` overwrites the last slot when full rather
  than dropping the new entry. Two outstanding statuses is the supersede case
  (old window's `SUPERSEDED` plus the new window's terminal status); a third
  would overwrite the second. Whether that is reachable was not established.
- **Whether transfer during logging will be permitted.** The idle-only
  restriction is a deliberate current constraint, not an inherent one; a
  concurrent-transfer change would depend on the SD write path tolerating an
  interleaved reader.
- ~~The CRC used by `sdFtCalcCrc`~~ — resolved: it is `platform_crcData16`,
  the 16-bit-length variant of the comms CRC — same `CRC_INIT` `0xB0CA`, same
  odd-length zero pad. Neither platform overrides `platform_crcData16`, so on
  both it is the weak default in `Platform/platform_api.c`, which delegates to
  `ShimSwCrc_calc16` in `CRC/shimmer_swCrc.c`. That delegation is the point:
  the loop lives in the same translation unit as the per-byte step so the
  compiler inlines it, and neither firmware builds with LTO. Before DEV-1003
  the loop was open-coded in `platform_api.c` and paid a call per byte —
  ~25 cycles/byte against ~16 now, or 537 µs down to 344 µs for a full
  1031-byte block at 48 MHz. This is the largest CRC workload in the firmware
  by an order of magnitude, and the only one where the cost was measurable.
- **`SD_FT_STATUS_BAD_ARGS` (`0xF2`).** Returned by the three one-shot
  commands when no path has been staged — `SD_LIST_DIR`, `SD_FILE_STAT` and
  `SD_DELETE` each open with
  `status = stagedPathValid ? sdFtAccessCheck() : SD_FT_STATUS_BAD_ARGS`
  (`shimmer_sd_file_transfer.c:674, :775, :846`) — and once more by
  `SD_DELETE` for a path `sdFtIsDeletablePath()` refuses (`:851`). A host must
  handle `0xF2` on those three responses.

  It is NOT used in the read path: an argument fault there produces
  `SD_FT_XFER_DENIED` instead.
