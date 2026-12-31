# Hardware-in-the-loop tests and the release gate

Tests that run against real Shimmer units on a bench, and the gate that turns
their results into the decision to publish a release. The rules and the report
format are in [docs/SHIMMER3_TEST_PROCEDURE.md](../../docs/SHIMMER3_TEST_PROCEDURE.md) §10.

## Testing a release candidate

```
python Test/hil/run_rc.py LogAndStream_Shimmer3R_v1.01.022            # flash, run smoke, write the report
python Test/hil/run_rc.py LogAndStream_Shimmer3R_v1.01.022 --upload   # ...and attach it to the pre-release
python Test/hil/run_rc.py <tag> --no-flash                           # the unit already runs the candidate
python Test/hil/run_rc.py <tag> --waive smoke.sd_log=ABC-123        # accept a known failure under an issue
python Test/hil/run_rc.py <tag> --waive release.imu_256hz@s3-a=ABC-1  # ...on that unit only
python Test/hil/hil_report.py waive <report> --waive smoke.sd_log=ABC-123  # ...decided after the run
python Test/hil/run_rc.py <tag> --manual-power                       # dock and undock by hand when prompted
```

An overnight soak of a Shimmer3R candidate, then of a Shimmer3 one (each run tests its own platform's units):

```
set HIL_SOAK_SCALE=3
python Test/hil/run_rc.py LogAndStream_Shimmer3R_v1.01.022 --no-flash --tier soak
python Test/hil/run_rc.py LogAndStream_Shimmer3_v1.01.007 --no-flash --tier soak
```

The Shimmer3 long log needs someone at the bench, because the Base6 cannot
take a unit off the dock. With `--attended` the soak tier includes it: the run
asks, aloud and on the terminal, for every Shimmer3 to be taken out of the
Base6, and after the log for them all to be put back, each in its own slot.
Answer each with Enter, or by creating the answer file it names ("Requests to
the operator", below). Without `--attended` the item is `not_covered` and the
run never waits on anyone:

```
python Test/hil/run_rc.py LogAndStream_Shimmer3_v1.01.007 --no-flash --tier soak --attended
```

The release tier's configuration matrix works the same way. `--tier release` runs the matrix for the
candidate's platform: `matrix/s3r_release.toml` on the Shimmer3Rs, configured over USB, or
`matrix/s3_release.toml` on each Base6 Shimmer3, configured over Bluetooth:

```
python Test/hil/run_rc.py LogAndStream_Shimmer3_v1.01.009 --no-flash --tier release
```

A failure in the report blocks the release, required item or not, unless it
carries a waiver. `--waive ITEM=ISSUE` puts the issue key into that item's
result when it fails or is not covered, as a manual sign-off's waiver does, and
the gate lists it as waived. A waiver for an item that passed is not used.

`ITEM=ISSUE` waives the item on every unit. `ITEM@UNIT=ISSUE` waives it on that
unit only. That's what a known fault of one radio or board needs, because a
whole-item waiver would also cover a regression on another unit. The item is
waived only when every unit that did not pass it is named, all under one issue,
since the gate takes one key per item. Each result lists its units' statuses
under `units`, so the reader can see which units a waiver covers.

A waiver decided after the run goes in with
`python Test/hil/hil_report.py waive <report> --waive ITEM[@UNIT]=ISSUE --by <name>`.
It follows the same rules. It keeps the original beside the report as
`<name>.json.before-waivers` (not `.json`, so nothing takes it for a report), and records each waiver it adds, with who and
when, under `run.waived_after_run`. A per-unit waiver needs the `units`
statuses, so on a report written before they existed only `ITEM=ISSUE` applies.

A failure the bench, the host or the harness caused, which a later run on the
same bench passed, needs no waiver. Attach a `hil-disposition*.json` beside the
reports instead, naming the failing report, the item, the cause class and a
reason. The gate then lists the failure as failed, then passed, and doesn't
block on it. The format and the rules are in `docs/SHIMMER3_TEST_PROCEDURE.md`
§10.2. Leave the failing report attached: the disposition points at it.

Output goes to `Test/hil/out/<tag>/<time>/`: the image, `build-info.json`, the
pytest log and `hil-report-<bench>.json`.

Without the runner:

```
python -m pytest Test/hil/tests -m smoke --candidate build-info.json --hil-report hil-report.json
```

A run without `--candidate` still tests, but writes no report: a report that
cannot name the build it tested is not evidence about any build.

A report also records what it ran on, under `run.hardware`: the PC, the
bench's fixed kit and each unit tested. Each unit carries the `radio` its
`rig.toml` gives it and, beside it, `radio_reported`: the Bluetooth module
firmware the unit reported over its dock before its first test. From v1.01.027
a Shimmer3R appends an Infineon test build's name there
(`CYW20820 app=v01.04.18.18, ..., build=test_254`); a Shimmer3 gives its RN42
or RN4678 banner. A unit that could not be read that way has `radio_unread`
with the reason instead, and is tested all the same.

For the items no rig covers yet, a person records a sign-off with
`hil_signoff.py --tag <tag> --upload`.

When something fails, `--triage` (or `python Test/hil/triage.py <run dir>`)
asks Claude for a classification of each failing item and writes `triage.md`
beside the report. `--dry-run` writes the prompt and sends nothing. It needs
the Claude Code CLI signed in. It is found on PATH, inside the Claude desktop
app, or at `[triage] claude` in `rig.toml`. Triage is advice; the gate does not
read it.

`[triage]` in `rig.toml` names the bench's known-issues file, its bench facts,
the firmware checkouts the model may read, and a spending cap
(`budget_usd`, default 2).

## Checking an open defect

`tests/test_defects.py` holds checks that reproduce defects already filed, one
report item per ticket (`defect.dev1327_mag_rate_220hz` and so on). Each fails
while its defect is there, so they carry the `defect` marker, which no release
tier selects:

```
python -m pytest Test/hil/tests/test_defects.py -m defect -rA
python -m pytest Test/hil/tests/test_defects.py -m defect -k dev1327 --unit s3-rn42-615
```

What a check changes on a unit it puts back before the next one starts. When a
fix makes its check pass, move the check into its platform's tier, and into
`required/` if it should gate releases, in the same PR as the fix.

## One run per bench PC

A bench PC is shared: one Bluetooth adapter, one hub, one Base6, and the
Verisense harness (verisense-firmware `Test/hil/`) beside this one. Two runs
here that opened the same COM port in November 2026 both wrote invalid
reports. So (`rig/lock.py`, DEV-1603):

- **A run holds the PC's bench lock.** It is the file
  `%PROGRAMDATA%\shimmer-hil\bench.lock` (`$HIL_BENCH_LOCK` moves it), not one
  beside a checkout. The Verisense harness takes the same file, so a run of
  either harness keeps out the other, and two checkouts keep each other out.
  - `run_rc.py` takes it before it downloads anything and holds it through
    flashing and pytest. Its pytest inherits it by a token in
    `$HIL_BENCH_LOCK_HELD`.
  - pytest run on its own takes it after collection, once an item will run on
    the bench. The offline tests take nothing.
  - A run that finds the lock held names the holder and stops with exit
    status 4. The OS drops the lock when its holder ends, so a crashed run
    leaves nothing to clear.
  - A script that drives the bench directly takes it the same way:
    `with BenchLock().acquire("experiment: <what>"):`.
- **A held port stops the run before it starts.** This covers each tested
  Shimmer3R's USB port, and the Base6's multiplexer and dock UART when a
  Shimmer3 is tested. If another program holds one (Consensys, a serial
  terminal, a harness that takes no lock), the run would only collect
  timeouts. The Base6's channel C is not opened to check, since opening it
  toggles a slot's reset lines. Neither is a Bluetooth port, since opening one
  connects to the unit.
- **The report says how the bench was held:** `run.bench_lock` is `held`, or
  names the `run_rc.py` it inherited from. A run that did not hold the lock
  writes no report.

## Requests to the operator

A run asks for hands with `--manual-power` or on a bench without a hub, and for
the Shimmer3 long log with `--attended` (`rig/operator.py`, DEV-1620). Each
request is:
- **spoken aloud and printed** as one line past pytest's capture, so it shows at
  once on a terminal and through `run_rc.py`;
- **answered by Enter** in the console the run started from. On Windows it is
  read from the console itself, so neither pytest's capture nor a wrapper's
  pipe stands in the way;
- **or answered by the answer file** the request names, from another session,
  a script or over SSH. Creating it answers the request, and the run removes
  it:

  ```
  New-Item -ItemType File "$env:PROGRAMDATA\shimmer-hil\answer"
  ```

The file sits beside the bench lock (`$HIL_ANSWER_FILE` moves it). Only the run
that holds the lock asks, so the Verisense harness uses the same file. An answer
from before the request is not taken for it: a stale answer file is removed,
and keys pressed earlier are discarded.

## Setting up a bench

1. `pip install pytest pyserial tomli bleak` (Python 3.10+; `tomli` only before 3.11; `bleak` for
   the Shimmer3R's BLE items, which are `not_covered` without it).
2. Copy `rig.example.toml` to `rig.toml` (git-ignored), or keep it anywhere and
   set `HIL_RIG`. Describe each unit by MAC and USB serial, never by COM number.
3. Pair each unit's Bluetooth once in Windows. Current LogAndStream asks for
   no PIN; only a unit with SD sync enabled uses the legacy "1234". The
   classic items need the **classic** side, which creates a "Standard Serial
   over Bluetooth link" COM port. A dual-mode unit (a Shimmer3 with an RN4678,
   or a Shimmer3R) is listed twice under the same name; the BLE entry is the
   one shown with a **PC** icon. Pairing only that one creates GATT services
   and no COM port, and the classic items then report not_covered.
   `python -m serial.tools.list_ports -v` should show a BTHENUM port whose
   hardware ID contains the unit's MAC. `smoke.ble_throughput` needs no
   pairing at all: it connects over BLE by the unit's MAC, through bleak, and
   needs the unit not connected to any other host.
4. The run sets each unit's configuration up itself, and puts the unit's own
   back after the last test (`rig/btmode.py`). A unit that cannot be put back
   fails the run. A unit the run cannot reach at the start fails its own items
   only, and the other units run. That means its dock doesn't answer, or its
   port or drive is gone or never came.
   - **Every Shimmer3R starts from the baseline** (`rig/baseline.py`,
     DEV-1463): the firmware's default configuration, with the unit's own
     calibration, name, MAC, Bluetooth baud and PIN bytes, and TCXO bit. It is
     written over the dock before the first test and read back; a byte the
     firmware changed stops the run.
     - Without it, a test inherits whatever the unit's last bench session left
       in InfoMem: a trigger mode in byte 232, audio or the sound level in
       byte 233, other ranges, an auto-stop.
     - `run.unit_config` in the report names the baseline.
     - `--keep-unit-config` starts each unit from its own configuration
       instead, for an experiment that needs it.
   - **Units configured for SD sync, or with Bluetooth disabled, keep their
     radio off.** For each unit whose tests need Bluetooth, those two bits of
     InfoMem byte 217 are cleared. The baseline has both clear already. The
     unit is then reset, because the firmware reads them only at boot, and
     reset again after its InfoMem is written back. A unit whose own
     configuration had neither set is never reset.
   - **The restore is checked byte for byte.** The read-back must match
     everywhere but byte 230 bit 0, `flagWriteCfgToSd`, which the firmware
     sets itself on every configuration write. That bit differing is
     expected, not a failed restore.
   - **How a unit is reset.** A Shimmer3 through its Base6 slot. A Shimmer3R
     through its ST-Link if `rig.toml` names one, otherwise through the ST
     bootloader.
5. Close STM32CubeIDE, Consensys and Phone Link before a release run. The
   suite warns if any of them, or the Phone Service, is running, and the
   report lists them under `run.interference`. The IDE pages every Bluetooth
   COM port when USB devices arrive, which distorts Bluetooth timing for most
   of a minute. Phone Link and the Phone Service use the PC's one Bluetooth
   adapter to reach a phone.

What the bench lacks is not a failure. Each test declares what it needs
(`@pytest.mark.hil("smoke.sd_log", needs=[...])`); on a bench without, say, the
managed hub, the item is reported `not_covered` and another bench's report has
to cover it. `--manual-power` makes the operator the dock: the suite prompts to
plug and unplug. Items that need hands whatever the bench has, such as the
Shimmer3 long log, need `attended`, which `--attended` (or `--manual-power`)
supplies.

## Layout

| Path | What |
|---|---|
| `hil_gate.py`, `required/` | The release gate and the items it requires |
| `hil_signoff.py` | Manual sign-off, written as a report |
| `hil_report.py`, `conftest.py` | Turns pytest outcomes into a report; capability checks |
| `rig/lock.py` | The PC's bench lock, shared with the Verisense harness, and the check that no other program holds a port the run needs ("One run per bench PC") |
| `rig/config.py` | `rig.toml` |
| `rig/operator.py` | Requests to the operator: one line, answered by Enter in the run's console or by the answer file it names ("Requests to the operator") |
| `rig/power.py` | Hub port power (through bench-tools `hub/hubctl.py`), or the operator: one unit at a time, or a group of Shimmer3s taken out of the Base6 and put back with one request each way (`OperatorDock`). `speak` says a request aloud |
| `rig/dock.py` | The dock protocol over the Shimmer3R USB CDC port. The port is configured when it opens and again only for a different reply timeout: each reconfigure sends the unit CDC control requests (DEV-1368) |
| `rig/bt.py` | Bluetooth SPP: commands, status, streaming with timestamp checks, and commands sent mid-stream; configuration as a host writes it (InfoMem, the calibration dump, the rate, sensor and per-setting commands) |
| `rig/midstream.py` | SD logs started and stopped inside a stream: the command schedule, and the stamps judged across each start (steps back, grid moves) |
| `rig/throughput.py` | Bluetooth throughput: the firmware's data-rate test, and a stream that outruns the link, against each unit's baseline |
| `rig/s3r_usb.py` | Finds a Shimmer3R's CDC port and SD drive by USB serial. The drive comes from Get-Disk, or from Win32_DiskDrive when Get-Disk does not list the unit: on one bench Get-Disk has listed no disks at all for minutes, and listed a unit back from a long log minutes late. `wait_usb_settled` waits for both the port and the drive. A docked stream takes the unit's USB away until it stops, and the port can return before the rest of the device. So call `wait_usb_settled` before the first dock exchange after sensing or a re-dock (DEV-1368, TEST_PROCEDURE §10.4). Run those exchanges in `stall_named`: a failure within 35 s of the unit's USB arrival is checked against System event 7011 and, inside a host service stall, raised as `HostServiceStall` naming it. It is still a failure (bench-tools `hil/known_issues.md`) |
| `rig/usb_throughput.py` | The SD card's write and read rates over USB mass storage, timed around the PC's file cache |
| `rig/sd_transfer.py` | Shimmer3R SD file transfer over Bluetooth: the directory listing, which puts the card under the transfer's hold until the disconnect |
| `rig/sdfile.py` | Reads a Shimmer3 or Shimmer3R SD data file and checks its records. A Shimmer3 file lists no channels, so its layout is rebuilt from the header's sensor bitmaps and `rig/s3_config.py`'s channel order |
| `rig/shared_log.py` | Several undocked units logging at once (`soak.long_log`). Bluetooth starts and stops each log one unit at a time, and the run waits once. A unit's failure stays with that unit. Every unit taken off the dock is put back, and every unit's configuration restored, whatever fails |
| `rig/s3_long_log.py` | The Shimmer3's steps for `shared_log`: an undock-start configuration over the dock, the operator taking the units out, Bluetooth confirming and stopping each log, each session found in the log's own trial folder and copied off the card. Units are found by MAC wherever they were put back. A unit asked to move between slots after the log may write a short session of its own on that undock; the log's session is then the lowest-numbered new one, and the rest are noted, not judged |
| `rig/s3_card.py` | A docked Shimmer3's SD card through the Base6's USB card reader (`SDC`): finds the reader's drive, retries while the mount comes and goes after a re-dock, copies a session off |
| `rig/events.py` | The event channel: byte 232 as the firmware keeps it (INFOMEM §8.3), an event file checked against its data file with Extras' `shimmer_event_file.py`, and the Bluetooth record frames and status (TEST_PROCEDURE §5.12) |
| `rig/flash.py` | Flashes a Shimmer3R by USB DFU or SWD, then confirms the version. USB DFU flashes only a DFU device that appeared after this unit was sent to its bootloader, and only if it is the only one |
| `rig/s3r_uart_bsl.py` | Flashes a Shimmer3R in a dock through ST's ROM UART bootloader (AN3155), as Consensys does. It needs no USB-C cable, no ST-Link and no working firmware, so it recovers a unit that no longer boots. The steps: erase every flash page below the settings area, write, read back, reset into the image, then confirm the version over the dock UART (BUILD_AND_PROGRAMMING §5.2). The configuration and calibration are in the last 32 KB of internal flash; it reads them before and after the erase and stops if they changed. `--mass-erase` wipes them as well. Checked on the bench in a single dock and in a Base6 slot (about 3 min at 115200 either way). From `Test/hil`: `python -m rig.s3r_uart_bsl --dock <FT2232 serial> image.hex --expect 1.01.030`, or `--base6 <FT4232 serial> --slot n` |
| `rig/s3_slots.py` | Finds each Shimmer3 in the Base6 by the MAC it reports over the dock, at the start of a run and before flashing, and points the unit at the slot it answers in. Units put back by hand have gone into each other's slots, and would otherwise be configured, reset and tested as each other. A unit found nowhere whose slot holds another unit loses its slot for the run, so its dock tests are `not_covered` |
| `rig/base6.py` | Base6 slot mux: which slots are occupied, select one (its SD card with the Shimmer, `SDP`) or give its card to the USB reader (`SDC`), mask its BSL lines |
| `rig/msp430_bsl.py` | MSP430 ROM bootloader client (port of Consensys's): erase, write, CRC-verify |
| `rig/s3_flash.py` | Flashes a Shimmer3 in a Base6 slot, backing up and restoring its InfoMem; restores a unit's InfoMem over the dock after a test |
| `rig/s3_config.py` | Shimmer3 InfoMem fields the matrix varies, the ODRs a host derives for a rate (Shimmer3 firmware does not raise them), calibration blocks from the dump, and the channel order an inquiry should report |
| `rig/s3r_config.py` | Shimmer3R InfoMem fields the matrix varies: rate, sensors, ranges, the audio mode, and the ODRs to check |
| `rig/s3r_audio.py` | A logging session's audio files (`audio/`): paired with the data file, closed cleanly, on the Shimmer clock, and agreeing with the audio status. Deletes the session's WAV once checked |
| `rig/s3r_boards.py` | Which optional sensors a Shimmer3R board has fitted (ported from Boards/shimmer_boards.c) |
| `rig/decode.py` | Packets or SD records to per-channel arrays; calibration from a blob, an SD header or InfoMem |
| `rig/signals.py` | Checks on a resting unit: 1 g, gyro ≈ 0, stuck/staircase/saturated axes, VBatt |
| `matrix/s3r_release.toml` | The Shimmer3R release matrix: one row per configuration |
| `matrix/s3_release.toml` | The Shimmer3 release matrix: stream rows, each configured over Bluetooth by InfoMem or by the individual commands |
| `tests/` | The tests, marked `smoke` (Shimmer3R), `fleet` (Shimmer3), `release` (each platform's matrix, and the event channel's items), `soak` (long-running, advisory; `HIL_SOAK_SCALE` sets the length) or `defect` (open defects, in no release tier) |
| `triage.py` | Claude triage of a failed run: advice in `triage.md`, never a verdict |
| `test_hil_*.py` | Unit tests for the above that need no hardware; run by `make -C Test/host` |

## Throughput baselines

`fleet.bt_throughput` and `smoke.bt_throughput` measure two figures for each
unit:

- `link_bytes_per_s`: what the firmware's own data-rate test gets through the
  link;
- `stream_samples_per_s`: how many samples arrive per second of a 1024 Hz
  stream with LN accel, gyro, mag, WR accel and VBatt. That load outruns every
  shipped Shimmer3 radio.

Each unit is judged against figures for the same bench, recorded in
`rig.toml`. Once a bench has baselines, keep its `rig.toml` somewhere
versioned and point `HIL_RIG` at it, so every checkout and colleague reads
the same figures. Ours is `hil/rig-<bench>.toml` in the private bench-tools
repository, beside its known-issues file.

A Shimmer3's figures are what the last release gave on that unit:

```toml
[[unit]]
name = "s3-rn42-615"
# ...
throughput = { link_bytes_per_s = 39315, stream_samples_per_s = 989.1 }
```

A Shimmer3R's link rate follows its IF820 module build, and re-flashing the
module changes that build. So its figures go in a row per build, and each
unit's `radio` names its build exactly. TEST_PROCEDURE §5.5 has the reference
figures. Take a row's KB/s × 1024, and the low end of each range:

```toml
[throughput_by_radio]
"IF820 v1.4.16.16" = { link_bytes_per_s = 156672, tolerance = 0.10 }   # 153-154 KB/s
"IF820 v1.4.18.18" = { link_bytes_per_s = 77824, tolerance = 0.10 }    # 76-77 KB/s, public release
"IF820 v1.4.18.18 test_254" = { link_bytes_per_s = ..., tolerance = 0.10 }

[[unit]]
name = "s3r-a"
radio = "IF820 v1.4.16.16"
```

- **Module check:** before measuring, the item checks the module against
  `radio`, because `radio` picks the baseline.
  - The module must report the version `radio` names.
  - A test build reports its release's version, so give each test build its
    own key: the build's name, as the module reports it, after the version,
    e.g. `"IF820 v1.4.18.18 test_254"`.
  - From v1.01.027 the Shimmer3R appends a test build's name to the module
    string (`..., hardware=0xf1, build=test_254`), and a public release
    appends nothing. So test builds can now be told apart: a build that
    `radio` names must be the one reported, or the item fails. A build the
    module reports that `radio` does not name, or one `radio` names that the
    module does not report, goes into the item's note.
  - Older firmware reports no build, whatever the module runs. Against it
    only the figures tell test builds apart.
  - Keep `radio` up to date when a unit's module is re-flashed. The report
    records what each module reported (`radio_reported`), but the baseline
    still comes from `radio`.
- **Overrides:** a unit's own `throughput` overrides its radio row key by
  key.

`smoke.ble_throughput` makes the same two measurements over the Shimmer3R's
BLE link: the IF820's CYSPP serial service, with data as notifications, as
the web SDK receives it (`rig/ble.py`). Its figures go in tables of their own,
`[ble_throughput_by_radio]` and a unit's `ble_throughput`, keyed and judged
the same way. They are kept apart because a BLE figure depends on the
connection the host negotiates as well as on the module build:

```toml
[ble_throughput_by_radio]
"IF820 v1.4.16.16" = { link_bytes_per_s = ..., stream_samples_per_s = ..., tolerance = 0.10 }
```

`smoke.usb_throughput` measures the Shimmer3R's SD card over USB mass
storage, as a customer offloads a recording: a 32 MiB file written and read
back around the PC's file cache, compared, then removed. Its two figures,
`usb_write_bytes_per_s` and `usb_read_bytes_per_s`, are the unit's own only.
The card sets them more than any build, so there is no table by build, and a
new card means recording them again:

```toml
[[unit]]
name = "s3r-a"
usb_throughput = { usb_write_bytes_per_s = ..., usb_read_bytes_per_s = ..., tolerance = 0.10 }
```

How each figure is judged:

- **Below:** a figure more than 5% below its baseline fails. A row with its
  own `tolerance` uses that instead; the Shimmer3R rows use 10%, for the
  day-to-day spread §5.5 records.
- **Above:** one more than the same tolerance above is noted, to be recorded
  once that build is released.
- **No baseline:** the unit is reported `not_covered`, and the reason carries
  the line to paste. Take it from a run of the released image, not a
  candidate.

**A shortfall is a finding, not yet a verdict.** On the RN42 v6.15 a
saturated stream's throughput moves with the timing of the firmware's data
path. Two functionally correct changes cost 10-20% this way, and each build
repeats its figure within a fraction of a percent. So confirm a shortfall
with an interleaved A/B of the release and the candidate on that unit before
acting on it. Bench conditions move the figures too:
- close STM32CubeIDE and Consensys;
- keep other Bluetooth links on the PC idle during the run.

## What a timestamp check counts

Each sample stamp is placed on the sampling grid by its distance from the
first stamp (`rig/bt.py`, `classify_step`). A stamp less than three quarters
of a period late keeps its slot, because interrupt latency makes stamps late,
never early; exactly three quarters late counts as the next slot. Stamps are then sorted three ways:

- **lost samples:** a stamp skips a slot. The grid keeps its phase through a
  stall, so a lost sample is still counted when the stamp after it is on time
  or a tick early;
- **duplicates:** a stamp lands in a slot already taken, or before it;
- **jitter:** a stamp is off its slot by more than a tick.

So a sample stamped late - a long step then a short one - is one late stamp,
not a lost sample and a duplicate. That includes one exactly half a period
late, which a bench run showed. Smoke tests fail on any loss or duplicate, and
on jitter beyond a quarter period.

A stamp three quarters of a period late or more is first counted in the next
slot, with its own slot lost. If the next stamp lands in that same slot, the
first is counted again as late for the slot it skipped: jitter, with no loss
and no duplicate. At 4096 Hz the DEV-1464 battery alarm stamped one sample 6
ticks late in an 8-tick period, and the next on time. Without this, each alarm
read as a lost sample and a duplicate. Only the stamp just before can be
revised. `classify_step` returns how late it now counts, so the callers that
report each step (`rig/midstream.py`, `rig/sdfile.py`, `bt.gap_positions`)
take back what they reported for it.

The `sd_start_midstream` items and `smoke.sd_clock_set_midstream`
(`rig/midstream.py`) look for two more things, because a log start or a clock
set mid-stream can re-phase the stream:

- **steps back:** a stamp at or behind the one before it. A host that unwraps
  the counter can take one for a wrap;
- **grid moves:** a new offset from the grid that the next three stamps keep.
  One stamp off and back is jitter.

The grid is moved at each move found, before the steps are sorted as above, so
one move is reported once, not as jitter on every stamp after it.

## Which bytes are packets

A stream is framed by length: a packet is a 0x00, then the stamp and the
channels, and the next frame starts with 0x00, an ACK or a NACK. A NACK there
is a command sent mid-stream being refused, such as a log start the unit cannot
carry out (DEV-1431). Its link CRC is checked as an ACK's is, and it is counted
in `nacks`, not `resyncs`. `midstream.judge` takes an ACK or a NACK as the reply
to a log start, and only an ACK for anything else. A 0x00 can also be a
data byte, so each frame is confirmed before it is accepted (`rig/bt.py`,
`BtLink.stream`). With a link CRC on, the CRC confirms it. Without one, the
stamps do, through `_stamps_frame`:

- **In step**, straight after a packet: a stamp a plausible number of periods
  on is a packet. So is one off the grid when the next frame is back on the
  old grid and the one after that follows it: a late stamp, judged as jitter
  above (DEV-1464: one stamp 9-13 ticks late at each battery alarm).
- **Searching**, after bytes that did not frame: a candidate needs its step
  and the two frames after it, each a step of at most `CONFIRM_MAX_PERIODS`
  periods on. With its step alone, the search once accepted a false frame
  inside the data, and the rest of the stream then failed to frame: 380 KB
  of a 90 s capture.

Bytes that do not frame are counted in `resyncs`, and the first few are kept
in `misframes`. A packet one byte short shows as `plen - 1` of them. Three
things still misframe without a CRC: a moved grid, and a late stamp within
two packets of a reply or of the stream's end. The `sd_start_midstream` items
run with the CRC on for the first. `test_hil_framing.py` replays streams
captured on the bench (`testdata/`).

`run_rc.py` expects every unit it flashes to be docked (on USB) when it starts,
as the tests do, and stops before flashing anything if one is not.
