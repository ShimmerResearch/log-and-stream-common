# Firmware update (Shimmer3R, DEV-699 and DEV-1178)

Host-side tools and tests for the Shimmer3R firmware update, over two links:

- **USB-C:** dock component `0x0C`, described in `docs/SHIMMER3R_FIRMWARE_UPDATE.md` §7. That document is in the open DEV-699 pull requests (#296 copy-install, #298 A/B slots), not yet on `main`.
- **Bluetooth Classic and BLE:** opcodes `0xE2`-`0xE8`, described in `docs/SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md`. That document is in the open DEV-1178 pull request (#303), not yet on `main`.

All the testing for these is tracked in DEV-1667.

| File | What |
|---|---|
| `../Shimmer_common/shimmer_fw_update.py` | The update client, shared by every script that needs it. See below. |
| `test_fw_update.py` | **The bench suite:** one test per case of the DEV-1667 test architecture, run against a unit. See "Running the bench suite". |
| `fwu_bench.py` | What the bench suite stands on: the status-page decoder, the boot-decision model, the invariant checks, the ST-Link and ST's DFU, operator prompts, evidence and recovery. Also a small command line (`state`, `records`, `switch`, `recover`). |
| `fwu_bench.example.json` | An example bench file. Copy it to `C:\hil\fwu-bench.json` and fill it in. |
| `test_fw_update_offline.py` | Unit tests for the image handling, the USB commands and the dock frames. |
| `test_fw_update_bt_offline.py` | Unit tests for the Bluetooth commands and the host's retry rules, against the document's own bytes and a simulated unit. It also runs the bench suite's own Bluetooth cases on that unit, with and without the DEV-1645 fault. |
| `test_fw_update_bench_offline.py` | Unit tests for `fwu_bench.py`, and checks on the suite's shape: one test per item, the runs, every case skipping without a bench. |

The three `*_offline.py` files need no unit, and `make -C Test/host test` runs them, so CI does too.

## The update client

**What it does**

- **USB:** the dock protocol frames on the unit's COM port, and the update commands over them.
- **Bluetooth:** each command at its fixed length with its CRC-16, and every reply shape in every reply-CRC mode. It follows the host rules:
  - resend after result 17;
  - when nothing answers or the link drops, reconnect and read the status, then send the command again only if the unit did not have it;
  - after three retries, or 60 s, abort. A reconnect or a status that fails counts as a retry.

  It also records how long each command's reply took.

  It works over any serial-like link: the paired Classic COM port, or `Test/hil/rig/ble.BleSerial` for BLE.
- **Choosing the image:** the image a host sends out of a release hex, for either flash layout.
- **Test images:** images that fail in one chosen way.
- **Running an update:** sending an image, with resume, and waiting through the reset for the outcome.
- **ST-Link:** reading or erasing the update records.

**Which image a host sends**

- **A/B slots:** the build for the slot the unit is not running from. The capability reply names the running slot.
- **Copy-install:** the image at `0x08008000`.

`release_image()` picks the right one from either release file.

**Test images.** These are made from a real build by changing its header or adding 16 bytes of code, then recomputing the CRC:

- another version;
- a bad CRC;
- a wrong product, link address or magic;
- an image that hangs at start-up;
- an image that resets itself at start-up.

## Running the bench suite

**The bench.** One Shimmer3R with its battery, an ST-Link on its SWD pins, a USB-C cable and, for the Bluetooth cases, the PC's Bluetooth (the unit paired for Classic, and `bleak` for BLE). The unit runs one option at a time. To move it to the other option, run `fwu_bench.py switch`: it saves infomem, mass-erases the chip, flashes the other build and writes infomem back. Never just flash the other hex over it, because the two options keep different records in the same pages.

**The bench file** (`C:\hil\fwu-bench.json`, or `--bench FILE`, or the `FWU_BENCH` variable) names the build under test (`release_hex` and its `layout`), the ST-Link and what else is wired. A case that needs something the file lacks skips and says what is missing:

- `attended: true` when an operator is present, for the cases that ask for the USB cable, the battery, the SD card or the button;
- `baseline_hex`, a release from before the boot stage;
- `debug_hex`;
- `test_builds` (`hang_after_start`, `crash_loop`, `fault_injection`);
- `bt_classic_port`, `ble_mac` and `dock_port`;
- `usb_drive`, the unit's drive letter, for `drive_busy`. Only needed when the PC has more than one removable drive.

`battery` says what cuts the unit's power: `none` (no battery: unplugging USB-C cuts it), `wired` (the battery cannot be pulled, so the power-cut cases skip) or `removable` (the default). Cases that run on the battery skip on `none`.

**Running it.** The unit's USB-C COM port comes first, as in the other on-device suites:

```
python test_fw_update.py COM7 --run first-pass -v
python test_fw_update.py COM7 --run automated
python test_fw_update.py COM7 --run attended
python test_fw_update.py COM7 --run bluetooth
python test_fw_update.py COM7 -k rollback
python test_fw_update.py --list
```

| Run | What it runs |
|---|---|
| `first-pass` | The ten items that show an option works at all |
| `automated` | Every G1, G3 and G5 item that needs no operator |
| `attended` | Every G1, G3 and G5 item that prompts the operator |
| `option1` | The 52 items that verify option 1's own code (`option1-unattended`: the 38 with no operator; `option1-attended`: the 14 with one) |
| `option2` | The same 52 and the four only copy-install has (`busy_backup`, `reset_mid_copy`, `bt_reconnect`, `held_reset_logging`), 56 items, on an option 2 build with `layout` 2 (`option2-unattended`: 41; `option2-attended`: 15) |
| `verdicts` | `fwu.g1.vos` and `fwu.g1.torn_record` |
| `bluetooth` | The G4 items, over Classic and over BLE, and the G3 first-pass items again: on an option N + Bluetooth build (also `bluetooth-unattended`, `bluetooth-attended`) |
| `bluetooth-full` | The G4 items and the whole `option1` / `option2` list: once per option N + Bluetooth build, because it changes the Bluetooth receive code those items use too (also `-unattended`, `-attended`) |
| `all` | Everything |

**How a case judges the unit.** It uses what the firmware reports and what the flash holds. The flash is read through the ST-Link without stopping the unit, and decoded on the PC from the documents, not from the C code. The two must agree. After each step the suite checks the invariants, and it compares what the boot stage did with what the model says it must.

**Evidence and summary.** Each run writes a folder under `evidence_root`, with one folder per case. Each case folder holds every command and reply, every operator prompt, and the status pages before and after. The run's own folder holds `summary.txt` and `summary.json` (each item's result and the Jira ticket it ticks), and the timing tables.

**Recovery.** When a case leaves the unit off the build under test, the suite puts it back:

1. An update back over USB.
2. If that fails, the release through the ST-Link.
3. If that fails, a clean flash.

If none of these brings the unit back, the run stops and reports it out of service.

**The `fault_injection` test build** is the release with six faults the suite sets at run time, by writing `0xEC<mode:4><block:8><delay:12>` to TAMP_BKP16R through the ST-Link. When the fault strikes, the firmware changes the top byte to `0xED`; the suite requires that mark, because a word that reads 0 only shows that the backup registers were lost. It is never committed to the firmware.

| Mode | What the firmware does | Used by |
|---|---|---|
| 1 | The flagged read of that 16-byte block of the settings page fails, until the page is erased | `settings_bad_block` |
| 2 | Resets `delay` x 4 loop passes after a settings save starts programming that block (from RAM) | `settings_cut` |
| 3 | Pulses the Bluetooth module's reset, so the module restarts unasked | `bt_module_restart` |
| 4 | The next `block` writes to a status page fail: 1 is one copy of a record, 2 is both | `record_failed`, `end_record_failed` |
| 5 | Pulses the module's reset at every start, before it advertises; stays armed | `bt_module_limit` |
| 6 | A reset `delay` x 4 loop passes into the firmware's write to a status page, after `block` others | `record_cut` |

TAMP_BKP17R counts the settings reads that failed the flash error check (in modes 3 and 5, the pulses), so `settings_cut` also shows whether a reset can tear a write. `settings_bad_block`, `settings_cut`, `bt_reboot` and `bt_module_restart` cover two faults found by review on 22 Dec 2026. `settings_cut` also covers a page written only part-way: the blocks after the cut read blank, with no flash error. Both options write blocks 1 to 31 and then block 0, so a cut leaves the defaults or the whole new settings.

**The boot model** (`replay` and `predict` in `fwu_bench.py`) follows the approved record design of 23 Dec 2026 (every record stored twice), one record and one decision at a time. It was compared with the C code of option 1 (common `15e4f59`) and option 2 (common `fca9b3b`), built for the PC, on random record histories with records lost.

**What the suite does not test:** a very slow SD card, a flash error interrupt that arrives late (unless `settings_cut`'s sweep provokes one), a power loss within microseconds of a trial start, and the option bytes (watchdog and write protection), which it never changes.

**What the bench taught (option 1, unit C, 10-11 Dec 2026).** The suite has run on a unit. These are how it behaves now, and why:

- **ST's bootloader can lose the jump after a DFU Go (DEV-1316).** ST's ROM stops its USB for the leave, an SOF can overwrite its "jump" state, and it then idles with no USB presence at all; none of our code runs. Before each DFU Go the suite arms the hand-off block (resetCause 0, re-sealed; word 7 = `0xA5A5A5A5`; the entered-ST's-bootloader marker kept, since it gives route 3). If the unit does not come back, it captures the state first (VTOR, PC and R0-R3, RCC_CSR, FLASH_OPTR, the clock enables, the OTG_HS registers, the hand-off block and PH3 with their clocks on). It is scored DEV-1316 only with no USB presence, OTG `GAHBCFG` 0 with `DCTL.SDIS` set, and the armed block untouched: then an ST-Link reset, and the case's own checks assert the written image was adopted. Any other miss fails as a firmware fault. A designed entry into ST's bootloader has `GAHBCFG` 1, `SDIS` clear, and ST's DFU listed.
- **A third kind of 'no USB': a boot-stage reset loop** (review finding 1: an NMI per flash double-ECC error that resets at every boot). The PC sits in the boot stage (below slot A), the hand-off cause is a software reset and `failedStarts` does not rise. Whenever a unit has no USB at all, after a DFU Go or at the end of any case, the suite samples the PC and the hand-off (`probe_reset_loop`) before recovering it, and names the class in the report.
- **The update floor** (`FLOORS`) is v1.01.031 for both options. `refusals` checks a version one below it.
- **The reset after End waits for the USB drive.** It comes about 2 s after End, or once the PC has left the unit's drive alone for 10 s, and at most about 62 s after End. A restart held for Bluetooth waits for the drive with no limit.
- **The boot-loop limit.** Ten starts in a row that never reach healthy (about 42 s after a reset on unit C) send the unit to ST's bootloader, as designed. Every case therefore ends by waiting until the hand-off's `failedStarts` is 0.
- **Flash is written with the core held in reset** (`mode=UR`). A hot-plug write races the running code, and some files (the Debug combined hex) failed every time with "failed to download Sector[0]".
- **The dock's FTDI port is opened with DTR and RTS low** (`DockSerial(dock=True)`): they drive the unit's NRST and BOOT0. The USB-C CDC port must keep pyserial's default, DTR high, or the firmware does not answer.
- **Every record and the page header is stored twice**, and one good copy is enough. `damaged_copy` damages one copy at a time; `record_cut` resets the unit part-way through writing one. The boot stage's own record writes have no test build, so they are not cut.
- **An image the records already name is never adopted again** (SHIMMER3R_FIRMWARE_UPDATE.md 4.2), so `outside_flash` takes the first version up whose CRC no record names.
- **The firmware rewrites some infomem at its first start**: the Bluetooth baud default when it is 0, and the SD card's `sdlog.cfg` settings. The switch notes these rather than failing; the bench file's `infomem_master` should hold what the unit settles to.
- **`battery`** in the bench file says what cuts the power (`none`, `wired`, `removable`), and **`answer_file`** lets an operator's answers come from a file, so a person relaying through a chat can drive the attended cases.

## The Bluetooth cases (G4)

They need an option N + Bluetooth build. The code is on two local branches (DEV-1178); no image has been built from them, and none of these cases has run on a unit.

There are 35, and 34 apply to each option: `wrong_slot` is option 1 only, `busy` option 2 only. Four need an operator: `battery`, `update_battery` and `logging_battery` need a unit with a battery, `power_cut` one whose power can be cut. Leave `ble_mac` out of the bench file and the BLE copies skip.

**Order.** The suite runs them in the order written: capability, the normal Bluetooth commands, then the cut-off command cases. If a cut-off command case fails, stop there: every later case that drops the link depends on the same thing.

**A command cut off by a dropped link (DEV-1645).** On firmware without a fix, the unit goes on waiting for the rest of the command, and the next connection's commands are lost in it. Three cases check that it does not:

| Case | Command cut off | Cut after |
|---|---|---|
| `cut_command` | A data block (56 bytes), an abort (3) and a start (16) | 1, 28 and 55; 1 and 2; 8 |
| `cut_settings` | A settings write (132 bytes) with no update open | 2, 12 and 131 |
| `parser_stall` | A data block, and the update carries on | 28 |

- They expect a fixed unit. The two Bluetooth branches carry a local stand-in for the fix, which has only been simulated.
- The next command is sent **once**. A retry would hide a lost command.
- A round counts only when the ST-Link shows that the unit itself saw the disconnect and the new connection (`shimmerStatus.btConnected`). Otherwise the case fails as "inconclusive": Windows may have kept the link up.
- `cut_settings` writes what the settings already hold, compares them afterwards, and puts them back if they changed.
- After a failure the unit is reset through the ST-Link before anything else is sent to it.

**The first run on a new build**

- Set `bt_reply` to 10 under `timeouts` in the bench file. A reply slower than `bt_reply` (3 s by default) counts as lost, so the longest reply time cannot be measured past it.
- Run `test_bt_cmds.py` on the build without the Bluetooth update too, so that a failure already there is not blamed on it.
- Reset the unit before repeating `cut_command`: it uses about 28 update records, and only about 48 are certain to be free after a restart.

**Reading the results**

- `reply_times_classic.json` in the run's folder has the typical and longest reply time per command. A host's timeout must be longer than the longest.
- Firmware from before the boot stage does answer the capability command, with `FF 0F` and its settings bytes: it drops `E2 DB` and reads the last byte, `10`, as GET_CONFIG_SETUP_BYTES. A host must read that as "no Bluetooth update", the same as silence. `no_ota_firmware` accepts either.
- `bt_no_reply` in `summary.json` counts commands with no reply during whole updates; `bt_reopens` counts how often the PC's Bluetooth port had to be opened again. The port cannot be opened while the unit restarts, so most of these come from the cases that restart it (rollback, reset part-way through a download). A host must keep trying.
- `repeat_updates` runs ten updates; `bt_repeats` under `timeouts` in the bench file changes that.

## Two checks with an operator

Written from the code, not tried on a unit. The first is not a case yet; the second is `held_reset_logging`. Whoever runs the suite watches the unit through the ST-Link and says when to act.

**1. Option 1: the reset after End waits while the dock has the SD card.** Needs a unit with a working battery below 40 %, an SD card, USB-C, the ST-Link and the dock.

1. Take the unit out of the dock, plug USB-C in, wait for "ready".
2. The suite sends an update and End, and keeps the USB drive busy for a few seconds so the unit does not restart yet.
3. At "UNPLUG", pull USB-C within 10 s. The unit must stay on the old firmware: its battery is too low to start the new one.
4. At "DOCK", put the unit in the dock and leave it there.
5. Expected: no restart while the dock has the card, for at most 60 s; then one restart, and the new firmware runs and is confirmed. The seconds the drive was kept busy in step 2 count towards the 60.
6. At "UNDOCK", take it out and plug USB-C in.

Above 40 % the unit restarts as soon as USB-C is out, and nothing is tested: check the battery first.

**2. Option 2: a restart that must still run waits for a recording to end** (`held_reset_logging`). Needs a unit with a working battery, an SD card, the ST-Link, and logging by button turned on. The suite makes the restart due by writing one variable of the running firmware, so a real Bluetooth module failure is not tested.

1. Plug USB-C in, wait for the prompt.
2. Unplug USB-C and start logging with the button. Say whether the LEDs show logging.
3. Wait about 30 s. Expected: no restart.
4. At the prompt, stop logging with the button and leave USB-C out. Expected: one restart soon after.
5. At the prompt, plug USB-C back in. The suite checks that the recording is on the card.
6. The same once more with the kind of restart that is dropped. Expected: no restart at all.
