# Shimmer3 / Shimmer3R Firmware Test Procedure

What has to pass before a LogAndStream firmware build is released, who runs it,
and — as importantly — what each layer of testing cannot tell you.

> **Verified against** — the revisions these claims were read from. A pinned
> commit is a citation, not a claim of currency.
>
> - **Firmware:** `log-and-stream-common` @ `03db4a2` —
>   `Test/host/` in full, `.github/workflows/host-tests.yml`,
>   `.github/workflows/clang-format-check.yml`,
>   `.github/workflows/docs-in-step.yml`,
>   `Extras/python_scripts/` (the on-device suites).
> - **Platform firmware:** `shimmer3-firmware` @ `eb6c400`;
>   `shimmer3r-firmware` @ `4dc5253` — the release workflows and the
>   Shimmer3R CubeMX guard check.
> - **`test_platform_seam` and `check_weak_decls.py`:** `log-and-stream-common`
>   @ `f573f60` — `Test/host/test_platform_seam.c`,
>   `Test/host/check_weak_decls.py`, `Test/host/Makefile`.
> - **The release gate (§8, §10):** `log-and-stream-common` @ `42c4d9f` —
>   `Test/hil/` in full; `shimmer3-firmware` @ `578c9e6` and
>   `shimmer3r-firmware` @ `b12f711` — `build-release-firmware.yml` and
>   `promote-release.yml`, on their release-gate pull-request branches.
> - **What `build-check.yml` builds (§3):** `shimmer3-firmware` @ `f67cf0a`
>   and `shimmer3r-firmware` @ `c8c69e71`.
> - **Which configuration ships on Shimmer3 (§3, §3.1):** `shimmer3-firmware`
>   @ `de459e7` — `build-release-firmware.yml` and `promote-release.yml`, on
>   its pull-request branch.
> - **The Shimmer3 stream misframe and its fix (§5.5):** `log-and-stream-common`
>   @ `c8605fb` (`Comms/shimmer_bt_uart.c`) and @ `af66ed2`
>   (`Test/hil/rig/throughput.py`); `shimmer3-firmware` @ `4f90c7d`
>   (`Shimmer_Driver/RN4X/RN4X.c`). These are the pull-request revisions that
>   carry the fix. The figures are bench measurements of 19 Oct 2026, not
>   readings of source. They cover the v1.01.006 release
>   (`shimmer3-firmware` @ `LogAndStream_Shimmer3_v1.01.006`), main @ `c28fa8c`
>   built in its Release configuration, and each of the two with the fix.
> - **The USB throughput item (§10.4):** `log-and-stream-common` @ `a19d348`
>   (`Test/hil/rig/usb_throughput.py`, `Test/hil/tests/test_s3r_smoke.py`,
>   `Test/hil/rig/config.py`), on its pull-request branch.

> **How to read this document.** **S3** = Shimmer3 (MSP430F5437A); **S3R** =
> Shimmer3R (STM32U5A5VJTXQ). LogAndStream only — BtStream and SDLog are
> deprecated and are not covered.

**Source references:**

| Layer | Where it lives |
|---|---|
| Host tests | `Test/host/` (this repository), `make -C Test/host` |
| Host-test CI | `.github/workflows/host-tests.yml` |
| Formatting gate | `clang-format-check.yml`, all three repositories |
| Documentation gate | `.github/workflows/docs-in-step.yml` |
| Docs impact gate | `.github/workflows/docs-impact.yml`, the organization's check that a PR description answers its Docs impact section |
| Doc links gate | `.github/workflows/doc-links.yml`, the organization's check that links between docs still resolve |
| CubeMX guard (S3R) | `shimmer3r-firmware` `scripts/check_cubemx_guards.sh` |
| On-device suites | `Extras/python_scripts/` |
| Factory self-test | [SHIMMER3R_FACTORY_TEST_REPORT.md](SHIMMER3R_FACTORY_TEST_REPORT.md) |
| Release mechanics | [SHIMMER3_RELEASE_AND_VERSIONING.md](SHIMMER3_RELEASE_AND_VERSIONING.md) |
| Release gate | `Test/hil/` (§10); `promote-release.yml` in each platform repository |
| Build setup | [SHIMMER3_BUILD_AND_PROGRAMMING.md](SHIMMER3_BUILD_AND_PROGRAMMING.md) |

---

## 1. The shape of the problem

Three repositories, two MCUs, one shared library:

```
shimmer3-firmware  ──┐                        MSP430F5437A, Code Composer
                     ├── log-and-stream-common
shimmer3r-firmware ──┘                        STM32U5A5VJTXQ, STM32CubeIDE
```

Two things follow, and they shape everything below.

**Every change to the shared library ships to both platforms.** A change made
while thinking about one MCU lands on the other, and nothing in the shared
repository says so at edit time. This is the single largest source of
release-blocking surprises, so the first gate in §2 is a both-platform compile
and several host suites are built twice.

**The two platforms version and release independently.** A Shimmer3 release and
a Shimmer3R release are separate events with separate sign-offs, even when they
carry the same submodule commit. §7 is per platform.

### 1.1 The layers, and what each one is actually good for

| # | Layer | Runs | Catches | Blind to |
|---|---|---|---|---|
| 1 | Formatting and docs gates | Every push | Style drift; a behaviour change with no doc update | Everything about behaviour |
| 2 | Host tests | Every push, ~10 s | Logic: arithmetic, state machines, revision gates, protocol framing, hysteresis | Word sizes, peripherals, timing, power, radio |
| 3 | Platform builds | Per release, by hand | What only the real toolchains see — **MSP430 16-bit `int`**, section overflow, linker limits | Anything not exercised at runtime |
| 4 | On-device automated | Per release, per platform | The BT and dock protocols, SD transfer, end to end against real silicon | Long-run behaviour, power, RF range, multi-device |
| 5 | Functional, on hardware | Per release, per platform | Firmware behaviour that is per-model, per-radio or per-revision: packet layout, scaling, driver selection, radio bring-up | Hardware faults (that is §4.1's job), and whatever nobody thought to try |
| 6 | Host compatibility | Per release, both platforms | Whether the firmware still works with the host software customers have: Consensys, the Java driver, the web SDK | Nothing a host does not touch |

**Layer 6 is the one with the widest blast radius.** Layers 1-5 all ask whether
the firmware is correct. Layer 6 asks whether it is still *compatible*, which is
a different question with a different answer: a change can be entirely correct
and still break every customer's analysis, because the firmware carries no
compatibility logic and every gate is host-side (§6.1).

**No layer above replaces the one below it, and layer 2 is the one most often
mistaken for layer 3.** Host tests compile with a 32-bit `int`. The MSP430's is
16 bits. An expression that silently overflows on Shimmer3 is correct on the
host, every time. Only §3 catches that class of fault.

---

## 2. Gate 1 — automated, every push

All three repositories run these. Nothing here needs hardware, a vendor IDE or a
person, and nothing below should be started until they are green.

### 2.1 Formatting

`clang-format-check.yml`, in all three repositories, runs
`DoozyX/clang-format-lint-action` with **`inplace: True`** and then commits the
result back with `EndBug/add-and-commit`. So it does not fail a badly formatted
push — it **reformats it and pushes a "Committing clang-format changes" commit
on top**.

That is deliberate and it does save time — nobody applies formatting review
comments by hand. Three consequences worth knowing before a release:

- **A formatting commit appears on your branch after you pushed.** Pull before
  your next push, and **fetch before you build the commit you intend to
  release** — the tag must point at the formatted commit, not the one you pushed.
- **That commit gets no CI run of its own.** GitHub does not trigger workflows
  for pushes made with `GITHUB_TOKEN`, so the checks that passed ran on the
  *pre-format* tree. Harmless for whitespace; worth knowing it is not the tree
  the checks saw.
- **Fork pull requests are not covered.** All three workflows are `on: [push]`,
  with the `pull_request` block commented out, so an external contribution is
  never formatted.

It fires often — roughly **15% of commits in `log-and-stream-common`** are
auto-format commits, and they consistently touch a subset of the files the
preceding commit touched. That is the formatter not being run before pushing,
not a tooling fault.

**The fix is the checked-in `pre-commit` hook.** One command per clone —
`.githooks/install.sh`, or `.githooks\install.bat` on Windows — after which the
`.c`/`.h` files staged for a commit are clang-formatted and re-staged as part of
that commit. The bot commit never appears, your branch never moves under you,
and the diff that is reviewed is the diff that ships. It needs nothing installed
on Windows: Git for Windows supplies the shell and the formatter is already in
the clone at `Extras/clang-format-all-win64/clang-format.exe`.

It is a convenience, not a gate — it never blocks a commit, `--no-verify`
bypasses it, and a fresh clone has it off until someone runs the installer.
**That is why the CI auto-fix stays**: the hook removes the round-trip for the
common case, CI catches everyone else, including the fork PRs the hook cannot
reach. `.githooks/README.md` has the rest, including why a partly staged file
(`git add -p`) is deliberately left alone.

**What is formatted, and by which clang-format, lives in one file.**
`.clang-format-exclude` at each repository root names the clang-format version,
the source directory and the paths clang-format must not touch; the workflow
and the hook read it through `scripts/clang-format-exclude.sh`, and the `.bat`
reads it directly. It replaced
three hand-maintained copies that had already drifted — the workflow and the
`.bat` disagreed about `lis303ah-pid` and about how `ezsapi` was spelled. The
conversion was checked by comparing the excluded file set before and after over
every `.c`/`.h` in each repository: identical, 449 files on Shimmer3R and 74 on
Shimmer3.

- Shimmer3 / Shimmer3R whole-project format: `Extras/clang-format-all-win64/LogAndStream-Shimmer3*.bat`
- Shimmer3R IDE profile: `STM32CubeIDE_Format_Profile.xml` at the repo root
- `.clang-format` lives in each project directory, not at the repo root

> **One clang-format version, pinned in one place.** CI and the hook both run
> **18.1.8**, the `clang-format-version:` line of `.clang-format-exclude`, and the
> bundled `clang-format.exe` is that version. CI used to pin 17 while the hook
> ran 18.1.8; the two happened to agree on this codebase, but nothing kept them
> agreeing. Now the hook refuses to format with any version but the pinned one,
> so a bump made on one side only costs round-trips, not churn.
>
> The hook, its installers, `scripts/clang-format-exclude.sh` and the workflow
> are byte-identical here, in both firmware repositories and in
> `verisense-firmware`. Change them in all four.

### 2.2 Host tests

```sh
make -C Test/host              # build and run everything
make -C Test/host platform-check   # compile every host-clean module for BOTH MCUs
make -C Test/host test_rtc     # one suite, both platform builds
```

CI runs this same Makefile, so a suite that passes locally passes there.

**`platform-check` runs first, and is the most valuable ten seconds in the
pipeline.** It compiles every host-clean module twice, once with `-DSHIMMER3`
and once with `-DSHIMMER3R`, and only compiles — nothing runs. It catches the
cheap and common half of cross-platform breakage: a symbol used outside the
`#if` that defines it, an `#ifdef` arm that stopped compiling, a header that
only resolves on one platform. Those are most of what actually breaks between
the two, and this puts them in a pull request rather than in a release build.

What the suites cover today:

| Suite | Module | Builds | What it pins |
|---|---|---|---|
| `test_swcrc` | `CRC/shimmer_swCrc.c` | ×1 | The CRC polynomial, against wire-format vectors |
| `test_crc` | `CRC/shimmer_crc.c` | ×1 | Mode dispatch, CRC placement, corruption detection, and the firmware's own `testCrcDriver()` |
| `test_packet_ring` | `Sensing/shimmer_packet_ring.c` | ×1 | The sample ring's interleavings, including the DEV-1023 field fault |
| `test_autostop` | `Sensing/shimmer_autostop.c` | ×1 | The max_exp_len auto-stop: the stop time, and that doubled, missed or drifting checks, a clock set mid-log and the 32-bit clock wrap move it by a second at most (DEV-1417) |
| `test_leds_phase` | `LEDs/shimmer_leds_phase.c` | ×1 | The LED frame arithmetic, and the phase lock run closed loop against a blink timer 3% slow to 3% fast: each whole-second tick comes once a second (DEV-1417) |
| `test_leds` | `LEDs/shimmer_leds.c` | ×2 | The lower LED's priority order (button, host override, SD-card error, battery or charging), drawn through a recording LED driver; the SD-card error shown only out of the dock and off USB |
| `test_util` | `Util/shimmer_util.c` | ×1 | SD directory naming, config-file 64-bit values, config-file sample rate round trip (every divider), BT response lengths, MAC byte order |
| `test_sd_cfg_file` | `SDCard/shimmer_sd_cfg_file.c` | ×2 | `sdlog.cfg` written and read back through a fake card: the alternative accel and mag enables survive the round trip; the older `accel_mpu`/`mag_mpu` names still load on Shimmer3 and are ignored on Shimmer3R; range and rate keys are not taken for enables (DEV-1326); a card that is off when the file is written is powered for the write (the full bring-up on Shimmer3R, the rail on Shimmer3) and switched back off, and one the undock holds is left on (DEV-1742, DEV-1746) |
| `test_sd_file_transfer` | `Comms/shimmer_sd_file_transfer.c` | ×1 | Who owns the card's power across a Bluetooth file-transfer session, on Shimmer3R: a card found on is left on at the disconnect; a card found off gets the full bring-up and is switched off again; a disconnect during the bring-up and a card that does not come up are both released; docked, on USB-C or sensing, the power is not touched; the disconnect, from the UART interrupt, only flags the release, which the task loop completes before anything else - the file closed, the card unmounted and de-initialised before it goes off; no frame after a disconnect mid-read; a recording keeps the card (DEV-1742, DEV-1746) |
| `test_sd_power` | `SDCard/shimmer_sd_power.c` | ×2 | Who holds the SD card: a card that is off is switched on by the first hold (the full bring-up on Shimmer3R, the rail on Shimmer3) and off by the last release; another hold keeps it on; holds are bits, not counts, and giving back one not held switches nothing; never off while sensing or logging, docked, or on Shimmer3R on USB-C or with another owner; the dock or USB-C hand-over drops every hold and switches nothing (DEV-1746) |
| `test_channel_rules` | `Configuration/shimmer_channel_rules.c` | ×2 | The sensor-enable rules of the correction pass, at every combination of the eleven bits they read: no shared input left with two owners, the skin-temperature force-on yields to GSR and ExG, the return value says exactly whether a bit changed, and one pass settles (DEV-997) |
| `test_rtc` | `RTC/shimmer_rtc.c` | ×2 | Every day from 2000 to 2099 round-trips; leap years; date validation |
| `test_battery` | `Battery/shimmer_battery.c` | ×2 | Charge-band hysteresis, charger states, LED colours, low-battery auto-stop; docked or on USB-C, no reading counts towards it and no recording is stopped, a latch from before the dock included (DEV-1825) |
| `test_boards` | `Boards/shimmer_boards.c` | ×2 | Every revision gate, across 25 board revisions |
| `test_calibration` | `Calibration/shimmer_calibration.c` | ×2 | The length and offset bounds on the calibration dump: Bluetooth chunk reads and writes, record copies against the caller's slot, the dump's declared end and the RAM end, the SD calibration file's size, and a card that stops answering; the Shimmer3R gyro seed at every configuration range code, keyed on 0-5 rather than the chip's 0x0C for 4000 dps (DEV-999); the calibration file's read and write power a card that is off, and switch it back off unless another user holds it (DEV-1746) |
| `test_calib_persist` | `Configuration/shimmer_config.c`, `Comms/shimmer_dock_usart.c`, `Calibration/shimmer_calibration.c` | ×2 | Every record of the calibration store through a restart, a dock InfoMem write and an undock, with InfoMem and the card modelled: ranges not in use survive a restart on Shimmer3R and reach a new card file; which flash copies are refused, and what a copy from older firmware, one with records of zeros, or one that disagrees with the configuration gives; a dock write reaches the store without marking it for the card; a gyro range change to or from ±2000 and ±4000 dps, over the dock and Bluetooth, in several chunk sizes (DEV-1879) |
| `test_cat24c16` | `EEPROM/cat24c16.c` | ×1 | The CAT24C16 driver against a fake part that NACKs during its 5 ms write cycle: page and block splitting, that every write returns with the part idle, the bounds, a failed read reading as `0xFF`; and the factory self-test under injected faults, which must put bytes 16-143 back whatever fails (DEV-1494, DEV-1495) |
| `test_platform_seam` | `Platform/platform_api.c`, `Boards/shimmer_boards.c` | ×2 | A platform's override of a weak hook beats the default even when the default links first; `log_and_stream_globals.h` declares its globals rather than defining them |

`check_weak_decls.py` (`make -C Test/host weak-decls`) is the text-only half of
`test_platform_seam`: it fails if any header in the repository puts a weak
attribute on a declaration, which covers the hook headers the host build cannot
include yet.

Three of them are additionally cross-checked against a reference that shares no
code with the firmware — an oracle, not a restatement:

| Cross-check | Oracle | Why it is worth having |
|---|---|---|
| `crosscheck_swcrc.py` | The Python host CRC in `Extras/python_scripts/` | If firmware and host tooling disagree, a host silently fails to verify CRCs a device produced |
| `crosscheck_rtc.py` | Python's `datetime` | A conversion pair can be each other's exact inverse and both be a day out. A round-trip cannot see that; an independent calendar can |
| `crosscheck_board_revisions.py` | The gate table in [SHIMMER3_BOARD_REVISIONS.md](SHIMMER3_BOARD_REVISIONS.md) | Reports drift between the document and the firmware — see §2.4 |
| `crosscheck_host_constants.py` | The protocol document **and** the Python host reference | The only automated host-compatibility check there is — see §6.3. Needs no compiler, so it also runs standalone: `make -C Test/host host-constants` |

### 2.3 Documentation

`docs-in-step.yml` is **advisory** and never fails a build. It writes a note on
the PR summary when a documented subsystem changed and nothing under `docs/`
did. Silence it with the `docs-not-needed` label when a change genuinely has no
observable behaviour — a rename, a refactor.

Take the note seriously anyway. `AGENTS.md` puts it plainly: a stale doc here is
worse than no doc, because it gets believed, and believed on two platforms at
once.

### 2.4 When the board-revision cross-check fails

It does not fail the way other tests fail, and it must not be treated the same
way.

`AGENTS.md` says the per-product tables in `SHIMMER3_BOARD_REVISIONS.md` are a
conversion of an internal hardware workbook that is **not in this repository**,
so nobody outside Shimmer can check them — and that **where the tables and the
firmware disagree, the firmware wins.**

So a disagreement means one of two different things, needing two different
fixes:

- **The document is stale** — hardware changed, the gate was updated, the table
  was not. Fix the table.
- **The firmware has a bug** — the gate does not implement what the hardware
  actually does. Fix the gate, and expect it to be a release blocker: it means
  some revision of some board is talking to a part that is not fitted.

**Do not reconcile it by editing the table to match the code.** That converts a
real question into a silent wrong answer. Work out which side is stale, fix
that one, and say which in the PR.

### 2.5 CubeMX guards — Shimmer3R only

`scripts/check_cubemx_guards.sh` runs on every push and fails the build if a
CubeMX regeneration has eaten hand-written code in a generated region. It is a
backstop for damage that has already happened once, not a substitute for reading
the diff (§3.3).

---

## 3. Gate 2 — the platform builds

**Required for every release, both platforms.** Each platform repository's
`build-check.yml` builds the shipping configuration on every pull request and
every push to `main`. On Shimmer3 it builds Debug as well, as a second matrix
leg (§3.1). The release workflow builds the shipping configuration again on the
tagged commit. This is the only gate that sees the real word sizes. What CI does
not do is read the warnings (§3.2) or compare the size (§3.4); those remain by
hand.
CI also builds only the repository it runs in, so a shared-library change still
needs the other platform's pull request (§8.1).

| | Shimmer3 | Shimmer3R |
|---|---|---|
| IDE | Code Composer Studio **12.8.1.00005** | STM32CubeIDE **1.15.1** |
| Compiler | TI MSP430 **v21.6.1.LTS** | arm-none-eabi (bundled) |
| `int` width | **16 bits** | 32 bits |
| Ships from | **Release** (§3.1) | **Release** |

Version pinning is deliberate. Check the README table before upgrading either.

### 3.1 Build the configuration that actually ships

**Both platforms ship from Release** (Shimmer3 shipped Debug up to v1.01.006),
and signing off Debug means signing off a configuration nobody releases.

| Platform | Build | Note |
|---|---|---|
| Shimmer3 | **Release** | Release (`-O2`) ships; releases up to v1.01.006 were Debug (`-O0`). CI compiles Debug as well on every pull request, but a green build is not a bench run. The first Release-built candidate needs the full procedure. See [SHIMMER3_BUILD_AND_PROGRAMMING.md](SHIMMER3_BUILD_AND_PROGRAMMING.md) §4.2 |
| Shimmer3R | **Release**, and Debug as well | A Debug-only failure means something depends on optimisation, which is worth knowing before a customer finds it |

On both platforms `Release` is the configuration that ships, so it is the one
to evaluate a change against. The release workflow takes a build-mode input for
both platforms; pick the one that matches the table.

> A headless Shimmer3 build can rewrite the generated `Release/*.mk` files even
> when you built `Debug`. Check `git status` afterwards and revert generated
> makefile changes you did not intend.

### 3.2 Read the warnings, on Shimmer3 especially

The MSP430's 16-bit `int` is the trap the host tests cannot spring. The pattern
to look for is an arithmetic expression whose operands are all narrow but whose
*result* is not:

```c
/* uint8_t hours, and 3600 fits an int - so on MSP430 this is 16-bit
 * arithmetic, and it overflows from 10:00 onwards. */
seconds += data->hours * RTC_SECONDS_PER_HOUR;      /* wrong on S3 */
seconds += (uint32_t) data->hours * RTC_SECONDS_PER_HOUR;  /* right */
```

Widen one operand with a cast. A constant that does not fit 16 bits (`32768`,
`86400`) is already `long` and promotes the expression on its own — it is the
ones that *do* fit (`3600`, `1000`) that bite.

**Review rule:** in shared code, any multiplication whose mathematical result
can exceed 32767 needs an explicitly widened operand, even when both operands
are narrow. The host tests will not tell you.

### 3.3 Shimmer3R — after any CubeMX regeneration

Generation rewrites everything outside `USER CODE` blocks, and this project
keeps a lot of hand-written code in CubeMX-owned regions.

1. **Always generate on a branch, then read the whole diff.** Not
   `git diff --stat` — the real diff.
2. Restore what you did not ask for. `AGENTS.md` lists the files known to carry
   hand-written code that generation removes, and the three things in the diff
   that are **not** yours to keep.
3. If you added hand-written code to a CubeMX-owned region, **add a guard for it
   in the same commit** — `check_cubemx_guards.sh` only knows about damage that
   has already happened once.
4. Rebuild in the IDE, not from the command line: `Release/` and `Debug/` hold
   stale generated makefiles referencing files you removed.

### 3.4 Check the size

Record flash and RAM for both configurations and compare against the previous
release. A jump nobody can explain is a finding, not a curiosity — this is a
`MSP430F5437A` with 256 KB flash and 16 KB RAM, and the margin is not large.

---

## 4. Gate 3 — on-device automated

**Required for every release, on at least one unit per platform.** These drive a
real device over a real link. The first two are `unittest` suites, so they run
unattended and report properly.

| Script | Link | Covers |
|---|---|---|
| `Extras/python_scripts/Bluetooth commands/test_bt_cmds.py` | Bluetooth | Every get/set command pair, response framing, length bytes |
| `Extras/python_scripts/Docked commands/test_docked_cmds.py` | Dock UART / USB-C | The dock protocol, which is a different protocol and not a subset |
| `Extras/python_scripts/Bluetooth commands/test_sd_transfer.py` | Bluetooth | SD file transfer (Shimmer3R): free space, listing, stat, a refused delete, and the largest file downloaded. A script that prints its results, not a suite. It never starts a log after a transfer; the rig's `smoke.sd_log_after_transfer` does (§10.4) |
| `Extras/python_scripts/Bluetooth commands/btCalv1Test.py` | Bluetooth | An interactive tool that writes and reads back one sensor's calibration at a time. `test_bt_cmds` covers the same commands unattended |

Give the COM port as the first argument (`python test_bt_cmds.py COM12 -v`);
without one, each script lists the ports and asks. `unittest` options such as
`-v` or a test name follow the port.

What the suites change on the unit, and what they put back:

- **`test_bt_cmds`** resets the configuration and the calibration to defaults
  and writes its own values into both. It reads the unit's own at the start and
  writes them back at the end. It restores the 123 bytes of daughter-card memory
  it writes, and the in-stream ACK prefix it turns off. It sets the clock to the
  PC's time and leaves it there.
- **`test_docked_cmds`** writes InfoMem and 128 bytes of daughter-card memory,
  restoring both. It rewrites the card ID with its own value. On a Shimmer3R it
  arms a reboot into the bootloader and cancels it.

Some results depend on the board, as the firmware is documented to behave, and
the suites expect that:

- **A Shimmer3R raises an enabled sensor's output rate to cover the packet
  rate** ([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md)
  §10.6). So on a Shimmer3R the rate tests run at a 1 Hz packet rate, below
  every rate they write, and the InfoMem image carries the WR accel rate the
  firmware would choose.
- **A Shimmer3 forces `magRange` to 0** unless the mag is an LSM303DLHC (§10.3).
  The suite tells which part is fitted from the inquiry's channel order.
- **NACKs:** `GET_MPU9150_MAG_SENS_ADJ_VALS` is NACKed without an MPU-9x50, and
  `SET_SD_SYNC` outside a running sync session.
- **A BMP581 has no pressure coefficients** to return.

Two need the unit **undocked and off USB**, because otherwise the card belongs
to the dock or the PC: `GET_DIR` in `test_bt_cmds`, which is skipped otherwise,
and `test_sd_transfer`. A unit whose user button is disabled starts logging when
undocked, and the card cannot be read while it logs, so stop that log first.

Run them against a **factory-reset configuration first**, then against the
configuration a customer is most likely to have. A device only ever tested from
a known-good config will not tell you that a config path is broken.

### 4.1 The factory self-test

Trigger the on-device self-test (`SET_FACTORY_TEST`) and read the report.

- **Shimmer3R:** every fitted part answers on its bus;
  `S3R_TEST_nnnn - PASS|FAIL|WARNING` per line, with a bitmask summary. See
  [SHIMMER3R_FACTORY_TEST_REPORT.md](SHIMMER3R_FACTORY_TEST_REPORT.md) for the
  registry and the report format.
- **Shimmer3:** a plain-text report from shimmer3-firmware's
  `hal_FactoryTest.c`: the model, the MCU and its last reset reason, then the
  LED, SD card, Bluetooth module, I2C and SPI checks. It has no registry or
  bitmask.

**Check it against the board revision.** A `FAIL` for a part that revision does
not carry is a revision-gate problem (§2.4), not a hardware fault — and a `PASS`
for a part that is not fitted is worse.

---

## 5. Gate 4 — functional testing on hardware

**Required for every release, per platform.** Ordered so a failure stops you
early; §5.1 comes first because a unit that will not boot cannot be tested for
anything else.

> **This section tests firmware, not hardware.** Hardware qualification is a
> different activity with a different owner — the factory self-test (§4.1) finds
> a part that is missing, dead or out of tolerance, and it does so better than a
> person with a bench can.
>
> What is being asked here is narrower and harder to see: **given this hardware,
> does the firmware do the right thing?** The firmware takes a different path per
> board revision, per fitted sensor, per radio and per radio firmware, and the
> failures that ship are the ones where a path is wrong but nothing looks broken
> — a channel in the wrong slot, a value out by a constant factor, a radio the
> firmware misidentifies. None of those show up as a dead sensor, and none of
> them are caught by anything earlier in this document.
>
> So where a step below involves a physical stimulus — rotating a unit, injecting
> a square wave, presenting a known resistance — the stimulus is a means of
> knowing what the firmware *should* have emitted. The part's health is not the
> measurement.

Record, for each run: firmware version, board SR number, **radio module and its
firmware version**, host tool and version.

### 5.1 The boot matrix — board × radio × radio firmware

**This is the most combinatorial thing in the product, and on Shimmer3 it has the
harshest failure mode in the firmware.** Both platforms walk a ladder of baud
rates when the radio does not answer, and both set
`BOOT_STAGE_BLUETOOTH_FAILURE` when the ladder runs out. What happens next
differs, and the difference matters for what you are looking for:

| Platform | When the baud ladder is exhausted | What you see |
|---|---|---|
| **Shimmer3** | `while (1) { __bis_SR_register(LPM3_bits + GIE); }` — the boot never completes | **The unit is halted.** No Bluetooth, no logging, no dock response. Yellow at 5 Hz, because the blink timer still runs on ACLK |
| **Shimmer3R** | `break` — boot continues without the radio | The unit comes up and logs, but has no Bluetooth. **No LED pattern:** the boot sets `BOOT_STAGE_CONFIGURATION` straight after, so the yellow flash is overwritten before it is drawn |

> `shimmer3-firmware` `LogAndStream_Shimmer3/main.c:300-321`;
> `shimmer3r-firmware` `LogAndStream_Shimmer3R/Core/Src/main.c:732-739`;
> the LED pattern is [SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §5.
>
> The Shimmer3R behaviour is the friendlier one and the Shimmer3 behaviour is
> the one that generates support calls — but **the Shimmer3R case is easier to
> miss**, because a unit that boots and logs looks fine until someone tries to
> connect to it, and it shows no LED pattern to warn you. On Shimmer3 check for
> the yellow flash; on Shimmer3R connect to the unit, rather than checking only
> that it booted.

Two modules on Shimmer3, one on Shimmer3R, and **six recognised firmware
versions on the RN4678 alone**:

| Platform | Module | Firmware the firmware recognises | Notes |
|---|---|---|---|
| Shimmer3 | Microchip RN41 | v4.77 | Classic only. Fitted to units with no EEPROM |
| Shimmer3 | Microchip RN42 | v4.77, v6.15 | Classic only |
| Shimmer3 | Microchip RN42 | **v6.30** | **Deliberately refused** — `triggerShimmerErrorState()` |
| Shimmer3 | Microchip RN4678 | v1.00.5, v1.11.0, v1.13.5, v1.22.0, v1.23.0, v1.24.0 | Dual-mode, classic + BLE |
| Shimmer3R | Infineon CYW20820 (Vela IF820), EZ-Serial | per the module's own release | Dual-mode |

> Detection is `Comms/shimmer_bt_uart.c:341-463`. The RN4678 branch keys the
> version on **characters 10 and 11 of the banner only** — `00`, `11`, `13`,
> `22`, `23`, `24` — then waits for an exact further byte count chosen per
> version (`RN4678_VERSION_LEN_V1_*` in `Shimmer_Driver/RN4X/RN4X.h`). That is
> what makes this fragile in a way no amount of code reading fixes:
>
> - **Expected length too long** for the banner the module actually sends → the
>   receive never completes, the baud ladder exhausts, and the unit halts as
>   above.
> - **Expected length too short** → the surplus bytes fall through to the
>   command parser as garbage.
> - **An unrecognised module** does not hang; it proceeds with
>   `BT_FW_VER_UNKNOWN`, which then feeds every version-gated decision — baud
>   selection, BLE availability, error-LED support. The unit boots and
>   misbehaves, which is harder to spot than a unit that does not boot.

**Which rows a release must cover.** Only the radio firmware that shipped to
customers: **RN42 v4.77, RN42 v6.15, RN4678 v1.00.5 and RN4678 v1.23.0** on
Shimmer3, and the shipping EZ-Serial build on Shimmer3R. RN41 and RN4678
v1.11.0, v1.13.5, v1.22.0 and v1.24.0 are recognised by the code but were never
released to customers, so they are not a release requirement. Test them only if
a change touches their detection branch.

**The test.** Load the release firmware onto one unit of each shipped row,
power-cycle and confirm it reaches idle:

| # | Step | Expected |
|---|---|---|
| 5.1.1 | Power on | Reaches idle. **Not** yellow flashing at 5 Hz |
| 5.1.2 | `GET_BT_VERSION_STR_COMMAND` | Returns the banner, and it matches the module actually fitted |
| 5.1.3 | Connect over classic Bluetooth | Connects and streams |
| 5.1.4 | Connect over BLE, where the row supports it | Connects and streams |
| 5.1.5 | Power-cycle five times | Boots every time — an intermittent bring-up is a bring-up failure |

Two things make this cheaper than it looks:

- **The radio firmware is the variable, not the board.** A given RN4678 firmware
  behaves the same across board revisions, so one unit per radio-firmware row
  covers it — you do not need the full board × radio cross product. Use whatever
  boards you have; the board axis is covered by §5.4.
- **It is the reprogramming that takes the time**, not the test. Where a rig can
  reflash the radio, this is a batch job.

> **Record the banner string, not just "passed".** It is the only ground truth
> for what was actually on the unit, and a matrix run without it cannot be
> reproduced when a customer reports a fault six months later.

If a row fails, capture: the banner string, the baud the unit settled on, and
whether the failure is at bring-up or at first connect. Those three separate the
three mechanisms above.

### 5.2 Boot and identity

| # | Step | Expected |
|---|---|---|
| 5.2.1 | Power on undocked | Boots to idle; LED matches charge band ([SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md)) |
| 5.2.2 | Read firmware version over BT | Matches the release, zero-padded (`v1.01.012`) |
| 5.2.3 | Read the daughter-card ID | Correct SR number and human-readable name |
| 5.2.4 | Power on with no SD card | Boots; reports no card; does not hang |
| 5.2.5 | Power on with an unformatted card | Boots; reports bad card; does not hang |
| 5.2.6 | Power on with no EEPROM fitted (pre-SR31-7-0) | Boots; reports the card ID as unprogrammed (`0xFF`), **not** as SR0-0-0 |

### 5.3 Configuration

| # | Step | Expected |
|---|---|---|
| 5.3.1 | Write a full config over BT, power-cycle, read back | Byte-identical |
| 5.3.2 | Write via dock, read over BT | Identical — one config, two routes |
| 5.3.3 | Set the real-world clock, power-cycle | Time correct, no RTC error flash |
| 5.3.4 | Boot with the clock never set | RTC error flash, if enabled in config |
| 5.3.5 | Write `sdlog.cfg` by hand, boot | Parsed; a malformed key is rejected without taking the rest of the file with it |

### 5.4 Per-model behaviour — what the firmware does differently

**The question here is not whether the part works. It is whether the firmware
handles this variant correctly.**

That distinction decides what is worth testing. A channel stuck at zero is a
hardware fault and the factory self-test already finds it. What ships instead is
a channel carrying *plausible* values in the wrong slot, at the wrong scale, or
in the wrong byte order — because the firmware takes a different code path per
model and one of those paths is wrong. That is invisible on the device, survives
every automated gate, and surfaces weeks later as data nobody can reconcile.

`test_boards` proves the firmware's *belief* about what is fitted matches the SR
number. It cannot prove the firmware then does the right thing with that belief.
This section does.

Four things branch per model, and each is a separate failure:

| What branches | Decided by | How it fails |
|---|---|---|
| Which driver runs | Revision gates (`ShimBrd_is*Present`) | Wrong driver for the fitted part |
| Channel order and widths in the packet | Board + platform + enabled channels | Everything after the offending channel decodes as garbage |
| Calibration defaults and scaling | Sensor in use, range, board generation | Values wrong by a constant factor |
| Config validation | Board capability | A setting silently corrected — or silently not |

The fitted set is a function of generation, not board alone — see
[SHIMMER3_BOARD_REVISIONS.md](SHIMMER3_BOARD_REVISIONS.md):

| Generation | Pressure | Gyro / LN accel | WR accel | Mag | Alt mag | Mic | Radio |
|---|---|---|---|---|---|---|---|
| First | BMP180 | MPU-9150 / KXRB5-2042 | LSM303DLHC | LSM303DLHC | MPU-9150 | — | RN42 |
| Second | BMP280 | MPU-9250 / KXTC9-2050 | LSM303AHTR | LSM303AHTR | MPU-9250 | — | RN42 |
| Third | BMP280 | ICM-20948 / KXTC9-2050 | LSM303AHTR | LSM303AHTR | ICM-20948 | — | RN4678 |
| Fourth (S3R) | BMP390 | LSM6DSV | LIS2DW12 | LIS2MDL | LIS3MDL (to `.1`) | MP23DB01HP | Vela IF820 |
| Fourth `.2`+ | **BMP581** | LSM6DSV | LIS2DW12 | LIS2MDL | — | IM68D121 (from `.3`) | Vela IF820 |

#### 5.4.1 Packet layout, decoded against the document

The single highest-value test in this section. Enable every channel the board
carries, capture one packet, and **decode it by hand against
[SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §4** for
that exact model — not with Consensys, which shares assumptions with the
firmware and will agree with it about a shared mistake.

| # | Check | Why this model matters |
|---|---|---|
| 5.4.1a | Channel order matches the documented order for this board | Shimmer3 emits temperature-then-pressure; Shimmer3R pressure-then-temperature, and **the widths differ** (§4.3) |
| 5.4.1b | Magnetometer axis order | An LSM303DLHC board emits X, **Z**, **Y** — not X, Y, Z (§4.1) |
| 5.4.1c | VBATT position | On an SR48-6-0 the MCU ADCs are configured first, so VBATT is **not** last (§4.2) |
| 5.4.1d | Total packet length | Matches the sum of the enabled channel widths — a length that is right by accident on one board is wrong on another |
| 5.4.1e | Timestamp advances by one sample period | And is `00 00 00` only at the wrap, one period after a stamp within a second of it ([streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §2.1, rule 2) |

#### 5.4.2 Scaling and calibration, per sensor in use

Values in the right slot but the wrong size. Each of these is a known trap with a
documented cause:

| # | Check | The trap |
|---|---|---|
| 5.4.2a | Uncalibrated magnetometer magnitude is plausible | LSM303AH boards are clamped to mag range 0, whose default seed up to v1.01.009 carries the LSM303DLHC's ±8.1 Ga values — reads ~3× high. A unit's own hard-iron offset can swamp it at rest, so check while rotating the unit, or read the seed itself (`fleet.mag_seeds`) ([calibration](SHIMMER3_CALIBRATION.md) §6.1) |
| 5.4.2b | Calibration bias and sensitivity read back correctly | They are **big-endian**, unlike most of the config (§3.1) |
| 5.4.2c | Low-noise and wide-range accel calibrations are not swapped | The SD header order is not the InfoMem order (§4.2) |
| 5.4.2d | ExG millivolts in 16-bit mode | The 16-bit word is bits 22:7 of the 24-bit conversion — the denominator needs a factor of 2 ([streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §7.5) |
| 5.4.2e | Shimmer3R ADC / battery millivolts | 12-bit at 3.0 V; the divide-by-four belongs to the MCU's own VBAT debug channel, not these (§7.2) |
| 5.4.2f | Gyro range on Shimmer3R | The range's high bit lives in config byte 130 — getting it wrong is a 16× error ([InfoMem](SHIMMER3_CONFIGURATION_INFOMEM.md) §4.1) |
| 5.4.2g | Uncalibrated wide-range accel reads about 1 g at rest, on the right axes | Up to v1.01.009 LSM303AH boards carry the LSM303DLHC's default seed, and their range codes run ±2/16/4/8 g, not ±2/4/8/16 g: 2.4 % high at code 0, 2 to 4 times out at codes 1-3, X and Y swapped. A unit updated from those versions keeps the old records in InfoMem and on its SD card until its calibration is rewritten. Read the seed itself with `fleet.wr_accel_seeds` ([calibration](SHIMMER3_CALIBRATION.md) §6.1) |

Axis identity is a firmware question here, not a hardware one: rotate the unit
through six orientations only to establish **which emitted channel is which
axis and with what sign**, then check that against the documented mapping for
the model. You are testing the firmware's channel assignment, not the part.

#### 5.4.3 Driver selection across a revision boundary

The revision gates choose a driver. The interesting units are the ones either
side of a boundary, because that is where the gate is load-bearing:

| # | Step | Expected |
|---|---|---|
| 5.4.3a | A `.1` board and a `.2` board of the same family, same firmware | The `.2` uses the **BMP581** path, the `.1` the **BMP390** path — different calibration coefficients and a different packet encoding |
| 5.4.3b | A board with LIS3MDL and one without (`.1` dropped it) | Alt-mag channels present on one, absent on the other, and the packet shortens accordingly |
| 5.4.3c | SR48-6-0 versus SR48-7-0 | MCU ADCs versus the ADS7028 — a different acquisition path entirely |
| 5.4.3d | An SR31-11-1 | Keeps the ADXL371 — the IMU-board exception to the `.1` rule |

A mismatch here is a **firmware** finding even though it presents as a sensor
problem, and per `AGENTS.md` it is the gate that is authoritative, not the
hardware workbook. Report it rather than reconciling either side (§2.4).

#### 5.4.4 Firmware-computed outputs

Nothing to do with a part being fitted — these are the firmware's own arithmetic,
and a bench unit is the only place the whole chain runs:

| # | Step | Expected |
|---|---|---|
| 5.4.4a | Enable derived channels | Computed values match the inputs they are derived from — `derivedChannels.py` |
| 5.4.4b | Sweep known resistances into GSR | Each auto-range band **entered, held and reported** correctly, including the 80 ms settling hold ([GSR](SHIMMER3_GSR_AUTORANGE.md) §5.1). The Shimmer3R tree carries a rig driver for exactly this — `Shimmer_Driver/GSRTestRig/`, an AD5242 pot and ADG715 switch bank presenting known resistances to 1 MΩ, which makes this a calibration check rather than "the number moved" |
| 5.4.4c | Configure each supported sampling rate with `samplingRate.py`, then stream at each | The divider reads back as written. The rate measured from the packet timestamps is `32768 / samplingRateTicks`, or on Shimmer3R with an odd `samplingRateTicks` `32768 / (2 × floor(samplingRateTicks / 2))`, one tick fast by design ([streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §2.1). Shimmer3 v1.01.006 and earlier re-arm from the counter, so their measured rate reads slightly low under load; record it rather than fail on it. `samplingRate.py` only sets and reads the divider and prints the configured rate, so it cannot show the measured one |
| 5.4.4d | GSR boards with reversed control pins (SR48-4-1) | The reversal flag applied — values not out by a large constant factor ([GSR](SHIMMER3_GSR_AUTORANGE.md) §2) |
| 5.4.4e | Set an illegal channel combination | Silently corrected, and corrected the same way the InfoMem document says ([InfoMem](SHIMMER3_CONFIGURATION_INFOMEM.md) §10) |
| 5.4.4f | Enable skin temperature alongside GSR | GSR wins the shared ADC input, and the config read-back shows it: `chEnGsr` set, the internal ADC channel clear, `chEnSkinTemp` still set (§10.2, DEV-997). Firmware before DEV-997 reads back the ADC channel set, and on Shimmer3 also streams it |
| 5.4.4g | Clear the expansion-power bit with GSR/PPG enabled | Those channels read as unpowered noise. No firmware rule derives this bit — confirm the behaviour rather than expecting a correction (§10.7) |

**Existing scripts, worth using rather than rewriting**, all under
`Extras/python_scripts/Bluetooth commands/`: `aAccel5Hz.py`,
`exgSquareWave512Hz.py`, `samplingRate.py`, `derivedChannels.py`,
`bmp390_plot.py`, `bmp581_plot.py`, `bmp_compare.py` (overlays a BMP581 and a
BMP390 stream — how the `.2` change was checked rather than assumed),
`btCalV2Rx.py` / `btCalV2Tx.py`.

#### 5.4.5 Coverage, honestly

You will not have one of every model. Prioritise by **how much firmware is
unique to the row**, not by how many units exist:

1. One board per **generation** — the widest code-path differences.
2. Both sides of a **live revision boundary** (§5.4.3), for the release's gates.
3. One board per **expansion type** — ExG, GSR+, Bridge Amp, Proto3 — since each
   brings its own channels and calibration.

Everything else is a repeat of a path already walked. Record which rows you
actually covered; an untested row is not a passed row.

### 5.5 Throughput and the rate ladder

The firmware has a **built-in throughput test**: `SET_DATA_RATE_TEST` (`0xA4`)
streams 5-byte packets — one header byte plus a `uint32_t` counter that
increments once per packet — as fast as the link will carry them. A gap in the
counter is a dropped packet, and it needs no sensor configuration at all, so it
separates *link* throughput from *sampling* throughput.

`Extras/python_scripts/Bluetooth commands/SpeedTest/` drives it:
`speedTest.py` (classic), `speedTestBle.py` (BLE), `speedTestPlot.py`.

| # | Step | Expected |
|---|---|---|
| 5.5.1 | Data rate test, classic, 10 min | No counter gaps; rate recorded and compared with the previous release |
| 5.5.2 | Data rate test, BLE, 10 min, where supported | As above; BLE is expected to be slower, but *record the number* |
| 5.5.3 | Repeat at each baud the fitted module supports | See the ladder below |
| 5.5.4 | Climb the sampling-rate ladder with all channels on until packets drop | Note the rate it breaks at, and compare with the previous release |

**Automated part.** `fleet.bt_throughput` (Shimmer3) and `smoke.bt_throughput`
(Shimmer3R) run a short form of 5.5.1 at the unit's own baud, with 10 s
instead of 10 min. They then add a fixed point on the ladder: 1024 Hz with LN
accel, gyro, mag, WR accel and VBatt, which outruns every shipped Shimmer3
radio. Each figure is compared with what the previous release gave on the same
unit and bench (§10.4).

The fixed load matters as much as the link rate. The data-rate test bypasses
the sample path, but how much of a saturated stream arrives follows that
path's timing:
- **Reply path:** a change to it cost a fifth of the delivered samples on the
  RN42 v6.15.
- **Sample-timer ISR:** a change to it cost 9.8%.

Both changes were functionally correct, and both were invisible to every
other check.

`smoke.ble_throughput` is the same short form over the Shimmer3R's BLE link,
which makes 5.5.2 automatic for the Shimmer3R. It connects to the IF820's
CYSPP serial service and takes data as notifications, as the web SDK does.
`fleet.ble_throughput` does the same on a Shimmer3 with an RN4678 (§2.2 of
the protocol document), over the RN4678's transparent UART service. An RN41 or
RN42 has no BLE side, so its units are not covered. 5.5.3 and 5.5.4 stay
manual on both platforms.

On 19 Oct 2026 the RN4678 units' BLE carried a small part of their classic
rate, on the v1.01.006 release: 9.5 KB/s on an RN4678 v1.00.5 and 5.0 KB/s
on an RN4678 v1.23, at ATT MTU 160. In one of two runs the v1.23 lost 33
data-rate packets in one gap, which is a failure whatever the baseline.

**A stream that misframes by `plen - 1` bytes lost a byte on the way out.**
On the same release the RN42 v6.15's 1024 Hz stream failed with
"29 bytes did not frame as packets" (30-byte packets). The bytes showed one
sample packet arriving a byte short. On the release the missing byte was the
packet's second, the low byte of its timestamp, every time. The cause was in
the firmware: two starts of the UART transmit chain racing while the radio
applied flow control
([protocol document](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) §6.3). It shows
only with the other bench units' radios on, as they are in a fleet run:
- **Fleet order, every radio on:** one byte lost in 3 of 4 runs (4 bytes in
  all).
- **The unit alone, the others' radios off:** 0 of 15 runs.

So reproduce a Shimmer3 stream defect in fleet conditions before calling it
fixed. The item's message now carries the first frame that failed, which tells
a short packet from a reply or a status frame in the stream.

The fix, interleaved on the same unit, 19 Oct 2026. Each arm is two fresh
flashes of four runs, every bench radio on:

| Build | Runs with a byte lost | Stream, samples/s (mean) | Link, B/s (mean) |
|---|---|---|---|
| v1.01.006 release | 1 of 8 (a packet's second byte) | 966.4–978.1 (972.0) | 35001 |
| v1.01.006 with the fix | 0 of 8 | 965.1–975.9 (971.1) | 35018 |
| main at `-O2`, the next release's code | 1 of 8 (mid-packet) | 957.6–984.2 (969.2) | 34512 |
| main at `-O2` with the fix | 0 of 8 | 960.3–985.3 (972.5) | 34743 |

In fleet order, with main at `-O2` and the fix, no byte was lost in 4 rounds,
where the release lost one in 3 of 4.

Two things follow:
- **The fix costs nothing.** It doesn't move the RN42 v6.15 overload figure
  that the data path's timing is known to move.
- **The `-O2` build has the same defect.** Its one lost byte fell mid-packet,
  which is the other way two starts can collide; the fix closes both.

**Shimmer3R BLE link rate.** The data-rate test over BLE, with
notifications at ATT MTU 517 from Windows 11 on an Intel AX201:

| When | Firmware | Module build | BLE data-rate test |
|---|---|---|---|
| 19 Oct 2026, each arm a fresh flash | v1.01.021 release, and main, interleaved | v1.4.18.18, one of the Infineon test builds | 74.2–75.7 KB/s, the two builds the same |
| 2 Oct 2026 | earlier firmware | v1.4.18.18 public release | 110–126 KB/s (indications: about 32 KB/s) |
| 19 Oct 2026, before the unit was re-flashed | main | as above | 37.5–39.2 KB/s |
| 19 Oct 2026, the module re-flashed by OTA | main, and v1.01.021 with v1.4.16.16 | each of v1.4.16.16, the v1.4.18.18 public release and the test build | 72.4–75.2 KB/s on every one |
| 15 Oct 2026, a second unit | v1.01.021 from main, and a fix build | v1.4.18.18 public release, settings carried over from v1.4.16.16 | 125.0–125.8 KB/s |
| 19 Oct 2026, the second unit, settings unchanged | as above | as above | 71.8–75.2 KB/s |
| 19 Oct 2026, after switching the PC's Bluetooth off and on | main | the first unit's test build | 119.4–120.9 KB/s |
| 19 Oct 2026, the same state, from `smoke.ble_throughput` | main | as above | 106.8–115.9 KB/s (it starts just after the Classic item) |

**The cause was the PC.** The bench PC's Bluetooth stack was in a state that
held BLE at about 60%, and every 19 Oct reading of about 75 KB/s was taken in
it: both firmware builds, every module build, and both units. Switching
Bluetooth off and on in Windows cleared it. The first unit then read
119.4–120.9 KB/s on the same firmware and module, with every other program on
the PC as before. The second unit's fall from 125 to 75 KB/s, with nothing
changed on it, fits the same cause. The 37.5–39.2 KB/s reading may be a
deeper case of it. Another PC and an Android phone also read about 75 KB/s
that day; whether they were in a like state is not known.

So the A/B above shows only that the firmware and module builds read the same
under that cap. Whether they differ at the full rate is not yet measured.

The same toggle moved Classic the other way. Afterwards every unit's classic
link rate read about 11% lower, with no firmware change, and a second toggle
did not move it back: the first unit's test build read 152.1–158.1 KB/s from
`smoke.bt_throughput`, against 173–178 KB/s earlier that day. So a bench's
Classic and BLE baselines both describe the PC's Bluetooth state on the day
they were recorded, and a shortfall on either link needs repeating.
Packet sizes stayed about the same throughout (400 to 450 bytes); what moved
was how many went per second. A 1024 Hz stream with LN
accel, gyro, mag, WR accel and VBatt arrives whole over BLE.

So a bench's BLE row for a build is the low end of fresh-flash runs, with a
10% margin (§10.4). Before believing a BLE shortfall, switch the PC's
Bluetooth off and on and repeat it, then A/B it against the release on the
same unit.

**Shimmer3 BLE, on an RN4678.** The low rate is the module's own. Measured
from Windows 11's HCI trace, 19 Oct 2026, v1.01.006:
- **What the module sends.** A fixed number of 157-byte notifications per
  connection event, in 27-byte link-layer packets (no data length extension
  from the module): two on v1.23, about four on v1.00.5.
- **The interval.** Windows renegotiates a new link for its first seconds: 60,
  then 15, then 60 ms from about 2.6 s, its balanced preset.
- **So the rate.** At 60 ms that is about 5.2 KB/s on v1.23 and 9.5 KB/s on
  v1.00.5, in line with Microchip's LE figure of up to 7 KB/s for the module.
- **The module never asks for anything else.** The firmware configures it
  with `ST,0001,001C,0000,0200`, a minimum interval of 1.25 ms, below the
  7.5 ms the specification allows, and no connection-parameter request
  appears in the trace.

A shorter interval raises the rate, but the modules fail there. A host asking
for 15 ms (Windows' throughput preset) roughly tripled v1.23, to 16.0 KB/s and
532 of 1024 samples/s, but:
- **v1.23** then took no connection until it was reset.
- **v1.00.5** went silent (link supervision timeout) in both floods run at
  15 ms, holding RTS. The firmware then counted a data-rate-test blockage every
  100 ms, an EEPROM write each, until reset.

At 60 ms, v1.00.5 was clean in 7 of 7 runs and v1.23 in 17 of 19. The two
that failed:
- **One run lost a whole notification's worth:** 157 bytes, 33 test packets
  and 8 bytes of their neighbours. A byte lost on the MCU's UART would cost
  one byte, not a notification.
- **One run stalled with the other unit's radio on:** RTS held high, its
  EEPROM RTS-lockup count rising, a batch getting out every 2 s, the stop not
  obeyed until the next connection.

Both are on the module's side of its UART. So `fleet.ble_throughput` waits
6 s after connecting before it measures, so that every run takes its figures
at the interval a host settles on, and its note gives that interval. A flood
started inside the renegotiation runs at 15 ms, and its figures and failures
are a different test.

**Shimmer3R classic link rate by IF820 module build.** These figures are the
Shimmer3R classic baselines. The link rate follows the module's firmware build
far more than the sensor's, so they are kept per build:

| IF820 module build | Classic data-rate test |
|---|---|
| v1.4.16.16 (current production) | 153–154 KB/s |
| v1.4.18.18 public release | 76–77 KB/s |
| v1.4.18.18, two Infineon test builds | 168.8–170.3 and 169.2–169.8 KB/s |

How they were measured (10 Oct 2026):
- **Unit and host:** one Shimmer3R, with its module configuration reset to
  v1.4.18.18 defaults, against Windows 11 on an Intel AX201.
- **Path:** the transparent UART-to-SPP data path (§2.1 of the protocol
  document).
- **Method:** the data-rate test over a classic RFCOMM socket, 3 × 5 s per
  build, no packet missing. KB is 1024 bytes.

Caveats:
- **The data path matters.** On `SPP_SEND` framing, which Shimmer3R
  firmware used for every v1.4.17+ module before the transparent path was
  enabled for v1.4.18.x, every v1.4.18 build tops out near 75 KB/s.
- **Figures move from day to day.** One test build read 168.8–170.3 KB/s on
  one day and 152–161 KB/s two days later. So a bench's rows for these
  builds carry a 10% margin, not 5% (§10.4).
- **Socket vs COM port.** The automated item reads through the Bluetooth COM
  port, not a socket. That path doesn't read lower: on 19 Oct 2026 the same
  unit, on one of the test builds, gave 174.3 KB/s through it.

**The baud ladder is per module, and the constraints are real:**

| Baud | Supported on |
|---|---|
| 115200 | All. The RN41/RN42 default and the fallback |
| 1200, 230400, 460800, 921600 | RN42 only |
| 1000000 | **RN4678 v1.23 only** — v1.13.5 and v1.22 have known problems |
| 2000000 | CYW20820 only |

> `Comms/shimmer_bt_uart.h:323-338`. The 1000000 row is the reason §5.1 insists
> on recording the banner: a unit that reports "RN4678" but is running v1.22 will
> accept the baud and then misbehave under load, which looks like a firmware
> regression and is not one.

Sampling rate is stored as a tick divider — the packet rate is
`32768 / samplingRateTicks`, or `32768 / (2 × floor(samplingRateTicks / 2))` on
Shimmer3R when it is odd (5.4.4c) — so the ladder is not linear in the configured
value. [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md)
§3.1 has the encoding.

### 5.6 Logging and streaming

| # | Step | Expected |
|---|---|---|
| 5.6.1 | Log 10 min, all channels, max rate | No gaps; timestamps monotonic |
| 5.6.2 | Stream 10 min, all channels, max rate | No dropped packets |
| 5.6.3 | **Log and stream simultaneously, max rate** | Both intact — this is the headline feature and the hardest case |
| 5.6.4 | Log across a file-split boundary | Files continuous, no lost samples at the join |
| 5.6.5 | Pull the card mid-log | Clean stop; the file up to that point is readable |
| 5.6.6 | Start/stop 20 times | No leak, no drift, no stuck state |
| 5.6.7 | **Talk to a unit that is already logging:** at 5.6.1's channels and rate, send `INQUIRY` every 0.25 s for a minute over Bluetooth | No gaps that 5.6.1's own log does not show |
| 5.6.8 | Set `max_exp_len` to 10 minutes and log undocked | Logging stops 597.5 to 601.5 s after the file's first sample, by its own timestamps. bench-tools `shimmer/autostop_span.py` measures it. The window is wide on the early side because a Shimmer3's first sample comes 1-2 s after the log starts |

Check 5.6.1–5.6.3 in Consensys, not just for file size. **A packet with a zero
timestamp reads as a 24-bit roll-over worth 512 s** — that is the DEV-1023
signature, and `test_packet_ring` covers the mechanism, but only a real long-run
recording covers the whole path.

5.6.7 is a host connecting to a unit that a button press or an undock started
logging: Consensys and the Java driver send `INQUIRY` on connect. Up to Shimmer3R
v1.01.024 the reply rebuilt the channel layout while sensing, and about one
inquiry in 17 cost 100 ms of samples (DEV-1363, §7). On Shimmer3R the rig runs it
as `smoke.sd_inquiry_midlog` (§10.4), at 1024 Hz with every channel fitted. A
Shimmer3 needs it walked by hand: it logs only undocked, and the bench's Base6
cannot undock it. `Test/hil/rig/bt.py`'s `BtLink.inquiry()` sends the inquiries.

### 5.7 Battery and charging

`test_battery` covers the classification logic exhaustively; what it cannot do
is confirm the ADC actually reads what the cell is doing.

| # | Step | Expected |
|---|---|---|
| 5.7.1 | Dock a part-charged unit | Steady red, then green at full |
| 5.7.2 | Undock at each charge band | LED colour matches the band |
| 5.7.3 | Run to the auto-stop threshold with the option enabled | Logging stops; the card is readable |
| 5.7.4 | The same with it disabled | Logging continues |
| 5.7.5 | With it enabled, stream for a minute from a unit whose battery reads under the threshold, on the dock or (Shimmer3R) on USB-C. A Shimmer3R with no battery will do | Streaming continues |

### 5.8 Bluetooth link behaviour

| # | Step | Expected |
|---|---|---|
| 5.8.1 | Pair, connect, disconnect, reconnect ×5 | Reliable, no reset needed |
| 5.8.2 | Walk to the edge of range while streaming | Degrades and recovers; no lockup |
| 5.8.3 | Power off the host mid-stream | Device returns to idle by itself |
| 5.8.4 | BLE, where supported | Connects and streams |

### 5.9 Multi-device, if SD sync is in the release

| # | Step | Expected |
|---|---|---|
| 5.9.1 | Three units, one centre, 30 min | All files carry usable offsets |
| 5.9.2 | Power-cycle a node mid-session | Rejoins; the gap is visible in the data, not silent |

**The units in each round.** Three units is the least a round can hold. A
release round holds more, because the sync exchange runs over each radio's own
firmware, and customers run mixed fleets:

- **Every round has one Shimmer3 of each radio firmware that shipped** (§5.1):
  RN42 v4.77, RN42 v6.15, RN4678 v1.00.5 and RN4678 v1.23.0.
- **Every round has a Shimmer3R** as well.
- **The centre changes from round to round.** Over the rounds, each of the four
  Shimmer3 radio firmwares is the centre once, and so is a Shimmer3R with
  Shimmer3 nodes.
- **When the bench has a second Shimmer3R, put it on the newest IF820 build**
  and add it to every round. A round then covers both the shipping module
  firmware and the newest.

### 5.10 Power

| # | Step | Expected |
|---|---|---|
| 5.10.1 | Sleep current, undocked, idle | Within spec for the board |
| 5.10.2 | Overnight idle undocked | Still responsive; battery drop as expected |

### 5.11 Soak, and the counters that survive it

The faults worth soaking for are intermittent by definition, and the firmware
already keeps a persistent tally of the four that matter. `gEepromSensorSettings`
carries, in EEPROM and across power cycles:

| Counter | What it records |
|---|---|
| `btCntDisconnectWhileStreaming` | The link dropped mid-stream |
| `btCntUnsolicitedReboot` | The radio rebooted on its own |
| `btCntRtsLockup` | Flow control locked up |
| `btCntDataRateTestBlockage` | The data rate test stalled |

> `EEPROM/shimmer_eeprom.{h,c}`;
> [SHIMMER3_EEPROM_MEMORY_MAP.md](SHIMMER3_EEPROM_MEMORY_MAP.md).

**Read them before the soak, reset them, and read them again after.** A soak that
ends with a device still streaming has told you very little on its own; the same
soak with a delta of zero on all four counters has told you a great deal, and a
non-zero delta names which mechanism to chase.

| # | Step | Expected |
|---|---|---|
| 5.11.1 | Reset the counters, stream + log overnight, read them back | All four still zero |
| 5.11.2 | Repeat on one unit per radio firmware from §5.1 | As above — this is where a bad radio build shows itself |

### 5.12 The event channel and byte 232

Configuration byte 232 sets what the user button does, what may start logging,
and whether the TTL input is recorded
([INFOMEM](SHIMMER3_CONFIGURATION_INFOMEM.md) §8.3). The event channel records
the button's presses and the TTL input's edges in an event file beside each
data file, and live to a Bluetooth host that opts in
([EVENT_CHANNEL](SHIMMER3_EVENT_CHANNEL.md)).

The rig's release tier covers every step that needs no hand on the button and
nothing on the input (§10.4). The rest are a person's, and so is the sign-off,
`gate4.event_channel`: the steps marked "by hand", walked on each platform, and
the rig's items passed, or walked by hand where the release tier was not run.
A Shimmer3 logs only undocked and the Base6 cannot undock one, so its logging
steps are all by hand.

| # | Step | Expected | Covered by |
|---|---|---|---|
| 5.12.1 | Write byte 232 values of every kind, with `userButtonEnable` on and off, and read them back | Kept or corrected as §8.3 says; `userButtonEnable` held at the mode's equivalent; `singleTouchStart` cleared | `release.evt_config` |
| 5.12.2 | Log with an input recorded (`0x24`, `0x20`, `0x05`) and nobody touching anything | SD header byte 225 is byte 232; an event file at the data file's path under `events/`, paired with it, opening and closing with it, a heartbeat at least every two minutes, no edges. With nothing recorded, no event file | Shimmer3R: the matrix's `events_*` rows. Shimmer3: by hand |
| 5.12.3 | `0x11`: undock, then send `START_LOGGING` | Nothing logs; the command is ACKed (NACKed only for a host that opted in with `FEATURE_LOG_START_NACK`) | Shimmer3R: `release.evt_log_triggers`. Shimmer3: by hand |
| 5.12.4 | `0x09` and `0x01`: undock | `0x09` starts a log; `0x01` does not, but `START_LOGGING` does | As 5.12.3 |
| 5.12.5 | Delete only `data/` from a card (as Consensys' Clear SD does), then log | The new session is numbered past the event file still on the card | Shimmer3R: `release.evt_session_number`. Shimmer3: by hand |
| 5.12.6 | Over Bluetooth, set `0x24` with a one-byte `SET_INFOMEM`, opt in, opt out, reconnect | The initial state as one frame at sequence 0; the status agrees and the TTL input is armed; nothing more while nothing is connected; the opt-out disarms it; a new connection starts opted out | `release.evt_bt_stream` |
| 5.12.7 | Button modes 2 to 5: single press, double press, presses recorded | As §8.3's table: the press or double press starts and stops logging, a double press within its limits (EVENT_CHANNEL §2.3), every press and release recorded in modes 4 and 5 and none in 2 and 3. The LED shows a held press | By hand |
| 5.12.8 | Mode 1 (`0x01`) and logging off (`0x11`), with an empty card slot | A press does nothing and the LED stays dark; no SD error flash with logging off | By hand |
| 5.12.9 | TTL input (pin 10 of the external connector, level-shifted from 5 V) from a pulse generator, the same signal into an analogue channel at 1024 Hz | Every edge in the event file and over Bluetooth, timed within a sample of the analogue edge; the shortest pulse caught, about 61 µs on Shimmer3 and 0.2 µs on Shimmer3R | By hand |
| 5.12.10 | More than 32 TTL edges in 100 ms | Capture pauses for 1 s; the records count what was dropped | By hand |
| 5.12.11 | Log across the hourly split with an input recorded | The old event file ends with a final record, the new one opens with reason 2 and carries on the sequence numbers | By hand |
| 5.12.12 | `test_event_stream.py --stream` at the highest rate the unit streams | Frames arrive; the data stream loses nothing | By hand |
| 5.12.13 | Shimmer3R: plug and unplug USB-C with the TTL input armed, and after it is disarmed | Detected each time: PE9 shares EXTI9 with VBUS | By hand |
| 5.12.14 | Each dock the unit is sold with, TTL input armed and opted in | Note the input's level. Edges mean the dock drives pin 10 (EVENT_CHANNEL §3.1) | By hand |

Two bench tools in `Extras/python_scripts/`: `Bluetooth commands/test_event_stream.py`
opts in and checks the live records, and `Shimmer_common/shimmer_event_file.py`
checks an event file against its data file. The rig uses the second.

---

## 6. Gate 5 — host-side and Consensys compatibility

**Required for every release, both platforms.** This is the gate with the widest
blast radius: a firmware change that breaks a host does not break one unit on a
bench, it breaks every customer's analysis the day they update.

### 6.1 Why the firmware cannot help you here

Two facts, both already documented, and together they are the whole reason this
section exists:

> **"The firmware carries no compatibility logic. Every gate is host-side."**
> — [SHIMMER3_RELEASE_AND_VERSIONING.md](SHIMMER3_RELEASE_AND_VERSIONING.md) §6

> **Older firmware silently ignores unknown opcodes rather than NACKing them**,
> so sending a newer command to older firmware produces *no response at all* —
> indistinguishable from a dropped packet.

So the firmware will not refuse an incompatible host, will not announce a
changed layout, and will not report a command it no longer implements. Nothing
in gates 1–4 looks at a host at all. **If a firmware change breaks host
software, this gate is the only thing between it and a customer.**

The corollary is worth stating plainly: because every gate is host-side, a
firmware change that is *correct* can still be breaking. Renumbering an opcode,
reusing a config byte, adding a channel to the middle of a packet — each is a
reasonable firmware decision and each invalidates every host that was not
updated in step.

### 6.2 The five surfaces a host depends on

Anything crossing one of these is a compatibility change, whatever it looked
like in the diff:

| Surface | What a host does with it | Reference |
|---|---|---|
| **BT command protocol** | Opcodes, argument and response lengths, ACK/NACK, CRC mode | [SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) |
| **Streaming packet layout** | Channel order, widths, encodings, timestamps | [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) |
| **Configuration image** | The 512-byte InfoMem byte map, and its SD-header twin | [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) |
| **SD card format** | Directory naming, file header, sample records, `sdlog.cfg`, the calibration file | [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) |
| **Dock protocol** | A *different* protocol, not a subset of the BT one | [SHIMMER3_DOCK_PROTOCOL.md](SHIMMER3_DOCK_PROTOCOL.md) |

> **The InfoMem and the SD header are not parallel layouts.** `config2SdHead`
> is a field-by-field copy to different offsets, which is why Appendix A of the
> InfoMem document exists. A change to one needs the other checked, and both
> need the host checked.

### 6.3 What CI already checks

`make -C Test/host host-constants` compares the firmware headers, the protocol
document and the Python host reference in `Extras/python_scripts/`. It runs on
every push, needs no device and no compiler, and is the only automated
host-compatibility check that exists.

It is deliberately **value-centric, not name-centric** — the wire contract is
the number. The firmware has renamed two dozen opcodes for clarity (`ACCEL` →
`WR_ACCEL` / `LN_ACCEL`, `PRES` → `PRESSURE`) without moving a single value;
those are reported and not failed. What fails:

| Finding | Why it is a failure |
|---|---|
| A host opcode with no firmware opcode at that value, where the document says the firmware implements it | Removed or renumbered — the host will get silence |
| An opcode value documented as two different firmware commands | A packet carrying it is ambiguous |
| A board code or hardware ID whose value differs between firmware and host | Devices identified as the wrong model |

The protocol document arbitrates, which is what keeps the check quiet enough to
act on: its "FW name" column is empty for opcodes the firmware never
implemented — the Java driver's legacy ExG calibration commands, for instance —
so a host carrying those is correct by design rather than a finding. **If the
opcode table's columns are ever restructured, the check fails closed** with a
message saying so, rather than silently passing.

> **This only covers the host that lives in this repository.** Consensys, the
> Java driver and the web SDK restate the same constants again and cannot be
> reached from CI. The Python reference is a proxy — a good one, because it
> drifts the same way for the same reasons, but a proxy. §6.4 is not optional
> because §6.3 is green.

### 6.4 Manual: the current host stack against the new firmware

The core of the gate. Run against a device carrying the release candidate, with
the **shipping** version of each host — not a development build.

| # | Step | Expected |
|---|---|---|
| 6.4.1 | Consensys: discover, connect, read the configuration | Device identified with the right model and firmware version |
| 6.4.2 | Consensys: write a configuration, power-cycle, read it back | Byte-identical, and the UI shows what it wrote |
| 6.4.3 | Consensys: stream every channel the board carries | All channels plotted, correctly labelled, correctly scaled |
| 6.4.4 | Consensys: import a recording made on the release candidate | Parses; sample count and duration match the trial |
| 6.4.5 | Consensys: import a recording made on the **previous** release | Still parses — a format change must not orphan existing data |
| 6.4.6 | The dock route: configure and read back over the dock | Matches the BT route |
| 6.4.7 | Web Bluetooth / TypeScript SDK tools, where they cover the change | Connect, configure, stream |
| 6.4.8 | The in-repo Python suites (§4) against the release candidate | Pass |

6.4.5 is the one people skip and the one that hurts. **A host update ships to
customers after the firmware, or never** — so the firmware must keep working
with the host version already installed, and old recordings must keep opening in
the new host.

### 6.5 Both directions of the version skew

A release is used in four combinations, not one. Walk the two diagonals:

| | Old firmware | New firmware |
|---|---|---|
| **Old host** | The baseline | **Test this.** The common case in the field: firmware updated, host not |
| **New host** | **Test this.** A customer with a mixed fleet | The happy path everyone tests |

| # | Step | Expected |
|---|---|---|
| 6.5.1 | New firmware, previous shipping host | Everything the old host supported still works |
| 6.5.2 | Previous firmware, new host | The host gates on version rather than probing — no hangs |
| 6.5.3 | A new command sent to previous firmware | The host times out cleanly and says something useful |

6.5.3 is worth doing explicitly because the failure is *silence*, not an error.
A host that probes instead of gating on the version tuple
`(hardwareVersion, firmwareIdentifier, major, minor, patch)` will appear to hang.

### 6.6 When a compatibility change is unavoidable

Sometimes it is. Then the job is to make it loud rather than to avoid it:

1. **Bump the version so hosts can gate on it**, and say which field moved —
   [SHIMMER3_RELEASE_AND_VERSIONING.md](SHIMMER3_RELEASE_AND_VERSIONING.md).
   A host cannot gate on something that did not change.
2. **Update the document for the surface that changed**, in the same PR. The
   documents in `docs/` are what host teams implement from; a change that
   reaches a device before it reaches the document is a change nobody can
   implement against.
3. **Update the Python host reference** in `Extras/python_scripts/`, so
   `host-constants` stays green and the next person sees the new shape.
4. **Say so in the release notes, naming the host versions required.** "Requires
   Consensys ≥ x.y" is a sentence that saves a support cycle.
5. **Never reuse a retired opcode or config byte for a new meaning.** An old host
   will parse it as the old thing and be confidently wrong, which is far worse
   than getting nothing back. Take the next free value instead.

---

## 7. Regression cases

Faults that reached a customer, or nearly did. **Every one of these is on the
list because it got past the testing of its day**, which is the only reason a
case earns a permanent place here.

| Case | Symptom | Covered by |
|---|---|---|
| DEV-1023 | Zero timestamp in a logged packet, read as a 512 s jump | `test_packet_ring` — plus §5.6.1 |
| DEV-1019 | Unprogrammed EEPROM reported as a real board, SR0-0-0 | `test_boards` — plus §5.2.6 |
| DEV-1003 | CubeMX regeneration deleted 165 lines of `main.c` | `check_cubemx_guards.sh` — plus §3.3 |
| DEV-1026 | I2C bus completion flags stale between gathers | §5.6.1, all channels |
| DEV-866 | A board with a dead LSE hangs at boot | §5.2.1 on an affected unit |
| DEV-818 | BMP581 / BMP390 fitted per revision | `test_boards`, `crosscheck_board_revisions.py` |
| Radio bring-up | A unit halts at boot, yellow at 5 Hz, on some radio-firmware combinations | §5.1 — nothing automated reaches this |
| Host constant drift | A host restates a firmware constant and the firmware moves it; the device is fine and every host is wrong | `crosscheck_host_constants.py` for the in-repo host, §6.4 for the rest |
| BMP581 SR48 window | A plain `>= 7.2` wrongly claims SR48-8-0 and 8-1 | `test_boards` — both layers catch it |
| DEV-1363 | A host connects to a unit that is already logging, and its `INQUIRY` costs the log 100 ms of samples | `smoke.sd_inquiry_midlog` on Shimmer3R, on the required list — plus §5.6.7 by hand on Shimmer3 |
| DEV-1417 | A Shimmer3R's `max_exp_len` auto-stop ended a 7-minute log 3% early: the LED phase lock counted seconds twice when TIM6 ran fast | `test_autostop`, `test_leds_phase` (closed loop) — plus §5.6.8 |
| SD error on USB | A Shimmer3R on USB-C, out of the dock and with no card, flashed the SD-card error instead of its charging colour: the error was gated on the dock alone | `test_leds` |
| DEV-1494, DEV-1495 | A factory EEPROM self-test that failed part-way left test data in daughter-card bytes 0-127, which a host may have stored data in | `test_cat24c16` |
| DEV-1326 | A Shimmer3 reading back its own `sdlog.cfg` turned the alternative accel and mag off: the file says `accel_alt`/`mag_alt`, and the Shimmer3 parser read only `accel_mpu`/`mag_mpu`. Seen on a unit on 20 Nov 2026 | `test_sd_cfg_file` |
| DEV-1742 | A Shimmer3R that had run any SD file-transfer command over Bluetooth went silent for about 2 minutes on the next SD log start, then logged with the SD error set: the transfer switched the card off on the disconnect, still mounted, and the log start restored only the rail | `test_sd_file_transfer`, `test_sd_data_file`, `test_sd_cfg_file` — plus `smoke.sd_log_after_transfer` on Shimmer3R, on the required list |
| DEV-1746 | The SD file transfer's release ran in the UART interrupt on a Bluetooth disconnect: its `f_close()` could land inside the task loop's own FatFs call, and it switched the card off still mounted. Found in review of DEV-1742 | `test_sd_file_transfer`, `test_sd_power` — plus `smoke.sd_log_after_transfer`'s three cycles of transfer, disconnect and log start, on the required list |
| DEV-1879 | A Shimmer3R whose card had no calibration file lost the calibration of every range not in use at each restart, and the next undock wrote the defaults to the card; and a calibration written from the dock never reached the store. Seen on a unit on 23 Dec 2026 after a firmware update, and reproduced on v1.01.032 the next day | `test_calib_persist`. On a unit: delete the card's calibration file before each restart and undock, and compare every record of the dump, not only the configuration's blocks, which hide the loss. A restart with no file shows what the flash copy holds |
| DEV-997 | Skin temperature's force-on undid the GSR and ExG exclusions: both bits stored, a correction reported on every pass, and on Shimmer3 GSR and `INTERNAL_ADC_1` packed together with the GSR input never converted | `test_channel_rules` — plus 5.4.4f |

**When a fault escapes, add its case here and a test for it in the same PR.** A
regression list that only grows by hand stops growing.

---

## 8. Release sign-off

Per platform. Release mechanics — versioning, tags, the workflow inputs — are in
[SHIMMER3_RELEASE_AND_VERSIONING.md](SHIMMER3_RELEASE_AND_VERSIONING.md); this
is what has to be true before you trigger it.

- [ ] Gate 1 green on the exact commit being released (§2)
- [ ] `make -C Test/host` green locally as well as in CI
- [ ] The shipping configuration builds clean — **Release** on both platforms (§3.1)
- [ ] Shimmer3 build warnings read, with §3.2 in mind
- [ ] Flash and RAM recorded and compared with the previous release (§3.4)
- [ ] Submodule pointer is at the intended `log-and-stream-common` commit
- [ ] **The other platform still builds** against that submodule commit (§1)
- [ ] On-device suites pass (§4)
- [ ] Factory self-test read and checked against the board revision (§4.1)
- [ ] **§5.1 boot matrix** walked — one unit per radio firmware, banner strings recorded
- [ ] §5.4 walked on the models the release's changes actually touch (§5.4.5), rows recorded
- [ ] Rest of §5 walked on at least one unit, results recorded
- [ ] **§5.12 event channel** walked on each platform: the button and TTL steps by hand, the rest by the release tier or by hand
- [ ] **§6.4 host stack** exercised against the release candidate, with the *shipping* host versions
- [ ] **§6.4.5** — a recording from the previous release still imports
- [ ] **§6.5** version skew walked in both directions
- [ ] Any compatibility change handled per §6.6: version bumped, document updated, host reference updated, release notes name the host version required
- [ ] §7 regression cases considered against what changed
- [ ] `version.h` — all four values changed together, string zero-padded
- [ ] `FirmwareIdentifierList.txt` in step, if a build was added
- [ ] Documentation updated for every behaviour change in the release
- [ ] Release notes name what changed and what was tested

The release itself happens in two steps, and the checklist splits across them
(§10):

1. Trigger `build-release-firmware.yml` by **workflow_dispatch**. The push
   trigger is commented out on purpose, so releases are never accidental. This
   publishes a **release candidate**: a GitHub pre-release, built on the tagged
   commit, that customers are not offered.
2. Test that candidate, attach the results to it as reports, and run
   `promote-release.yml`. The gate reads the reports and makes the release
   public only if every required item is covered on that exact commit.

The gate checks the items a person can read off the candidate: the Shimmer3
build warnings (§3.2), flash and RAM (§3.4), and everything from "On-device
suites pass" through "§7 regression cases". They are listed in
`Test/hil/required/`, and `Test/hil/hil_signoff.py` records them as a report.
The rest are settled before the build is triggered, or are CI's (§2).

### 8.1 A shared-library change spans two releases

A change to `log-and-stream-common` is not released. It ships when a platform
firmware bumps its submodule pointer and releases — so a shared change needs
**both** platforms taken through §3 onwards before it can be called released,
even if only one of them ships first.

---

## 9. Extending the host tests

This is the cheapest testing you have, and the list in §2.2 is short because of
what is reachable, not because of what is worth covering.

### 9.1 What makes a module reachable

`log_and_stream_externs.h` declares what each platform firmware must implement.
Shimmer3 implements it against the MSP430 HAL, Shimmer3R against the STM32 HAL,
and `Test/host/stubs/` against nothing at all — a third platform, for a PC.

**A module is host-testable exactly to the degree that it reaches the platform
through that contract.** Anything needing a new stub is telling you it reached
around the abstraction, which is worth knowing on its own.

`Test/host/stubs/README.md` has the mechanics. The short version: nothing there
redefines a type, struct or constant from this repository — only
`log_and_stream_includes.h` is shadowed, and only to cut the subsystems whose
headers need firmware-side files. Struct layouts a test sees are the firmware's
own, which is what stops a green test from meaning nothing.

### 9.2 The next candidates, roughly by value

| Module | What a test would pin | What it needs first |
|---|---|---|
| `SDCard/shimmer_sd_cfg_file.c` | `sdlog.cfg` parse and generate, round-trip, malformed input | More of `ff.h`: the stub carries only what `Calibration/` uses |
| `Configuration/shimmer_config.c` | The 512-byte InfoMem image: validation, defaults, clamping | Nothing: `test_calib_persist` already links it, with the stubs it needs |
| `TaskList/shimmer_taskList.c` | Task priority and the set/clear/get-list bitmask | The firmware-side `shimmer_definitions.h` |
| `Comms/shimmer_bt_uart.c` | Command framing and the parser, against the protocol document | An `RN4678.h` stub; it is a large module |
| `GSR/gsr.c` | Auto-range switching and its settling behaviour | Detangling from the HAL headers |
| `SDCard/shimmer_sd_header.c` | The binary file header, against the SD format document | An `fx_api.h` stub, and more of `ff.h` |
| `EEPROM/shimmer_eeprom.c` | The memory map and the branding record | The `BAUD_*` enum out of `Comms/` |

Each stub added brings its whole subsystem within reach, so the order above is
roughly the order of return.

### 9.3 Adding a suite

1. Write `Test/host/test_<module>.c`, guarded with
   `#if defined(SHIMMER_HOST_TEST)` — **the guard is not optional.** Both
   firmware projects compile every `.c` under this repository, and the file
   defines `main()`.
2. Include `host_test.h` for the assertion helpers.
3. Add it to `SRC_test_<module>` and one of the suite lists in
   `Test/host/Makefile`. CI picks it up with no workflow change. A
   dual-platform suite that needs its own define sets `DEFS_test_<module>`:
   `test_leds` links the real `LEDs/shimmer_leds.c`, so it passes
   `-DHOST_TEST_LINKS_LEDS` to drop `host_stubs.c`'s stand-ins for it.
4. If it should be built for both platforms, put it in
   `DUAL_PLATFORM_SUITES`. Prefer that where the module has any `#if
   defined(SHIMMER3...)` in it at all.

### 9.4 What a good case here looks like

The suites in §2.2 follow four habits worth keeping:

- **Test against the real caller.** `test_util` covers `ShimUtil_ItoaWith0` at
  three digits because that is what `ShimSdDataFile_makeBasedir()` passes, not
  because three is a round number.
- **Pin behaviour you do not endorse, and say so.** Several cases are marked
  *PINNED, NOT ENDORSED* — the SD directory counter wrapping at 1000, the
  cumulative low-battery count. They document a limit so that changing it is a
  decision rather than an accident.
- **Prefer an exhaustive sweep to a handful of examples** where it is cheap.
  `test_rtc` converts every day from 2000 to 2099 in a few milliseconds, which
  covers the leap-year rule and all twelve month lengths without anyone listing
  them.
- **Reach for an independent oracle** where one exists. A round-trip proves
  self-consistency; Python's `datetime` proves correctness.

---

## 10. The release gate

A release is made public only when there is recorded evidence that the exact
build was tested. The gate turns §8 from a checklist someone can forget into a
step the release cannot skip.

```
build-release-firmware.yml ──► pre-release (candidate)
                                   │  build-info.json: commit, version, submodule commit
                                   │
         testers / the rig ──────► │  hil-report*.json attached
           whoever triages ──────► │  hil-disposition*.json attached, if any (§10.2)
                                   │
promote-release.yml ──► hil_gate.py ──► public release, Jira version released,
                                        test summary appended to the notes
```

| File | What it is |
|---|---|
| `Test/hil/required/<platform>.json` | The items every candidate must cover, each citing the section of this document it comes from |
| `Test/hil/hil_gate.py` | The gate. Exit 0 = promote, 1 = blocked, 2 = unreadable input |
| `Test/hil/hil_signoff.py` | Walks a person through the required items and writes a manual report |
| `Test/hil/test_hil_gate.py` | The gate's own tests, run by `make -C Test/host` |

### 10.1 The report

One JSON file per test session, named `hil-report*.json` and attached to the
pre-release. A person writes one with `hil_signoff.py`; the
hardware-in-the-loop rig writes the same format.

```json
{
  "schema": "shimmer-hil-report/1",
  "kind": "manual",
  "platform": "shimmer3r",
  "commit": "<the full 40-character SHA the tag points at>",
  "firmware_version": "1.01.022",
  "bench": "<machine or bench name>",
  "operator": "<who ran it>",
  "created": "2026-10-12T10:00:00Z",
  "results": [
    {"id": "gate4.boot_and_identity", "status": "pass", "note": "banner recorded"},
    {"id": "gate5.version_skew", "status": "not_covered", "waiver": "ABC-123"}
  ]
}
```

`kind` is `manual` or `automated`. `status` is `pass`, `fail` or `not_covered`.
A `waiver` is the issue key under which someone accepted a failure or a gap, and
the issue is where the reason is kept.

An automated report also has `run`: the markers, the programs found running that
distort Bluetooth figures (`interference`), how the run held the bench
(`bench_lock`, §10.4), the image's hash, and `run.hardware`. That last names
the hardware the session used, so a figure can be traced to what gave it and
reports from different benches told apart:

- `host`: the PC's name, its OS, and each Bluetooth adapter with its driver
  version;
- `kit`: the bench's fixed hardware (the USB hub, the Base6, the ST-Links);
- `units`: each unit the session tested, with its MAC, USB serial, radio or
  module build, board, and Base6 slot or hub port, as `rig.toml` describes it.
  Beside the `radio` from `rig.toml`, `radio_reported` is the Bluetooth module
  string the unit itself gave over its dock before its first test. On a
  Shimmer3R that is the `CYW20820 app=...` line, which from v1.01.027 ends in
  `build=<name>` on an Infineon test build; on a Shimmer3 it is the RN42 or
  RN4678 banner. A unit that could not be read has `radio_unread`, with the
  reason, instead. Reports written before these fields existed have neither.

The gate does not read `run`.

- **An unwaived `fail` blocks** wherever it appears, unless a disposition clears
  it (rule 3).
- **An unwaived `not_covered` is a gap, not a failure.** It covers nothing, so a
  required item still blocks unless another report passes it (rule 4). A gap in
  an item that is not required is listed, and does not block. A bench that cannot
  run an item says so with `not_covered`, and another bench can cover it.

### 10.2 The rules

1. **At least one report.** A candidate nobody tested stays a candidate.
2. **Every report is about this build.** Platform, full commit SHA and version
   must all match the candidate. One stale report rejects the whole set rather
   than being ignored, because it means someone believes they tested something
   they did not.
3. **A failure blocks, wherever it is.** That includes items that are not
   required. A pass on one bench does not cancel a failure on another; a waiver
   does. So does a disposition, for a failure the firmware did not cause that a
   later run on the same bench passed (below).
4. **Every required item is covered** — passed in some report, or waived.
   Coverage can be split across reports, so different people or benches can each
   take a share of the list.

**Dispositions.** A first run can fail for reasons that are not the
firmware's: the PC's Bluetooth state, a slow first write after a flash, a
serial timeout on the dock. The run that follows on the same bench passes. A
waiver is the wrong tool for that, because it accepts a failure, and leaving
the failing report out drops the evidence. A disposition keeps the report and
says why the failure does not count. It goes in a file named
`hil-disposition*.json`, attached to the pre-release beside the reports:

```json
{
  "schema": "shimmer-hil-disposition/1",
  "platform": "shimmer3r",
  "commit": "<the full 40-character SHA the tag points at>",
  "firmware_version": "1.01.022",
  "operator": "<who triaged it>",
  "created": "2026-10-12T12:00:00Z",
  "dispositions": [
    {"report": "hil-report-bench-1.json", "id": "smoke.ble_throughput",
     "class": "host", "reason": "host LE connection state; A/B showed both builds alike",
     "issue": "ABC-123"}
  ]
}
```

Each entry names one failed result, by the report's file name and the item id,
its cause class (`bench`, `host`, `harness` or `firmware`), and a reason.
`issue` is optional. The failure is cleared only when all of these hold:

- the class is `bench`, `host` or `harness`. A `firmware` failure can be
  recorded, but it still blocks, because accepting one is a waiver's job;
- a report from the same bench, `created` later, passes what failed. If the
  result lists its `units`, each unit that did not pass must be seen passing
  in a later report, so a re-run of one unit does not clear another. If the
  result names no units, the item itself must pass later. A failure in that
  later report blocks in its own right, and needs its own disposition;
- the item is still covered as rule 4 asks. A disposition clears a failure,
  and covers nothing.

A cleared failure does not block, and it is not hidden. The summary, and so the
release notes, list it under **Failed, then passed** with its class, reason and
who wrote the disposition, and the required item's row says
`failed, then passed: <class> (<reason>)`. A disposition the gate cannot match
rejects the set, as a stale report does: an unknown report, an item that did not
fail there or is already waived, an unknown class or field, a missing reason, a
second disposition for the same failure, or another platform, commit or version.
A disposition that is well formed but cannot clear its failure (no later pass,
or class `firmware`) is shown beside that failure in the reasons it is blocked.

The gate takes disposition files with `--disposition FILE`, repeated for each.

### 10.3 Changing what is required

The required lists start as the §8 items a person signs off by hand. As the rig
learns to cover an item, its automated test ids are added to the list, and the
manual item can then be retired. Change a list in the same pull request as the
tests that cover the new items, and never weaken it in the pull request that
needs it weakened.

### 10.4 The automated suite

`Test/hil/` is also a pytest suite that runs on a bench and writes the same
report (`kind: automated`). `run_rc.py <tag>` downloads a candidate, flashes it
(Shimmer3R, over USB DFU or SWD), runs a tier and writes
`hil-report-<bench>.json`. Each bench describes its hardware in a `rig.toml`.
A test the bench cannot run is reported `not_covered` rather than passed, so
the gate knows another bench must supply it. A known failure blocks the
release like any other (§10.2, rule 3) unless it is accepted:
`run_rc.py <tag> --waive <item>=<issue>` writes the issue key into that item's
result, as a sign-off's waiver does (§10.1). `--waive <item>@<unit>=<issue>`
accepts it on that unit only, and the item counts as waived only when every
unit that did not pass it is named under one issue. Use that for a known fault
of one radio or board, so the waiver can't also hide a regression on another
unit. Each result lists every unit's status under `units`. A waiver decided
after the run goes in with `hil_report.py waive <report> --waive
<item>[@<unit>]=<issue>`, under the same rules. It records who added the waiver
and when under `run.waived_after_run`, and keeps the original report beside it. Setup and layout are in
`Test/hil/README.md`.

**One run on a bench PC at a time** (DEV-1603). In November 2026 two runs on
one bench opened the same COM port, and both reports were invalid: each
recorded the other's interference as firmware faults. So a run holds the PC's
bench lock, `%PROGRAMDATA%\shimmer-hil\bench.lock` (`Test/hil/rig/lock.py`):
- **Whole runs.** `run_rc.py` takes the lock before it downloads or flashes,
  and holds it to the end. pytest takes it once an item will run on the bench,
  or inherits it from `run_rc.py`.
- **Both harnesses.** The Verisense harness in verisense-firmware takes the same
  file, so neither product's run can share the PC's Bluetooth adapter, hub or
  ports with the other's.
- **Held ports.** A run also refuses to start when another program holds a port
  it will open: a Shimmer3R's USB port, or the Base6's multiplexer or dock UART.
- **Evidence.** A run that did not hold the lock writes no report. The report
  records how the lock was held under `run.bench_lock`.

**Every Shimmer3R starts the run from one configuration** (DEV-1463). The smoke
and soak tests set only what they measure, the sensors and the sampling rate,
and keep the rest of InfoMem as they find it. Without a baseline, the rest is
whatever the unit's last bench session left. On the v1.01.026 run that was:
- the sound-level channel on one unit, which failed both throughput items
  before they measured anything;
- audio recording on three of four units, so their logs ran under a different
  SD load from the fourth's;
- a byte 232 trigger mode on two units, and low-battery auto-stop on two.

So before its first test, the suite writes `rig/baseline.py`'s configuration
to every Shimmer3R it tests, over the dock, and reads it back. That
configuration is the firmware's own default (`ShimConfig_setDefaultConfig`, as
v1.01.026 writes it for `RESET_TO_DEFAULT_CONFIGURATION`). It is 51.2 Hz with
low-noise accel, gyro, mag and VBatt, the default ranges and ExG registers,
the button on, no auto-stop, and bytes 232 and 233 at 0.
- **Kept from the unit:** what describes the unit rather than configures it.
  That is its calibration blocks, Shimmer name, MAC, Bluetooth baud and PIN
  bytes, and the TCXO bit.
- **Defined in the suite, not sent as `0x5A`:** a run has to start from the
  same bytes whichever release it tests. `0x5A` also renames the unit and
  zeroes its baud byte.
- **A read-back that differs stops the run.** The calibration the firmware
  recomputes for the configured ranges, and `flagWriteCfgToSd`, are allowed
  to differ.
- **A unit the run cannot reach fails its own items only.** That means its dock
  doesn't answer, or its port or drive is gone or never came. The other units
  run, and the reason heads each of the unit's items in the report.
- **The unit is reset only if its own configuration had SD sync or
  `bluetoothDisable` set**, the one setting the firmware reads at boot.
- **The unit's own InfoMem goes back at the end of the run.**
- **The report's `run.unit_config` names the baseline and a hash of its
  bytes.**
- **`--keep-unit-config` turns the baseline off**, for an experiment that
  needs a unit's own configuration, and the report says so.

Shimmer3 units keep their own configuration until a Shimmer3 baseline is
captured. Each test still restores what it found, which is now the baseline.

**A Shimmer3R's USB goes away while it senses.** With USB-C in,
`ShimSens_startSensing()` tears the unit's USB device down, CDC port and drive
together, and the stop brings it back with `USB_init()`. So every docked
stream is a removal (Windows logs Kernel-PnP event 1010, "surprise removed")
and then a fresh enumeration
([SHIMMER3_DOCK_PROTOCOL.md](SHIMMER3_DOCK_PROTOCOL.md) §7). The COM port can
be back before the rest of the device. On 28 Oct 2026, 2 of 88 release-tier configure steps failed straight
after a docked stream: no reply, or the port's I/O aborted (DEV-1368). So
before its first dock exchange after sensing or a re-dock, the suite waits
until the unit's CDC port and drive are both present
(`s3r_usb.wait_usb_settled`), with no fixed delay after that. Nothing retries
the release tier's configure step, so an exchange that fails once both are
back is a finding about the unit, not the re-enumeration. The smoke tier's
InfoMem restore does retry, so the unit is not left with a test's
configuration, and notes any failed attempt on its item. `smoke.usb_replug`
and `soak.dock_cycles` still talk to the port as soon as it appears, as a host
would, because that is what they check.

**Host service stalls.** Every failed dock exchange after a re-enumeration on
28-29 Oct 2026, two in the release tier and one in `soak.dock_cycles`, fell
inside a 30 s stall on the bench laptop (DEV-1368).
- **What a stall is.** Two Windows services that handle device events, an
  endpoint-security sensor and the search indexer, stopped answering the
  Service Control Manager. It logged System event 7011 for each when it gave
  up, 30 s after the stall began.
- **They look host-side.** Each stall began as a unit re-enumerated, but
  stalls also came with no failure, and with no Shimmer on USB at all.
- **Waiting for the port and drive does not outlast one.** So when a dock
  exchange fails within 35 s of the unit's last USB arrival (PnP's
  LastArrivalDate), the suite waits until a stall over the failure would be
  logged, about 32 s after it. If one was, it raises `HostServiceStall` naming
  it (`s3r_usb.stall_named`).
- **It is still a failure.** Nothing retries the release tier's configure
  step. The bench's record of these stalls, and how to triage one, is in
  bench-tools `hil/known_issues.md`. `soak.dock_cycles` counts such cycles
  apart from its failures and notes them.
- **The dock link configures the port once.** It used to restore the port's
  timeout after every exchange (`DockLink.read_reply`). pyserial reconfigures
  the port at every timeout assignment, which sends the unit CDC control
  requests, and that call was the one that failed with WinError 995 inside a
  stall.

The **smoke** tier, Shimmer3R over USB-C:

| Item | Checks |
|---|---|
| `smoke.boot_identity` | Hardware 10, LogAndStream identifier, the candidate's version, the MAC that `rig.toml` names |
| `smoke.config_roundtrip` | The configuration reads back exactly as written, and a rate change round-trips; byte 230 bit 0 is self-set by design |
| `smoke.dock_protocol` | The dock protocol over USB CDC, command by command ([SHIMMER3_DOCK_PROTOCOL.md](SHIMMER3_DOCK_PROTOCOL.md)). Every GET in its Appendix A, checked for length and against `rig.toml` and the candidate; two clock reads half a second apart must advance by the time that passed. The writes, each read back: the clock, set to the PC's time, which must clear `rtcSetByBt` (byte 217 bit 7) and change nothing else in InfoMem; the board ID page and a page of EEPROM, each rewritten with its own bytes (an unprogrammed ID page is not written); `ENTER_BOOTLOADER` armed for 5 s, cancelled with 0, and outwaited on the same port. Every error reply: an unknown command byte, a LEN of 0 or over 133, a bad CRC, unhandled components and properties, a byte too many on a fixed-size property, and lengths and offsets out of range, each followed by a request that must be answered. The framing rules of the dock protocol's §2.1: junk before the `$`, a frame in two writes 20 ms apart, and a 250 ms gap, which must abandon the frame. Two requests in one write are recorded, not judged: the protocol is one request at a time. What it writes it puts back, and a write that ought to be refused carries the unit's own bytes |
| `smoke.bt_identity` | Over Bluetooth: hardware 10, the LogAndStream identifier and the candidate's version; an SD card present and usable |
| `smoke.bt_stream` | 10 s stream: packet framing, no lost or duplicate samples, the rate on the device clock |
| `smoke.usb_replug` | Undock and re-dock: the CDC port, the dock protocol and the SD drive all return |
| `smoke.usb_throughput` | Docked: a 32 MiB file written to the SD drive over USB mass storage and read back, both around the PC's file cache, compared, then removed. Write and read bytes per second against this unit's USB baseline (below); a read within USB Full Speed is reported as pointing at the link. `not_covered` without a baseline, with the figures to record, and on a host other than Windows |
| `smoke.sd_log` | Undock, log 15 s by Bluetooth command, re-dock; the new session's header matches the inquiry, and the records have no lost samples |
| `smoke.sd_log_after_transfer` | The DEV-1742 and DEV-1746 regression cases (§7), on the required list. Undocked, three times: connect, list `data/` (`SD_LIST_DIR_COMMAND`), disconnect; connect again, log 5 s by Bluetooth command, stop, disconnect. The listing must be answered with status 0, the logging status must show within 10 s of `START_LOGGING`, and the SD error bit must be clear while logging and after the stop. Re-docked, the card must hold a session for every log start, each with no lost or duplicate samples, jitter within a quarter period, and its whole 5 s. Up to v1.01.031 the first log start left the unit silent for about 2 minutes, then logging with the SD error set. A unit that misses the logging status is given 180 s to answer and is then stopped, so the items after it find it idle, and the failure says how long it was silent. The unit's own configuration |
| `smoke.sd_start_midstream` | Undocked, six 2 s SD logs started and stopped inside one 256 Hz stream, link CRC on, each started with `START_LOGGING` alone, as hosts start a log on a live stream. The clock is set before the stream, never during it: no host software sends `SET_RWC` mid-stream. The stream's stamps must never step back or sideways: no stamp at or behind the one before, no move of the sampling grid, no lost or duplicate samples, jitter within a quarter period. Each problem is reported with the cycle it followed. A status query must show logging, and the card must hold one new session per cycle. The same session with `SET_RWC` before every other start is `smoke.sd_clock_set_midstream` |
| `smoke.sd_clock_set_midstream` | `smoke.sd_start_midstream` with `SET_RWC` before every other start, as the reference host once did before every log start; the plain cycles stay in as the control. The last of those asks for the host's time plus 3 s. The stream's stamps must never step back or sideways: no stamp at or behind the one before, no move of the sampling grid, no lost or duplicate samples, jitter within a quarter period. Each problem is reported with the cycle it followed, and with how many clock-set and plain starts disturbed the stream. Once the stream has stopped, the clock must read the host's time plus 3 s within 0.25 s: a set made while sensing takes effect at the stop (DEV-1539). The clock is then set to the host's time and must read it. A status query must show logging, and the card must hold one new session per cycle |
| `smoke.sd_clock_set_midlog` | Undocked, the clock set to the host's time, then a 10 s SD log by Bluetooth command with a `SET_RWC` 5 s in, asking for the host's time plus 3 s: a host connecting to a unit that is already logging, and setting its clock. While the log runs, `GET_RWC` must still read the host's time within 0.25 s; after the stop, the host's time plus 3 s; then the clock is put back. Re-docked, the new session's records must sit on one grid, with no lost or duplicate samples, jitter within a quarter period, and no step the size of the 3 s set (DEV-1539). Their last record, placed by its stamp against the host's clock (set just before the log), must come within 0.75 s of the `STOP_LOGGING` ACK. The start is reported, not judged: before its first sample the unit makes the session folder and opens the file, and that takes longer the more sessions the trial folder already holds, about 0.2 s with none and 0.9 s with 780 |
| `smoke.sd_inquiry_midlog` | §5.6.7, the DEV-1363 regression case (§7), and one of the two smoke items on the required list. 1024 Hz with every sensor the board has fitted; undocked, `START_LOGGING`, then `INQUIRY` every 0.25 s for 60 s, then stop and re-dock. The new session must have no lost or duplicate samples, jitter within a quarter period, and its whole 60 s; every inquiry must report the layout the log started with. A gap of `TIMEOUT_100_MS / divider + 2` samples (104 at 1024 Hz, a 3,360-tick step) is named as the packet ring's fail-safe. The note says how many inquiries went out. A clean log after fewer than 120 is `not_covered`: v1.01.024 lost samples on about one inquiry in 17, so fewer could miss it by luck. InfoMem is saved to disk and put back |
| `smoke.bt_throughput` | §5.5 against this unit's baseline (below): the data-rate test's bytes per second, with no counter gaps and its stop obeyed and ACKed; then samples delivered per second of a 1024 Hz stream with LN accel, gyro, mag, WR accel and VBatt. Lost samples are the figure, not a defect, but every byte must frame, no stamp may repeat or step back, and none may be more than a quarter period off its slot. First, the IF820 must report the version that the unit's `radio` in `rig.toml` names, and the test build too when `radio` names one, because `radio` picks the baseline. A test build reported but not named, or named but not reported, goes into the note (`Test/hil/README.md`, Throughput baselines) |
| `smoke.ble_throughput` | As `smoke.bt_throughput`, over BLE (the IF820's CYSPP service, data as notifications), against this unit's BLE baseline. `not_covered` when the unit's EEPROM has BLE off (`bleEnabled`, EEPROM memory map §4.2) |

The **fleet** tier is §5.1 made automatic: Shimmer3, one unit per radio
firmware that shipped (RN42 v4.77 and v6.15, RN4678 v1.00.5 and v1.23), all
docked in a Base6. Each unit is found by the MAC it reports over the dock, not
only by the slot `rig.toml` gives it, before anything addresses it: before the
flash, and again when the run starts. Units put back by hand have gone into each
other's slots, and would otherwise be flashed, configured and tested as each
other. A unit found in no slot keeps its own slot, unless another unit answers
there: then it has no slot for the run, and its dock tests are `not_covered`.
`run_rc.py` flashes each unit through its slot with the MSP430 bootloader,
CRC-verifying every block. Mass erase also clears
information memory B-D, which holds the unit's configuration and calibration,
so InfoMem is read over the dock and saved first, then written back after the
flash. The read-back must match it everywhere except `flagWriteCfgToSd` and
the fields that firmware newer than v1.01.009 corrects on that write: bytes 232
and 233, `userButtonEnable` and `singleTouchStart`
([configuration](SHIMMER3_CONFIGURATION_INFOMEM.md) §8.3, §8.5). Corrections
there are logged and returned by `flash_slot()`; any other difference stops the
run (DEV-1511). Last, `flash_slot()` sets the unit's real-world clock to the PC's
time over the dock and reads it back, as Consensys does when a unit docks: the
flash resets the MCU, which clears the clock, and a unit left without one shows
"clock not set" on the dock and stamps its logs from 1981. It does this after
the InfoMem check, because a clock set over the dock clears `rtcSetByBt`
(byte 217 bit 7). A clock that does not take is logged and returned, not
raised, since the fleet items judge the firmware's clock handling themselves.

| Item | Checks |
|---|---|
| `fleet.boot_identity` | Hardware 3, LogAndStream identifier, the candidate's version, and a radio banner on the shipped list |
| `fleet.config_roundtrip` | The configuration reads back exactly as written |
| `fleet.dock_protocol` | `smoke.dock_protocol` over the Base6's UART, on each unit. `ENTER_BOOTLOADER` is Shimmer3R only, so a Shimmer3 must answer it `BAD_CMD` |
| `fleet.dock_gpio_external` | `GET GPIO_EXTERNAL` follows the Base6's `SDG` on pin 10: `0` while it pulls the pin low (`SDG,O0$`), `1` once it lets go (`SDG,O1$`, `SDG,I$`), each unit read with its own pull-up ([dock protocol](SHIMMER3_DOCK_PROTOCOL.md) §4.4). Leaves the Base6 with pin 10 an input. `not_covered` on firmware without the request (`BAD_CMD`), or while the unit's TTL capture is armed (`2`) |
| `fleet.mag_seeds` | The calibration dump holds an LSM303 mag record for every range, 0 to 7, and each default among them (zero timestamp, not the range in use) holds its part's values: the LSM303AH's at 0, the LSM303DLHC's at 1-7. Range 0 in use, as on every LSM303AH board, may hold any block but the default up to v1.01.009 gave it, which the boot replaces ([calibration](SHIMMER3_CALIBRATION.md) §6.1). Resets the unit through its slot first, so the dump is the one a docked boot builds; writes nothing |
| `fleet.wr_accel_seeds` | The calibration dump holds an LSM303 wide-range accel record for every range, 0 to 3, and each default among them (zero timestamp, not the range in use) holds the fitted part's values: the LSM303AH's (codes ±2/16/4/8 g) or the LSM303DLHC's ([calibration](SHIMMER3_CALIBRATION.md) §6.1). The part is the one the firmware found: the inquiry's mag channel order when the mag is enabled (X, Z, Y on an LSM303DLHC), else the mag range, which the firmware moves to 0 on any board without an LSM303DLHC. Range 0 with the mag off is not proof, and a failure then says so. Resets the unit through its slot first, because an updated unit that booted undocked holds its SD card's old records; writes nothing |
| `fleet.reboot` | Five resets through the RST line; every boot answers the dock with the same radio banner (§5.1.5) |
| `fleet.bt_stream` | At 51.2 Hz, set by the test, with the unit's own channels: no lost or duplicate samples over 10 s |
| `fleet.bt_throughput` | As `smoke.bt_throughput`, per radio. The 1024 Hz load outruns every one of them, so the stream figure is what the link delivers when saturated |
| `fleet.ble_throughput` | As `fleet.bt_throughput`, over BLE (the RN4678's transparent UART service), on the units with an RN4678. `not_covered` on an RN41 or RN42, or when the EEPROM has BLE off |
| `fleet.sd_start_midstream` | `smoke.sd_clock_set_midstream`'s commands at 51.2 Hz. A Shimmer3's stamps do not step on a clock set, so they stay in here. A Shimmer3 starts logging only undocked, and a Base6 cannot undock one slot, so the log starts are refused: ACKed and ignored, or NACKed for a host that opted in with `FEATURE_LOG_START_NACK` ([BT protocol §6.1](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md#61-the-six-startstop-commands)), which this item does not. Each command must get one reply, an ACK or, for a log start only, a NACK. The clock sets still arrive mid-stream, so the stream is judged the same way, and the clock is checked after the stop as `smoke.sd_clock_set_midstream` checks it, which is how this item sees the set wait for the stop. A disturbed stream or a wrong clock fails; a clean one is `not_covered`, because no log started, and says how many starts were NACKed |
| `fleet.reads_midstream` | A minute at 256 Hz, LN accel only, 1-byte CRC, set by the test and put back, with a battery read every 0.5 s and a status read between them, about 115 of each. Every read is answered, no sample is lost and every packet frames. A gap is attributed to the reply beside it, if any. Firmware up to v1.01.011 lost one sample at about 5% of these replies on an RN4678 v1.00.5 ([BT protocol §6.3](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md#63-interleaving)) |
| `fleet.ble_reads_midstream` | `fleet.reads_midstream` over BLE, on the units with an RN4678, after the settling wait `fleet.ble_throughput` uses. Every RN4678 takes the grouped write path over BLE, so this covers v1.23 too; firmware up to v1.01.011 lost a sample at about two replies in three. `not_covered` on an RN41 or RN42, or when the EEPROM has BLE off |

There is no fleet version of `smoke.sd_inquiry_midlog`. A Shimmer3 logs only
undocked, the Base6 cannot undock one, and `rig/sdfile.py` reads only Shimmer3R
files. §5.6.7 is walked by hand on a Shimmer3 instead.

Neither dock item reaches a Base15 or a single-unit dock. Both carry the
Shimmer3's dock UART through different hardware, and neither is on the bench. Nor
does either reach a Shimmer3R's own dock UART, which answers only while USB is not
up. Those routes stay with the manual §6.4.6.

**The throughput baselines.** The firmware gives no acceptance rate per radio
or baud. These documents give only the Shimmer3R's per-module figures (§5.5).
So the two throughput items judge each unit against figures for the same
bench, from `rig.toml`, built up in two layers:

- **Per radio build:** `[throughput_by_radio]` holds one row per radio build,
  keyed by the exact `radio` string a unit names. A Shimmer3R's link rate
  follows its IF820 module build, which re-flashing the module changes, so
  its rows are the §5.5 figures for that build.
- **Per unit:** the unit's own
  `throughput = { link_bytes_per_s = ..., stream_samples_per_s = ... }`
  entry, which overrides its radio row key by key. A Shimmer3's figures are
  what the previous release gave on that unit.
- **BLE:** `smoke.ble_throughput` has its own two layers,
  `[ble_throughput_by_radio]` and the unit's `ble_throughput`, built the same
  way. A BLE figure depends on the connection the host negotiates as well as
  on the module build, so it is never judged against a classic one.
- **USB:** `smoke.usb_throughput` has only the unit's own
  `usb_throughput = { usb_write_bytes_per_s = ..., usb_read_bytes_per_s = ... }`.
  The SD card sets the figure more than any build does, so there is no table
  by build, and a unit fitted with another card needs its figures recorded
  again. A Shimmer3 has no USB-C, so a Shimmer3 unit cannot have one.
- **Module check:** the Shimmer3R items first check that the module reports
  the version its `radio` names. Test builds report their release's version,
  so which build of a version is fitted is for `rig.toml` to say.

How each figure is judged:

- **Below:** a figure more than 5% under its baseline fails. The same build
  repeats within 0.3% when run interleaved, so the margin is for bench drift.
  A row may set its own `tolerance` instead. The Shimmer3R module rows use 10%
  for the day-to-day spread §5.5 records.
- **Above:** a figure more than its tolerance over it is noted.
- **No baseline:** the unit is reported `not_covered`, with the measured
  figures in the reason.
- **Restore:** the load is stored configuration, so InfoMem is written back
  afterwards.

Treat a shortfall as a finding, and confirm it with an interleaved A/B of
release and candidate on that unit before acting on it.
`Test/hil/README.md` says how to record a baseline.

**Logging started mid-stream.** The release rows that stream and log start
both together (`START_SDBT`), so the `sd_start_midstream` items are the ones
that start a log while a stream is already running. That is what a host does
when it adds logging to a live stream. A stamp behind its predecessor by more
than the unwrap's reorder window (`SHIMMER3_STREAMING_DATA_FORMAT.md` §2.1) is
read as a counter wrap, so every later sample lands 512 s late. A forward step
is not proof of lost samples: on Shimmer3R firmware before DEV-1539, setting
the clock mid-stream stepped the counter, and the stamps cannot tell the two
apart. Either way it is reported as a step off the grid. Every release run
from v1.01.024 to v1.01.027 failed this way at its clock-set cycles, never at
its plain ones. The first clock-set cycle stepped forward about 500 ticks: the
transit time of a set over an idle link, less that of one sent mid-stream. No
host sends `SET_RWC` mid-stream, so `smoke.sd_start_midstream` leaves clock
sets out, and `smoke.sd_clock_set_midstream` holds the firmware to the rule
that a set waits for the stop. The stream runs with link CRC on, because
without it a frame is confirmed by its timestamps. A single late stamp is
still confirmed by the
packets after it, back on the grid, but a grid that moves would be dropped as
misframes instead of judged (`Test/hil/README.md`, "Which bytes are packets").

The **release** tier runs a configuration matrix on each platform. On Shimmer3R
it is the one in `Test/hil/matrix/s3r_release.toml`. There are about 30 rows, chosen so every
pair of the following appears in at least one row: rate (51.2 to 1024 Hz),
sensor set, mode (Bluetooth stream; SD log, with the hub port acting as the
undock; or both together) and Bluetooth CRC mode. Two of them are five-minute
logs. Each row is its own item, `release.<row>`:

- **Configuration.** The rate, sensor bits and ranges are written as raw
  InfoMem and must read back exactly. So must "logging starts only by command"
  (`userButtonEnable` on, byte 232 0): the rows start and stop logging over
  Bluetooth, and a unit set to log on every undock would already be logging,
  and recording audio, before the link is up. The unit's own setting comes back
  with its InfoMem after the matrix. Every enabled sensor's ODR must then
  cover the packet rate, because the firmware raises it (§10.6 of the InfoMem
  document); a part already at its ceiling is accepted there. Sensors the board
  does not have are left out (`rig/s3r_boards.py`).
- **Timing and framing.** No lost or duplicate samples, jitter within a quarter
  period, and the rate measured on the device clock. Every frame is confirmed
  before it is accepted: its CRC when a mode is on, its timestamps when not. A
  stamp off the grid with the packets after it back on it is a late stamp,
  failed as jitter, not as bytes that did not frame (DEV-1464).
- **Signals at rest.** LN and WR accel read |a| ≈ 1 g, the gyro mean is ≈ 0,
  no axis is stuck, staircased or saturated, and VBatt is 3.0-4.3 V.
  Calibration comes from where a host would take it: `GET_ALL_CALIBRATION` for
  a stream, the file's own header for a log. The calibration blocks stored in
  InfoMem do not follow a range written straight to InfoMem until the next log
  start or reboot; the other two sources do.
- **Stream and log together.** Every streamed packet must be in the SD log,
  byte for byte.
- **Audio** ([SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md)). Every logging row writes
  configuration byte 233: the row's `audio` mode, or 0. Five `audio_*` rows record:
  each mode while logging and while logging and streaming, the heaviest load
  (1024 Hz, every sensor, mode 2) and a five-minute mode 2 log. On those rows:
  - status byte 1 must show recording within 5 s of the log starting, and clear
    within 5 s of the stop. While streaming it is read from the pushed status
    frames;
  - after the stop, `GET_AUDIO_STATUS_COMMAND` must say stopped, with no fault,
    silence, escape-hatch write, write error or skipped chunk;
  - the session's audio files must be the mode's, paired with the data file
    (same experiment, session and number; the same initial timestamp, config
    time, MAC and firmware), closed, and without a fault;
  - the audio must start 0.1-1.5 s after the data file's initial timestamp,
    or from 0.2 s before it on a row with the sound level on, whose log joins a
    capture already running ([SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md) §1). It
    must end with the log, and the audio clock must be within 300 ppm of the
    Shimmer clock;
  - the fingerprint's chunks must be numbered without a gap, as many as the
    audio allows less the one or two a stop drops, and each chunk's clock within
    8 ticks of the line through them all and of the WAV's clock;
  - the counters in the file headers must equal the status;
  - the WAV must hold sound: an RMS of at least 1 LSB, which a quiet room passes
    and a dead microphone does not. The level is reported, not judged.

  A row with audio off must leave no `audio/` directory for its session.
  Nothing recomputes the fingerprint; the bench recorder's tools do that. A WAV
  records the bench room, so the test reads it where it lies on the card and
  then deletes it. A row that fails first copies each WAV's 512-byte header to
  `wav-headers/` beside the report (under `Test/hil/out/` for a run with no
  report), as `<unit>_<row>_000.WAV.hdr`. The header holds the file's clocks and
  counts and none of its sound, so the chunk clocks can be checked against the
  WAV's clock again later. The .AFP and data file stay on the card. A row that
  fails before the card is read leaves its WAV there.
- **The sound level** ([SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md) §8). Every row
  writes configuration byte 233 bit 4: the row's `sound_level`, or 0. Four
  `level_*` rows turn it on:
  - streaming at 128 Hz with only the magnetometer, so the level alone makes up
    the packet's SPI stage;
  - streaming at 512 Hz with the IMU;
  - logging GSR at 128 Hz with the fingerprint;
  - streaming and logging at 1024 Hz with every sensor, raw audio and the
    fingerprint.

  On every row, stream and log alike (`rig/sound_level.py`):
  - channel `0x38` must be in the packets exactly when the bit is set;
  - the first level must arrive within 0.5 s on a stream, or 1.5 s in a log's
    file, since a log's start holds it back (SHIMMER3R_AUDIO.md §8);
  - no sample after it may say "no level" (`-32768`);
  - every level must be between 20 and 110 dB(A);
  - the value may change at most once per 128 ms block.

  The level itself is reported, not judged against a meter.

Two observations are kept as their own items so they do not fail every row
they touch: `release.sd_log_start` (samples lost in the first second of a log)
and `release.stop_ack` (a stream stop that goes unACKed, or leaves the link
silent until a reconnect). Each of their notes starts with the unit and the
row, for example `s3r-7a62: audio_fp_1024hz_both: 79 samples lost in the first
1 s`, because one item gathers them from every unit.

On **Shimmer3** the matrix is `Test/hil/matrix/s3_release.toml`, 13 rows run on
each Base6 unit, one per shipped radio. `run_rc.py --tier release` picks it for
a Shimmer3 candidate. Each row is its own item, `release.<row>`. Every row
streams; none logs. A docked Shimmer3 gives its SD card to the dock and refuses
a log start, and a Base6 cannot undock one slot, so logging and logging while
streaming stay with the manual §5.6. The rows differ from the Shimmer3R tier in
four ways:

- **Configured over Bluetooth, the customer's route.** A row's `configure`
  field picks how:
  - `infomem`: the whole 384-byte image in three `SET_INFOMEM` pages, as
    Consensys writes it. This exercises the InfoMem flash write the firmware
    makes with the radio held off (DEV-1246).
  - `commands`: `SET_SENSORS`, `SET_SAMPLING_RATE`, the range commands and the
    ODR commands, each read back with its `GET`, as older hosts do.

  The rows cover each method with each rate, sensor set and CRC mode.
- **The dock only checks and restores.** After the write, InfoMem is read over
  the Base6 dock and must equal what was meant, byte for byte (byte 230 bit 0
  excepted). That comparison is its own item, `release.bt_config`. A row whose
  configuration did not take is not streamed, and is reported `not_covered`.
  Each unit's InfoMem and calibration dump are saved before the first row and
  put back after the last, the dump over Bluetooth and then InfoMem over the
  dock. The dump needs it because every `SET_INFOMEM` that covers a
  calibration block re-stamps that block's record for the range the image sets
  (BT_COMMUNICATION_PROTOCOL §7.5).
  A unit that takes the Bluetooth link but answers nothing fails that row and
  is reset through its Base6 slot. The rows after it then still run, and its
  dump can still go back. A reset clears this state (known issue DEV-1136).
- **The host derives the ODRs.** Shimmer3 firmware does not raise an ODR to
  cover the packet rate: §10.6 of the InfoMem document is Shimmer3R's. So each
  row writes ODR codes that cover its rate on every Shimmer3 part
  (`Test/hil/rig/s3_config.py`), and each InfoMem write carries the calibration
  dump's own blocks for the ranges it sets, as Consensys does. Otherwise the
  write would file the old range's calibration under the new one. A wide-range
  accel range code means the part's own register value: ±2/4/8/16 g on an
  LSM303DLHC, ±2/16/4/8 g on an LSM303AHTR or the ICM-20948 standing in for it.
- **Every row fits the slowest radio.** RN42 v4.77 delivers about 15.5 KB/s of
  a saturated stream on the bench. Each row needs at most 75% of that, so a lost
  sample is a finding and not the link. If a unit's own throughput baseline in
  `rig.toml` says a row does not fit, that row is `not_covered` on that unit,
  with the figures. The MCU has a ceiling of its own, about 950 Hz with 13
  channels (DEV-1308), so the 1024 Hz rows carry only the LN accel.
- **Loss the radio refused is reported, not failed.** After each stream the
  row reads `GET_BT_TX_COUNTERS_COMMAND` (BT_COMMUNICATION_PROTOCOL §7.12),
  which counts every data packet the firmware refused, and why. An RN4678
  module can hold RTS, its flow-control line, for 0.25–0.8 s, several
  kilobytes at these rates. The firmware refuses samples meanwhile, and no MCU
  queue can hold that much.
  - **When it passes:** every sample the stream lost was refused while the
    module held RTS, nothing was refused for any other reason, and every packet
    the firmware queued arrived. The loss is then the radio's, the note says
    how many samples and the longest hold, and the loss does not fail the row.
  - **Anything else still fails:** a refusal for a full queue or a held reply,
    a packet queued and never received, or more lost than the radio refused.
  - **Older firmware:** without the counters, every loss fails as before.

The checks after the stream are the Shimmer3R tier's:

- **Timing and framing:** loss, duplicates, jitter, device-clock rate, link CRC.
- **The inquiry:** its divider, setup bytes 6-9 and the channel list in the
  firmware's order (STREAMING_DATA_FORMAT §4.1) must match what was stored. The
  magnetometer may be listed X, Z, Y, the LSM303DLHC's order.
- **Signals at rest:** the gyro and the LSM303DLHC magnetometer are decoded
  big-endian. The magnitude and mean checks are made only where the unit's
  calibration dump holds a real calibration for that range. A firmware default
  seed carries no offset, and an MPU9x50 gyro can sit tens of dps off zero
  without one.

`release.stop_ack` is kept apart as on Shimmer3R.

**The event channel** (§5.12) is in the release tier on both platforms
(`Test/hil/rig/events.py`). On Shimmer3R every row writes byte 232, 0 unless
the row sets `button_log_mode`, with `userButtonEnable` on, so no row's undock
starts a log before the row does. It must read back as INFOMEM §8.3 keeps it.
Every logging row checks the SD header's copy at byte 225. Three rows,
`events_*`, log with an input recorded. Their event file is read with
`shimmer_event_file.py` and must pair with the data file, open and close with
it, have a heartbeat at least every two minutes, and hold no edges, since
nothing touches the button or the input. A row whose byte records nothing must
leave no event file. Four items of their own are in
`Test/hil/tests/test_event_channel.py`:

| Item | Platforms | Checks |
|---|---|---|
| `release.evt_config` | Both | 19 values of byte 232, each written with `singleTouchStart` set: kept, reserved, invalid and legacy, with `userButtonEnable` on and off. Each must read back as §8.3 keeps it, `userButtonEnable` held at the mode's equivalent and `singleTouchStart` cleared. Shimmer3R writes the whole image over the USB dock; Shimmer3 writes one byte at a time over Bluetooth, as §8.3 tells a host to. SR48-6-0's rules apply on that board |
| `release.evt_bt_stream` | Both | `0x24` written with a one-byte `SET_INFOMEM`, then BT protocol §7.15: the opt-out probe is ACKed and brings nothing; the opt-in brings the initial state as one CRC-checked frame at sequence 0; the status shows the stream on, the TTL input armed and nothing lost; nothing more arrives in 10 s; the opt-out disarms; a second opt-in starts at sequence 0 again; a new connection starts opted out. The initial state must show the input low on Shimmer3R. In a Base6 the input is the dock's pin 10, so there its level is noted, and an edge fails with that named |
| `release.evt_log_triggers` | Shimmer3R | Undocked by the hub port: `0x11` ACKs `START_LOGGING` (the item does not opt in to the NACK) and puts no session on the card; `0x09` starts a log on the undock; `0x01` does not, and `START_LOGGING` then does |
| `release.evt_session_number` | Shimmer3R | A short log with presses recorded, its `data/` session folder deleted over USB, then another: the second must be numbered past the first, whose event folder is still there |

`Test/hil/tests/test_log_start_nack.py` holds one more, on both platforms. It sets byte 232 to `0x11` over Bluetooth, so that every log start is refused whatever the dock does, and puts the byte back afterwards:

| Item | Platforms | Checks |
|---|---|---|
| `release.log_start_nack` | Both | BT protocol §6.1 and `SET_FEATURE` `FEATURE_LOG_START_NACK`: without the opt-in `START_LOGGING` is ACKed; after it `START_LOGGING` and `START_SDBT` are NACKed; opting out, `FEATURE_NONE` and a new connection each bring the ACK back. Nothing may log or stream. Firmware that NACKs the feature is skipped |

Run release-tier rows with STM32CubeIDE, Consensys and Phone Link closed. The
suite warns when they, or the Phone Service, are running, and lists them under
`run.interference`. On USB arrival the IDE pages every Bluetooth COM port,
which holds classic throughput near 20 KB/s for most of a minute, below what
the high-rate rows need. Phone Link and the Phone Service use the PC's one
Bluetooth adapter to reach a phone, and this bench's Bluetooth figures moved
while they ran (November 2026).

The **soak** tier is the §5.11 soak, made repeatable: what shows only over
time or repetition. It runs unattended, with durations scaled by
`HIL_SOAK_SCALE` (3 is an overnight run), apart from the Shimmer3 long log,
which needs someone at the bench and runs only with `--attended`. It is
**advisory**: never required for a release. Its notes carry rates, such as
lost samples per hour or failures per hundred reconnects, so candidates can be
compared, and each item still fails if anything happened.

| Item | Checks |
|---|---|
| `soak.long_log` | Shimmer3R, undocked, logging at 256 Hz for 75 min × scale. Every Shimmer3R logs at the same time: each is configured and undocked, the logs are started over Bluetooth one unit at a time, and after one wait each is stopped, re-docked and has its InfoMem put back. Each unit is still judged on its own. The session's files are checked as one recording, and each file must join the next at exactly one sample period across the hourly rollover |
| `soak.long_log` (Shimmer3, `--attended`) | The same log on every Base6 Shimmer3 at once: 256 Hz, low-noise accel, gyro, mag and VBatt, 75 min × scale. The Base6 cannot undock a slot, so the operator takes every unit out with one spoken request and puts them back with another. Each unit is configured over the dock with the button and single touch off, so leaving the dock starts its log (CONFIGURATION_INFOMEM §8.1-§8.3), and with no auto-stop. Bluetooth confirms each log is running and stops it after the wait. Each card is read through the Base6's card reader, and the session found by name: every unit logs into one new trial folder, `HIL_longlog_<config time>`, because a Shimmer3 without its clock set dates its files 1981. The session is copied off the card and checked as the Shimmer3R's is. A Shimmer3 file does not list its channels, so the record layout comes from the header's sensor bitmaps, and the header must also show the log's rate and sensors and span the whole wait. Lost samples pass up to 0.05 % of the samples, with no single gap over 1 s: a Shimmer3 loses a few while its card stalls a write longer than the firmware can buffer (0.010-0.029 % over 75 min at 256 Hz on v1.01.013, the longest gap 523 ms). More, or a longer gap, fails, as do duplicates, zero stamps, bad joins and a header that disagrees. The Shimmer3R allows no loss. Units are found by MAC wherever they were put back, and the operator is asked to move any not in its own slot. A move is an undock, and the log's configuration is still in the unit, so it may write a short session of its own. The log's session is then the lowest-numbered new one, and the rest are noted, not judged. Two new sessions on a unit that was not asked to move still fail |
| `soak.dock_cycles` | Repeated hub-port undock/re-dock. Every cycle, the CDC port, the dock protocol and the SD drive must return; re-enumeration time is recorded. A cycle whose dock exchange failed inside a host service stall (§10.4) is counted apart and noted, not failed |
| `soak.bt_reconnect` | On every unit, connect → status → 3 s stream at 51.2 Hz → stop → status → close, repeated. Counts connect failures, stops without an ACK, links left silent, and lost samples. On Shimmer3, two failed connects in a row trigger a reset through the Base6 and a retry, and the count records whether the reset brought Bluetooth back. A cycle whose loss the radio's RTS holds account for, by the release tier's rule, is counted as `radio_held` and reported, not failed |
| `soak.long_stream` | A long Shimmer3R stream at 256 Hz: lost samples, duplicates, resyncs, jitter, and whether the stop is ACKed |

Only the long logs share time. A unit logging undocked needs nothing from the
PC between the start and the stop, and each writes its own SD card. The other
items run one unit at a time. They hold a Bluetooth link for minutes or
switch a hub port over and over, and the bench shares one Bluetooth adapter,
which holds about three Classic links (DEV-742), and one hub, whose USB
re-enumeration can stall the host's services (DEV-1368). At scale 1 a
Shimmer3R run takes the 75-minute log once and then about 50 minutes per
unit: about 2 hours with one Shimmer3R, 4.5 hours with four. A Shimmer3 run is
the reconnect loop on each unit, plus, with `--attended`, the 75-minute log
once. The operator is needed only at its start and end, and each request is
spoken aloud as well as printed. It is answered by Enter in the run's console,
or by creating the answer file the request names, so someone away from that
console can answer it too (Test/hil/README.md, "Requests to the operator").

Smoke, fleet and release items are not yet on the required lists. They join once they have run
clean across a few candidates, so a flaky check never blocks a release on its
first day. The exceptions are `smoke.sd_inquiry_midlog` and
`smoke.sd_log_after_transfer`, on the Shimmer3R list from the start. Each is a
§7 regression case whose fault shipped in a release, so a candidate must not go
out without it. A failure blocks any item anyway
(§10.2, rule 3); being required also stops a candidate going out when no bench
ran it.

### 10.5 Triage of a failed run

`Test/hil/triage.py <run dir>` asks Claude to explain the items that did not
pass (`run_rc.py --triage` calls it after a failed run). A clean run is never
sent.

The model is given the report's failing items, the pytest failure text, the
commits since the previous public release in both repositories, the bench's
known-issues list and its bench facts. It may read the firmware source; it has
no shell, network or connectors, and a spending cap.

For each item it returns:
- a classification: firmware defect, known issue, bench artifact, harness
  defect, or unclear;
- the evidence and the source lines it read;
- suspect commits;
- the next experiment.

New defects come back as drafts, which are not filed. The result is
`triage.md`, attached to the candidate beside the report with `--upload`, as
`hil-triage-<bench>.md` so that two benches' triages do not overwrite each
other.

**Triage is advice, never a verdict.** The gate (§10.2) does not read it, and
a waiver is still a person's decision, recorded with an issue key.

The known-issues list and bench facts live with each bench (`[triage]` in
`rig.toml`), not in this repository.

---

## Still unverified / not found in code

- **Sleep-current figures (§5.10.1).** The acceptance limits are per board and
  live in the hardware documentation, not in this repository. The step is listed
  without a number deliberately.
- **Throughput acceptance figures (§5.5).** `SET_DATA_RATE_TEST` and the
  `SpeedTest/` scripts measure a rate, but the firmware defines no acceptance
  threshold, per module or per baud.
  - **What is now a gate:** each bench records the previous release's figures
    per unit in its `rig.toml`. The throughput items fail a candidate that falls
    more than the baseline's tolerance below them (§10.4).
  - **Shimmer3R:** classic figures now exist per IF820 module build (§5.5).
    They come from one unit, one host adapter and the transparent path.
  - **Shimmer3R BLE:** one module build has a figure (§5.5), from one unit and
    one host. A PC's Bluetooth stack can stick in a state that holds BLE at
    about 60% until Bluetooth is switched off and on (§5.5). What puts it
    there, and whether other hosts do the same, is not known. So is whether
    firmware or module builds differ over BLE at the full rate.
  - **What is still open:** for Shimmer3 radios, the figures are still a
    bench's, not a module's. A figure that belongs to the radio, independent
    of the bench, is not known, so the manual steps still say "compare with
    the previous release".
- **Which CYW20820 / EZ-Serial firmware versions are qualified (§5.1).** The
  Shimmer3 side names six RN4678 versions and three RN41/RN42 versions in code,
  so the matrix rows are exact. The Shimmer3R side has no equivalent version
  list in the firmware — `Extras/WsOtaUpgrade/` carries one EZ-Serial build
  (`v1.4.16.16`), but whether others are supported is not recorded here.
- **The maximum sampling rate per board and channel set (§5.5.4).** The ladder
  step asks where packets start dropping; no documented ceiling exists to check
  it against.
- **Consensys, the Java driver and the web SDK are not reachable from CI
  (§6.3).** `crosscheck_host_constants.py` checks the one host that lives in
  this repository. The others restate the same constants in other repositories,
  so §6.4 is a manual step and there is no automated equivalent. Whether a
  contract test could be shared across those repositories is an open question
  worth asking; it would be the largest single reduction in risk available to
  this document.
- **Which Consensys version is "the shipping version" at any time (§6.4).** The
  procedure says to test against it rather than a development build; the
  version itself is a release-management fact this repository does not record.
- **`SHIMMER4_SDK` (board code 58) is absent from the Python host reference's
  `SrBoardCodes`.** Reported by `crosscheck_host_constants.py` as a note rather
  than a failure, because the reference is a test tool and not a shipping host.
  Listed here so it is a known gap rather than an unexamined one.
- **Bluetooth range expectations (§5.5.2).** No documented pass criterion; the
  step checks graceful degradation and recovery, not a distance.
- **SD sync accuracy (§5.6).** [SHIMMER3_SD_SYNC.md](SHIMMER3_SD_SYNC.md)
  describes the mechanism and how to apply the offsets, but no accuracy budget
  is stated anywhere in the firmware or docs, so §5.6.1 asks only that the
  offsets be usable.
- ~~**Which on-device suites are run per release today.**~~ — resolved going
  forward: each release now carries its test reports as assets on the GitHub
  release (§10), which name the items covered, the bench and the operator.
  Releases made before the gate existed have no such record.
- **Which units a release was tested on.** A report has no field for them. A
  result's note can name them, and `hil_signoff.py` asks for that, but nothing
  requires it.
- **Shimmer3 factory self-test report format.** §4.1 lists what the Shimmer3
  report contains, from the test functions in shimmer3-firmware's
  `hal_FactoryTest.c`. Its line format is not documented here, as
  [SHIMMER3R_FACTORY_TEST_REPORT.md](SHIMMER3R_FACTORY_TEST_REPORT.md) does for
  the Shimmer3R, so the report is checked by eye.
