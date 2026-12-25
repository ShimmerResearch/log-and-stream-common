# Host test suite for log-and-stream-common.
#
#   make            build and run everything
#   make build      build only
#   make clean      remove the build directory
#   make test_rtc   build and run one suite
#
# CI runs this same Makefile (.github/workflows/host-tests.yml), so a suite that
# passes locally passes there, and adding a suite here adds it to CI. Nothing
# needs a cross-compiler, a HAL or a device: every module below is reachable on
# a PC either directly or through the stub platform in stubs/ - see
# stubs/README.md for what that is and how to extend it.
#
# TWO PLATFORMS, ONE LIBRARY. This repository is a submodule of both
# shimmer3-firmware (MSP430) and shimmer3r-firmware (STM32U5), and every change
# here ships to both. Suites listed in DUAL_PLATFORM_SUITES are therefore built
# and run TWICE, once with -DSHIMMER3 and once with -DSHIMMER3R, because the
# code under them differs between the two - LED colour widths, which revision
# gates exist, which helpers are compiled in at all. That doubling is the point:
# it is the cheapest check there is that a change has not broken the platform
# you were not looking at.
#
# WHAT IT CANNOT CHECK. The host compiler has a 32-bit int; the MSP430's is 16.
# An expression that overflows on Shimmer3 is silently fine here. Only the Code
# Composer build catches that class of fault, which is why it is a release gate
# in docs/SHIMMER3_TEST_PROCEDURE.md and not something CI stands in for.

CC      ?= gcc
PYTHON  ?= python3

# ENCODINGS ARE NAMED, NEVER INHERITED. Every file the Python checks read is
# UTF-8 and every read says so, because the locale's default is UTF-8 on Linux
# but usually cp1252 on Windows, which cannot decode the protocol document. A
# read that leaves the encoding out therefore passes CI and crashes on a
# Windows desk before checking anything. These two make it fail everywhere:
# Python raises EncodingWarning for an open() or read_text() that falls back to
# the locale, and from 3.11 for subprocess output that does. Exported, so every
# script run from here is covered, including the next one added. Python 3.9
# and older skip the check and print one line saying so.
export PYTHONWARNDEFAULTENCODING := 1
export PYTHONWARNINGS := error::EncodingWarning

REPO    := ../..
BUILD   := out

# -Werror on purpose: these are small, self-contained translation units, so a
# new warning here is a real finding rather than noise from a vendor header.
# -fno-common makes a header that defines storage instead of declaring it fail
# to link, as it would in a program-level firmware build. It is the default
# from GCC 10 and Clang 11; it is spelled out so an older compiler agrees.
CFLAGS  := -std=c11 -O2 -Wall -Wextra -Werror -fno-common -DSHIMMER_HOST_TEST

# stubs/ first, so its log_and_stream_includes.h shadows the repository's own
# aggregate. Nothing else in stubs/ shadows anything - see stubs/README.md.
# The two Shimmer_Driver paths mirror how the firmware builds resolve vendor
# headers, including Boards/'s "../BMPX80/bmpX80.h".
INCLUDES := -I . \
            -I stubs \
            -I stubs/Shimmer_Driver \
            -I stubs/Shimmer_Driver/5xx_HAL \
            -I $(REPO)

# Suites that need no stub platform at all - the modules under them include
# nothing but the C library.
STANDALONE_SUITES := test_swcrc test_packet_ring test_util test_sd_pressure_id \
                     test_leds_phase test_sd_card_id test_autostop test_cat24c16 \
                     test_event_record test_button_gesture test_button_log_mode \
                     test_audio_mode test_audio_file test_audio_level \
                     test_bt_stale_str test_exg_regs \
                     test_fwu_opt1_ab test_fwu_session_opt1_ab \
                     test_fwu_opt2_copy test_fwu_session_opt2_copy \
                     test_fwu_model_opt1_ab test_fwu_model_opt2_copy

# Suites built once per SD write-buffer count. That count is a compile-time
# constant because the buffers are a fixed array, so covering more than one
# means building more than once. 4 is what Shimmer3 ships; 1 is what
# Shimmer3 shipped before, and that build asserts the record loss it caused, so
# the count cannot be quietly reduced again; 2 sits between them and catches an
# off-by-one that 1 and 4 would both hide. 32 is what Shimmer3R ships since
# DEV-1098, Shimmer3 staying at 4.
SD_WRBUF_SUITES := test_sd_write_buf
SD_WRBUF_COUNTS := 1 2 4 32

# Suites built once, against the stub platform, as Shimmer3R. test_sd_data_file
# is Shimmer3R-only by nature: the writer's batching, alignment offset, split
# guard and short-write recovery exist only there. test_events drives the event
# file through a fake FatFs, whose types the stubs give as Shimmer3R's.
# test_sd_file_transfer is Shimmer3R-only too: the module is a stub elsewhere.
SINGLE_PLATFORM_SUITES := test_crc test_sd_data_file test_events \
                          test_sd_file_transfer

# Suites built twice, once per platform. See the note above.
DUAL_PLATFORM_SUITES := test_rtc test_battery test_boards test_bt_reply \
                        test_calibration test_platform_seam test_dock_args \
                        test_leds test_sd_cfg_file test_channel_rules \
                        test_sd_power

PLATFORMS := SHIMMER3 SHIMMER3R

# Per-suite sources. The stub platform (host_stubs.c) is added automatically to
# everything except the standalone suites.
SRC_test_swcrc       := test_swcrc.c $(REPO)/CRC/shimmer_swCrc.c
SRC_test_packet_ring := test_packet_ring.c $(REPO)/Sensing/shimmer_packet_ring.c
SRC_test_util        := test_util.c $(REPO)/Util/shimmer_util.c
# DEV-1178: both DEV-699 boot-stage layouts, each built with its FWU_LAYOUT
# (test_fwu_model is DEV-699's fault simulator: every fault at every step)
SRC_test_fwu_opt1_ab := test_fwu_opt1_ab.c $(REPO)/FwUpdate/option1_ab/shimmer_fwu_image.c \
                        $(REPO)/FwUpdate/option1_ab/shimmer_fwu_records.c \
                        $(REPO)/FwUpdate/option1_ab/shimmer_fwu_boot.c
SRC_test_fwu_model_opt1_ab := test_fwu_model_opt1_ab.c \
                        $(REPO)/FwUpdate/option1_ab/shimmer_fwu_image.c \
                        $(REPO)/FwUpdate/option1_ab/shimmer_fwu_records.c \
                        $(REPO)/FwUpdate/option1_ab/shimmer_fwu_boot.c \
                        $(REPO)/FwUpdate/option1_ab/shimmer_fwu_session.c
SRC_test_fwu_session_opt1_ab := test_fwu_session_opt1_ab.c \
                        $(REPO)/FwUpdate/option1_ab/shimmer_fwu_image.c \
                        $(REPO)/FwUpdate/option1_ab/shimmer_fwu_records.c \
                        $(REPO)/FwUpdate/option1_ab/shimmer_fwu_boot.c \
                        $(REPO)/FwUpdate/option1_ab/shimmer_fwu_session.c
SRC_test_fwu_opt2_copy := test_fwu_opt2_copy.c $(REPO)/FwUpdate/option2_copy/shimmer_fwu_image.c \
                        $(REPO)/FwUpdate/option2_copy/shimmer_fwu_records.c \
                        $(REPO)/FwUpdate/option2_copy/shimmer_fwu_boot.c
SRC_test_fwu_model_opt2_copy := test_fwu_model_opt2_copy.c \
                        $(REPO)/FwUpdate/option2_copy/shimmer_fwu_image.c \
                        $(REPO)/FwUpdate/option2_copy/shimmer_fwu_records.c \
                        $(REPO)/FwUpdate/option2_copy/shimmer_fwu_boot.c \
                        $(REPO)/FwUpdate/option2_copy/shimmer_fwu_session.c
SRC_test_fwu_session_opt2_copy := test_fwu_session_opt2_copy.c \
                        $(REPO)/FwUpdate/option2_copy/shimmer_fwu_image.c \
                        $(REPO)/FwUpdate/option2_copy/shimmer_fwu_records.c \
                        $(REPO)/FwUpdate/option2_copy/shimmer_fwu_boot.c \
                        $(REPO)/FwUpdate/option2_copy/shimmer_fwu_session.c
SRC_test_sd_pressure_id := test_sd_pressure_id.c \
                        $(REPO)/SDCard/shimmer_sd_pressure_id.c
SRC_test_sd_card_id  := test_sd_card_id.c $(REPO)/SDCard/shimmer_sd_card_id.c
SRC_test_cat24c16    := test_cat24c16.c $(REPO)/EEPROM/cat24c16.c
SRC_test_sd_write_buf := test_sd_write_buf.c \
                        $(REPO)/SDCard/shimmer_sd_write_buf.c
SRC_test_leds_phase  := test_leds_phase.c $(REPO)/LEDs/shimmer_leds_phase.c
SRC_test_bt_stale_str := test_bt_stale_str.c
SRC_test_event_record := test_event_record.c $(REPO)/Events/shimmer_event_record.c \
                        $(REPO)/CRC/shimmer_swCrc.c
SRC_test_button_gesture := test_button_gesture.c \
                        $(REPO)/Button/shimmer_button_gesture.c
SRC_test_events      := test_events.c $(REPO)/Events/shimmer_events.c \
                        $(REPO)/Events/shimmer_event_record.c \
                        $(REPO)/Button/shimmer_button.c \
                        $(REPO)/Button/shimmer_button_gesture.c \
                        $(REPO)/Configuration/shimmer_button_log_mode.c
SRC_test_button_log_mode := test_button_log_mode.c \
                        $(REPO)/Configuration/shimmer_button_log_mode.c
SRC_test_leds        := test_leds.c $(REPO)/LEDs/shimmer_leds.c \
                        $(REPO)/LEDs/shimmer_leds_phase.c \
                        $(REPO)/Configuration/shimmer_button_log_mode.c
# test_leds links the real LEDs/shimmer_leds.c, so host_stubs.c must leave out
# its own ShimLeds_* stand-ins. Per-suite defines go in DEFS_<suite>.
DEFS_test_leds       := -DHOST_TEST_LINKS_LEDS
# DEV-1178: the USB firmware-update arguments are built only with a layout;
# they are the same for both, so either layout will do here
DEFS_test_dock_args  := -DFWU_LAYOUT=1
SRC_test_autostop    := test_autostop.c $(REPO)/Sensing/shimmer_autostop.c
SRC_test_exg_regs   := test_exg_regs.c
SRC_test_audio_mode := test_audio_mode.c \
                        $(REPO)/Configuration/shimmer_audio_mode.c
SRC_test_audio_file := test_audio_file.c \
                        $(REPO)/Audio/shimmer_audio_file.c
SRC_test_audio_level := test_audio_level.c \
                        $(REPO)/Audio/shimmer_audio_level.c
# Libraries a suite links, after its sources: the level's log10f and its
# reference's double maths
LIBS_test_audio_level := -lm
SRC_test_sd_file_transfer := test_sd_file_transfer.c \
                        $(REPO)/Comms/shimmer_sd_file_transfer.c \
                        $(REPO)/SDCard/shimmer_sd_power.c
# The module takes the BT reply and transmit declarations from the firmware's
# aggregate header, which the stub aggregate does not carry, so this suite
# includes those two real headers ahead of each file.
DEFS_test_sd_file_transfer := -include $(REPO)/Comms/shimmer_bt_reply.h \
                        -include $(REPO)/Comms/shimmer_bt_uart.h
SRC_test_sd_data_file := test_sd_data_file.c \
                        $(REPO)/SDCard/shimmer_sd_data_file.c \
                        $(REPO)/SDCard/shimmer_sd_power.c \
                        $(REPO)/SDCard/shimmer_sd_write_buf.c \
                        $(REPO)/Sensing/shimmer_packet_ring.c \
                        $(REPO)/Util/shimmer_util.c
SRC_test_crc         := test_crc.c $(REPO)/CRC/shimmer_crc.c \
                        $(REPO)/CRC/shimmer_swCrc.c $(REPO)/Platform/platform_api.c
SRC_test_rtc         := test_rtc.c $(REPO)/RTC/shimmer_rtc.c
SRC_test_battery     := test_battery.c $(REPO)/Battery/shimmer_battery.c
SRC_test_boards      := test_boards.c $(REPO)/Boards/shimmer_boards.c
SRC_test_bt_reply    := test_bt_reply.c $(REPO)/Comms/shimmer_bt_reply.c
SRC_test_dock_args   := test_dock_args.c $(REPO)/Comms/shimmer_dock_args.c
SRC_test_channel_rules := test_channel_rules.c \
                        $(REPO)/Configuration/shimmer_channel_rules.c
SRC_test_sd_power    := test_sd_power.c $(REPO)/SDCard/shimmer_sd_power.c
# The real button-log-mode, audio-mode and util modules (host-clean, each with
# its own suite); the configuration and SD-sync helpers are stand-ins in the
# test file.
SRC_test_sd_cfg_file := test_sd_cfg_file.c $(REPO)/SDCard/shimmer_sd_cfg_file.c \
                        $(REPO)/SDCard/shimmer_sd_power.c \
                        $(REPO)/Configuration/shimmer_button_log_mode.c \
                        $(REPO)/Configuration/shimmer_audio_mode.c \
                        $(REPO)/Util/shimmer_util.c
# parse() rounds the sample period: roundf is in libm on Linux (CI), in the C
# runtime on MinGW
LIBS_test_sd_cfg_file := -lm
SRC_test_calibration := test_calibration.c \
                        $(REPO)/Calibration/shimmer_calibration.c \
                        $(REPO)/SDCard/shimmer_sd_power.c \
                        $(REPO)/Boards/shimmer_boards.c \
                        $(REPO)/Util/shimmer_util.c
# The library's weak defaults come FIRST, ahead of the test file and of
# host_stubs.c (which the rule appends). That is the link order in which a weak
# override loses to the default - see test_platform_seam.c.
SRC_test_platform_seam := $(REPO)/Platform/platform_api.c \
                        $(REPO)/Boards/shimmer_boards.c \
                        $(REPO)/CRC/shimmer_swCrc.c test_platform_seam.c

# test_swcrc and test_packet_ring predate the stub platform and use their own
# include paths, so they are built with a narrower -I set.
INC_test_swcrc       := -I $(REPO)/CRC
INC_test_packet_ring := -I $(REPO)
INC_test_util        := -I . -I $(REPO)
INC_test_bt_stale_str := -I . -I $(REPO)
INC_test_sd_write_buf := -I . -I $(REPO)
INC_test_sd_pressure_id := -I . -I $(REPO)
INC_test_sd_card_id  := -I . -I $(REPO)
INC_test_leds_phase  := -I . -I $(REPO)
INC_test_event_record := -I . -I $(REPO)
INC_test_button_gesture := -I . -I $(REPO)
INC_test_button_log_mode := -I . -I $(REPO)
INC_test_autostop    := -I . -I $(REPO)
INC_test_audio_mode := -I . -I $(REPO)
INC_test_exg_regs   := -I . -I $(REPO)
INC_test_audio_file := -I . -I $(REPO)
INC_test_audio_level := -I . -I $(REPO)
INC_test_cat24c16    := -I . -I $(REPO)
INC_test_fwu_opt1_ab := -I . -I $(REPO) -DFWU_LAYOUT=1
INC_test_fwu_session_opt1_ab := -I . -I $(REPO) -DFWU_LAYOUT=1
INC_test_fwu_model_opt1_ab := -I . -I $(REPO) -DFWU_LAYOUT=1
INC_test_fwu_opt2_copy := -I . -I $(REPO) -DFWU_LAYOUT=2
INC_test_fwu_session_opt2_copy := -I . -I $(REPO) -DFWU_LAYOUT=2
INC_test_fwu_model_opt2_copy := -I . -I $(REPO) -DFWU_LAYOUT=2

ALL_SUITES := $(STANDALONE_SUITES) $(SINGLE_PLATFORM_SUITES) \
              $(DUAL_PLATFORM_SUITES) $(SD_WRBUF_SUITES)

.PHONY: all build test clean help platform-check host-constants timestamp-unwrap \
        hil-gate weak-decls $(ALL_SUITES)

all: test

help:
	@echo "make            build and run every suite"
	@echo "make build      build only"
	@echo "make test       run the suites and the Python cross-checks"
	@echo "make clean      remove $(BUILD)/"
	@echo "make platform-check   compile every host-clean module for BOTH MCUs"
	@echo "make host-constants   check the Python host reference against the firmware"
	@echo "make timestamp-unwrap check the shared unwrap vectors against their reference"
	@echo "make hil-gate         test the release gate, report and bench rig rules"
	@echo "make weak-decls       check that no header declares a function weak"
	@echo ""
	@echo "Suites: $(ALL_SUITES)"
	@echo "Run one with e.g. 'make test_rtc'."

$(BUILD):
	@mkdir -p $(BUILD)

# --- build rules ------------------------------------------------------------

define STANDALONE_RULE
$(BUILD)/$(1): $$(SRC_$(1)) | $(BUILD)
	$$(CC) $$(CFLAGS) $$(INC_$(1)) $$(SRC_$(1)) $$(LIBS_$(1)) -o $$@
endef
$(foreach s,$(STANDALONE_SUITES),$(eval $(call STANDALONE_RULE,$(s))))

define SINGLE_RULE
$(BUILD)/$(1): $$(SRC_$(1)) host_stubs.c | $(BUILD)
	$$(CC) $$(CFLAGS) -DSHIMMER3R $$(DEFS_$(1)) $$(INCLUDES) $$(SRC_$(1)) host_stubs.c -o $$@
endef
$(foreach s,$(SINGLE_PLATFORM_SUITES),$(eval $(call SINGLE_RULE,$(s))))

define DUAL_RULE
$(BUILD)/$(1).$(2): $$(SRC_$(1)) host_stubs.c | $(BUILD)
	$$(CC) $$(CFLAGS) -D$(2) $$(DEFS_$(1)) $$(INCLUDES) $$(SRC_$(1)) host_stubs.c $$(LIBS_$(1)) -o $$@
endef
$(foreach s,$(DUAL_PLATFORM_SUITES),\
  $(foreach p,$(PLATFORMS),$(eval $(call DUAL_RULE,$(s),$(p)))))

# Same shape as DUAL_RULE, keyed on the buffer count instead of the platform.
define SD_WRBUF_RULE
$(BUILD)/$(1).n$(2): $$(SRC_$(1)) | $(BUILD)
	$$(CC) $$(CFLAGS) -DNUM_SDWRBUF=$(2) $$(INC_$(1)) $$(SRC_$(1)) -o $$@
endef
$(foreach s,$(SD_WRBUF_SUITES),\
  $(foreach n,$(SD_WRBUF_COUNTS),$(eval $(call SD_WRBUF_RULE,$(s),$(n)))))

# The packet ring is 8 slots on Shimmer3 and 1024 on Shimmer3R, set by the
# platform define, so its suite also runs at the Shimmer3R depth: that is the
# only build that exercises the 16-bit indices and the large-ring reset, count
# and drain.
RING_DEPTH_SUITES := test_packet_ring
define RING_DEPTH_RULE
$(BUILD)/$(1).SHIMMER3R: $$(SRC_$(1)) | $(BUILD)
	$$(CC) $$(CFLAGS) -DSHIMMER3R $$(INC_$(1)) $$(SRC_$(1)) -o $$@
endef
$(foreach s,$(RING_DEPTH_SUITES),$(eval $(call RING_DEPTH_RULE,$(s))))

BINARIES := $(foreach s,$(STANDALONE_SUITES) $(SINGLE_PLATFORM_SUITES),$(BUILD)/$(s)) \
            $(foreach s,$(RING_DEPTH_SUITES),$(BUILD)/$(s).SHIMMER3R) \
            $(foreach s,$(DUAL_PLATFORM_SUITES),\
              $(foreach p,$(PLATFORMS),$(BUILD)/$(s).$(p))) \
            $(foreach s,$(SD_WRBUF_SUITES),\
              $(foreach n,$(SD_WRBUF_COUNTS),$(BUILD)/$(s).n$(n)))

build: $(BINARIES)

# --- running ----------------------------------------------------------------

# Every binary is run, then the Python cross-checks. The shell loop keeps going
# after a failure and reports the tally at the end: one firmware change usually
# breaks several suites, and which ones is the useful signal.
test: build
	@echo "=============================================================="
	@echo " log-and-stream-common host tests"
	@echo "=============================================================="
	@failed=""; \
	for bin in $(BINARIES); do \
	  echo ""; \
	  echo "--------------------------------------------------------------"; \
	  echo " $$bin"; \
	  echo "--------------------------------------------------------------"; \
	  if ! $$bin; then failed="$$failed $$bin"; fi; \
	done; \
	echo ""; \
	echo "--------------------------------------------------------------"; \
	echo " cross-checks against independent references"; \
	echo "--------------------------------------------------------------"; \
	if ! $(PYTHON) crosscheck_swcrc.py $(BUILD)/test_swcrc; then \
	  failed="$$failed crosscheck_swcrc.py"; fi; \
	if ! $(PYTHON) crosscheck_rtc.py $(BUILD)/test_rtc.SHIMMER3R; then \
	  failed="$$failed crosscheck_rtc.py"; fi; \
	if ! $(PYTHON) crosscheck_board_revisions.py $(BUILD)/test_boards.SHIMMER3R; then \
	  failed="$$failed crosscheck_board_revisions.py"; fi; \
	if ! $(PYTHON) crosscheck_host_constants.py; then \
	  failed="$$failed crosscheck_host_constants.py"; fi; \
	if ! $(PYTHON) crosscheck_timestamp_unwrap.py \
	     --check $(REPO)/Test/conformance/timestamp_unwrap.json; then \
	  failed="$$failed crosscheck_timestamp_unwrap.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_gate.py; then \
	  failed="$$failed test_hil_gate.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_report.py; then \
	  failed="$$failed test_hil_report.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_timing.py; then \
	  failed="$$failed test_hil_timing.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_framing.py; then \
	  failed="$$failed test_hil_framing.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_midstream.py; then \
	  failed="$$failed test_hil_midstream.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_signals.py; then \
	  failed="$$failed test_hil_signals.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_audio.py; then \
	  failed="$$failed test_hil_audio.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_usb_throughput.py; then \
	  failed="$$failed test_hil_usb_throughput.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_dock.py; then \
	  failed="$$failed test_hil_dock.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_events.py; then \
	  failed="$$failed test_hil_events.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_shared_log.py; then \
	  failed="$$failed test_hil_shared_log.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_s3_long_log.py; then \
	  failed="$$failed test_hil_s3_long_log.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_s3_slots.py; then \
	  failed="$$failed test_hil_s3_slots.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_s3r_uart_bsl.py; then \
	  failed="$$failed test_hil_s3r_uart_bsl.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_rig_offline.py; then \
	  failed="$$failed test_rig_offline.py"; fi; \
	if ! $(PYTHON) $(REPO)/Test/hil/test_hil_bench_lock.py; then \
	  failed="$$failed test_hil_bench_lock.py"; fi; \
	if ! $(PYTHON) check_weak_decls.py; then \
	  failed="$$failed check_weak_decls.py"; fi; \
	echo ""; \
	echo "=============================================================="; \
	if [ -n "$$failed" ]; then \
	  echo " FAILED:$$failed"; \
	  echo "=============================================================="; \
	  exit 1; \
	fi; \
	echo " all host tests passed"; \
	echo "=============================================================="

# 'make test_rtc' runs both platform builds of that suite; 'make test_util' the
# single one. Handy while iterating on one module.
$(filter-out $(RING_DEPTH_SUITES),$(STANDALONE_SUITES)) $(SINGLE_PLATFORM_SUITES): %: $(BUILD)/%
	@$(BUILD)/$@

# 'make test_packet_ring' runs it at both ring depths, as 'make test' does.
$(RING_DEPTH_SUITES): %: $(BUILD)/% $(BUILD)/%.SHIMMER3R
	@$(BUILD)/$@ && $(BUILD)/$@.SHIMMER3R

$(DUAL_PLATFORM_SUITES): %: $(foreach p,$(PLATFORMS),$(BUILD)/%.$(p))
	@for p in $(PLATFORMS); do $(BUILD)/$@.$$p || exit 1; done

$(SD_WRBUF_SUITES): %: $(foreach n,$(SD_WRBUF_COUNTS),$(BUILD)/%.n$(n))
	@for n in $(SD_WRBUF_COUNTS); do $(BUILD)/$@.n$$n || exit 1; done

# --- cross-platform compile check -------------------------------------------
#
# Every module below is compiled twice, once per platform, and only compiled -
# nothing is run. It exists because of the one thing AGENTS.md calls the most
# important to hold in mind here: this library ships to an MSP430 and an STM32
# at once, and "nothing in this repo will tell you at edit time" when a change
# has broken the other one. Neither vendor IDE is available in CI, and a
# developer normally has only one of them installed.
#
# It cannot replace either real build - it does not see the vendor headers, the
# linker scripts or the word sizes - but it catches the cheap and common half:
# a symbol used outside the #if that defines it, an #ifdef arm that stopped
# compiling, a header that only resolves on one platform. Those are most of what
# actually breaks, and they break in a pull request rather than in a release
# build hours later.
#
# ADDING TO THE LIST is the goal, not the exception. A module qualifies as soon
# as it compiles for both without a new stub; the ones missing today
# (Comms/, SDCard/, SDSync/, Sensing/shimmer_sensing.c, Configuration/,
# TaskList/, GSR/, EEPROM/shimmer_eeprom.c) each need one or two more headers
# under stubs/Shimmer_Driver - FileX, RN4X, ADXL371, gpio.h - or, for
# shimmer_eeprom.c, the BAUD_* enum out of Comms/shimmer_bt_uart.h. Each one added
# brings its subsystem within reach of a host test as well.
DUAL_COMPILE_MODULES := \
  Battery/shimmer_battery.c \
  Boards/shimmer_boards.c \
  Button/shimmer_button.c \
  Button/shimmer_button_gesture.c \
  CRC/shimmer_crc.c \
  CRC/shimmer_swCrc.c \
  Calibration/shimmer_calibration.c \
  Comms/shimmer_bt_reply.c \
  Events/shimmer_event_record.c \
  Configuration/shimmer_button_log_mode.c \
  Configuration/shimmer_audio_mode.c \
  Configuration/shimmer_channel_rules.c \
  Audio/shimmer_audio_file.c \
  Audio/shimmer_audio_level.c \
  Comms/shimmer_dock_args.c \
  EEPROM/cat24c16.c \
  LEDs/shimmer_leds.c \
  LEDs/shimmer_leds_phase.c \
  Platform/platform_api.c \
  RTC/shimmer_rtc.c \
  SDCard/shimmer_sd_card_id.c \
  SDCard/shimmer_sd_cfg_file.c \
  SDCard/shimmer_sd_power.c \
  SDCard/shimmer_sd_pressure_id.c \
  SDCard/shimmer_sd_write_buf.c \
  Sensing/shimmer_autostop.c \
  Sensing/shimmer_packet_ring.c \
  Util/shimmer_util.c

platform-check: | $(BUILD)
	@fail=0; \
	for p in $(PLATFORMS); do \
	  for m in $(DUAL_COMPILE_MODULES); do \
	    if $(CC) $(CFLAGS) -D$$p $(INCLUDES) -c $(REPO)/$$m -o $(BUILD)/pc.o \
	         2>$(BUILD)/pc.err; then \
	      printf '  ok    -D%-10s %s\n' "$$p" "$$m"; \
	    else \
	      printf '  FAIL  -D%-10s %s\n' "$$p" "$$m"; \
	      sed 's/^/          /' $(BUILD)/pc.err; \
	      fail=1; \
	    fi; \
	  done; \
	done; \
	rm -f $(BUILD)/pc.o $(BUILD)/pc.err; \
	if [ $$fail -ne 0 ]; then \
	  echo ""; \
	  echo "A module no longer compiles for one of the two MCUs."; \
	  exit 1; \
	fi; \
	echo ""; \
	echo "every listed module compiles for both Shimmer3 and Shimmer3R"

# Compares the firmware headers, the protocol document and the in-repo Python
# host reference. Needs no compiler and no binary, so it is the one check here
# that runs from a bare checkout.
host-constants:
	@$(PYTHON) crosscheck_host_constants.py

# The other odd one out: no compiler, no binary. Recomputes every expectation
# in the shared conformance vectors from the reference implementation beside
# it, so the rule in docs/, the vectors, and the four host APIs that run them
# cannot drift apart at the source.
timestamp-unwrap:
	@$(PYTHON) crosscheck_timestamp_unwrap.py \
	  --check $(REPO)/Test/conformance/timestamp_unwrap.json

# The release gate (Test/hil/hil_gate.py) decides whether a release candidate
# may be made public. No compiler, no binary - its tests run from a bare
# checkout, and they run here so a change to the gate rules is tested in CI
# like everything else it guards.
hil-gate:
	@$(PYTHON) $(REPO)/Test/hil/test_hil_gate.py
	@$(PYTHON) $(REPO)/Test/hil/test_hil_report.py
	@$(PYTHON) $(REPO)/Test/hil/test_hil_timing.py
	@$(PYTHON) $(REPO)/Test/hil/test_hil_framing.py
	@$(PYTHON) $(REPO)/Test/hil/test_hil_midstream.py
	@$(PYTHON) $(REPO)/Test/hil/test_hil_signals.py
	@$(PYTHON) $(REPO)/Test/hil/test_hil_audio.py
	@$(PYTHON) $(REPO)/Test/hil/test_hil_usb_throughput.py
	@$(PYTHON) $(REPO)/Test/hil/test_hil_dock.py
	@$(PYTHON) $(REPO)/Test/hil/test_hil_events.py
	@$(PYTHON) $(REPO)/Test/hil/test_rig_offline.py

# No compiler, no binary: every header in the repository, read as text. The
# link-time half of the same rule is test_platform_seam.
weak-decls:
	@$(PYTHON) check_weak_decls.py

clean:
	rm -rf $(BUILD)
