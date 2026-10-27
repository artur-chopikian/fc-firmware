# Shortcuts for the CMake build and the ST tools. `make help` lists them.

PRESET  ?= Debug
BUILD   := build/$(PRESET)
ELF     := $(BUILD)/fc-firmware.elf
BIN     := $(BUILD)/fc-firmware.bin
DFU     := port=usb1
# How long `make flash` waits for the board to show up in DFU mode
DFU_TIMEOUT ?= 120
# First USB serial port the board shows up as; override with `make monitor PORT=/dev/cu.usbmodemXXXX`
PORT    ?= $(firstword $(wildcard /dev/cu.usbmodem*))

.PHONY: help build flash wait-dfu dfu monitor telemetry rig rig-share clean restore-ardupilot test replay

help:
	@echo "make build              compile into $(ELF)"
	@echo "make flash              build, then wait for DFU mode and write it (hold BOOT while plugging in USB)"
	@echo "make wait-dfu           block until the board appears in DFU mode"
	@echo "make dfu                check that the board is in DFU mode"
	@echo "make monitor            open the board's USB serial port (quit: Ctrl-A, K, Y)"
	@echo "make telemetry          print only the telemetry lines, blackbox bytes dropped (quit: Ctrl-C)"
	@echo "make test               build and run the host-side tests in test/ (no board needed)"
	@echo "make replay             run Core/Src/attitude.c over a flight log, scored against ArduPilot"
	@echo "make rig                export the test gimbal's printable parts to hardware/rig/stl/"
	@echo "make rig-share          pack the STLs into zips for the printer, in hardware/rig/share/"
	@echo "make clean              delete build/"
	@echo "make restore-ardupilot  put the ArduPilot backup back on the board, over DFU"

# CMake configures once before the first build; after that `cmake --build` reconfigures by itself
$(BUILD)/build.ninja:
	cmake --preset $(PRESET)

build: $(BUILD)/build.ninja
	cmake --build --preset $(PRESET)

# Poll instead of failing outright, so `make flash` can be started before the board is plugged in.
# Detect by the absence of the "no device" line: a listing that fails for any other reason still
# contains neither that line nor the header, and the header check keeps it from reading as success.
wait-dfu:
	@echo "waiting for DFU mode (hold BOOT while plugging in USB), up to $(DFU_TIMEOUT)s..."
	@i=0; while [ $$i -lt $(DFU_TIMEOUT) ]; do \
	  out=$$(STM32_Programmer_CLI -l usb 2>/dev/null); \
	  case "$$out" in \
	    *"No STM32 device in DFU mode connected"*) ;; \
	    *"DFU Interface"*) echo "DFU device found after $${i}s"; exit 0 ;; \
	  esac; \
	  i=$$((i+1)); sleep 1; \
	done; \
	echo "no DFU device after $(DFU_TIMEOUT)s"; exit 1

flash: build wait-dfu
	STM32_Programmer_CLI -c $(DFU) -w $(BIN) 0x08000000 -v

dfu:
	STM32_Programmer_CLI -l usb

monitor:
	@test -n "$(PORT)" || { echo "no /dev/cu.usbmodem* port - is the board plugged in and running?"; exit 1; }
	screen $(PORT)

# Host-side tests: test/test_X.c is built with the Mac's own compiler against Core/Src/X.c, so
# only modules with no HAL dependency can be tested. -Wdouble-promotion flags double math that
# would slip into float code; the sanitizers catch out-of-bounds and undefined behaviour.
HOST_CC     ?= cc
HOST_BUILD  := build/host
HOST_CFLAGS := -std=c11 -g -O1 -Wall -Wextra -Werror -Wdouble-promotion -Wfloat-conversion \
               -fsanitize=address,undefined -fno-omit-frame-pointer -ICore/Inc -Itest
TESTS       := $(patsubst test/test_%.c,$(HOST_BUILD)/test_%,$(wildcard test/test_*.c))

$(HOST_BUILD)/test_%: test/test_%.c Core/Src/%.c Core/Inc/%.h test/test.h
	@mkdir -p $(HOST_BUILD)
	$(HOST_CC) $(HOST_CFLAGS) $< Core/Src/$*.c -lm -o $@

test: $(TESTS)
	@test -n "$(TESTS)" || { echo "no test/test_*.c yet"; exit 1; }
	@for t in $(TESTS); do echo "== $$t"; $$t || exit 1; done

# The log replay feeds attitude.c the gyro and accel of a real flight. By default log_12's
# hover, cut before 136 s: after that it is disarmed and turned over by hand.
LOG  ?= backup/logs/log_12_UnknownDate.bin
ARGS ?= --to 136

$(HOST_BUILD)/replay_attitude: test/replay_attitude.c Core/Src/attitude.c Core/Inc/attitude.h
	@mkdir -p $(HOST_BUILD)
	$(HOST_CC) $(HOST_CFLAGS) $< Core/Src/attitude.c -lm -o $@

replay: $(HOST_BUILD)/replay_attitude
	python3 tools/attitude_replay.py $(LOG) --bin $< $(ARGS)

# While armed the port also carries the binary blackbox, which `screen` shows as garbage
telemetry:
	@python3 tools/telemetry.py $(PORT)

# The test gimbal: one STL per printable part, from the parametric hardware/rig/rig.scad
RIG_PARTS := outer_ring_pivot outer_ring_top outer_ring_bottom mid_ring_pin mid_ring_bearing \
             holder base yaw_cap outer_splice mid_splice collar_roll collar_roll_short collar_roll_long \
             collar_pitch collar_pitch_short collar_pitch_long shim yaw_spacer spacer_5 spacer_2 spacer_1 \
             fit_test fit_623 pivot_test

rig:
	@mkdir -p hardware/rig/stl
	@for p in $(RIG_PARTS); do \
	  echo "  $$p"; \
	  openscad -q --export-format binstl -D "part=\"$$p\"" -o hardware/rig/stl/$$p.stl hardware/rig/rig.scad || exit 1; \
	done


# Zips to send to whoever prints: the current fit test alone, and the whole set for a look. Run after `make rig`
RIG_SHARE = hardware/rig/share
rig-share:
	@rm -rf $(RIG_SHARE)/tmp $(RIG_SHARE)/*.zip
	@mkdir -p $(RIG_SHARE)/tmp/gimbal-fit-623 $(RIG_SHARE)/tmp/gimbal-pivot-test $(RIG_SHARE)/tmp/gimbal-preview/stl
	@cp hardware/rig/stl/fit_623.stl $(RIG_SHARE)/tmp/gimbal-fit-623/
	@cp $(RIG_SHARE)/fit-test.txt $(RIG_SHARE)/tmp/gimbal-fit-623/README.txt
	@cd hardware/rig/stl && cp pivot_test.stl shim.stl collar_pitch.stl collar_pitch_short.stl collar_pitch_long.stl ../share/tmp/gimbal-pivot-test/
	@cp $(RIG_SHARE)/pivot-test.txt $(RIG_SHARE)/tmp/gimbal-pivot-test/README.txt
	@cp $(RIG_SHARE)/pivot-section.png $(RIG_SHARE)/tmp/gimbal-pivot-test/
	@cp hardware/rig/stl/*.stl $(RIG_SHARE)/tmp/gimbal-preview/stl/
	@cp $(RIG_SHARE)/assembly.png $(RIG_SHARE)/print_all.png $(RIG_SHARE)/tmp/gimbal-preview/
	@cp $(RIG_SHARE)/preview.txt "$(RIG_SHARE)/tmp/gimbal-preview/ПРОЧИТАЙ.txt"
	@cd $(RIG_SHARE)/tmp && zip -qrX ../gimbal-fit-623.zip gimbal-fit-623 && zip -qrX ../gimbal-pivot-test.zip gimbal-pivot-test && zip -qrX ../gimbal-preview.zip gimbal-preview
	@rm -rf $(RIG_SHARE)/tmp
	@ls -l $(RIG_SHARE)/*.zip

clean:
	rm -rf build

# The DFU dump holds the only copy of the bootloader that was installed, so restore from it, not the hex
restore-ardupilot:
	STM32_Programmer_CLI -c $(DFU) -w backup/dfu/flash-2026-09-25.bin 0x08000000 -v
