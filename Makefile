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

.PHONY: help build flash wait-dfu dfu monitor telemetry rig rig-share single single-share clean restore-ardupilot test replay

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
	@echo "make rig-share          pack the STLs into one zip for the printer, in hardware/rig/share/"
	@echo "make single             export the single-axis stand STLs and picture (hardware/single-rig)"
	@echo "make single-share       pack hardware/single-rig/share/single-print.zip, after make single"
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


# The zip for whoever prints: every part once, named with how many to print, split by infill. Run after `make rig`
RIG_SHARE = hardware/rig/share
RIG_PLAIN = 2:outer_ring_pivot 1:outer_ring_top 1:outer_ring_bottom 2:mid_ring_pin 2:mid_ring_bearing 1:holder \
            1:base 1:yaw_cap 8:outer_splice 8:mid_splice 4:spacer_5 3:spacer_2 2:spacer_1
RIG_SOLID = 2:collar_roll 2:collar_roll_short 2:collar_roll_long 2:collar_pitch 2:collar_pitch_short \
            2:collar_pitch_long 6:shim 2:yaw_spacer
rig-share:
	@rm -rf $(RIG_SHARE)/tmp $(RIG_SHARE)/*.zip
	@d=$(RIG_SHARE)/tmp/gimbal-print; mkdir -p $$d/1_zvychaine $$d/2_sutsilne; \
	for e in $(RIG_PLAIN); do cp hardware/rig/stl/$${e#*:}.stl $$d/1_zvychaine/$${e%%:*}x_$${e#*:}.stl || exit 1; done; \
	for e in $(RIG_SOLID); do cp hardware/rig/stl/$${e#*:}.stl $$d/2_sutsilne/$${e%%:*}x_$${e#*:}.stl || exit 1; done; \
	cp $(RIG_SHARE)/assembly.png $(RIG_SHARE)/print_all.png $$d/ && cp $(RIG_SHARE)/print.txt $$d/README.txt
	@cd $(RIG_SHARE)/tmp && zip -qrX ../gimbal-print.zip gimbal-print
	@rm -rf $(RIG_SHARE)/tmp
	@ls -l $(RIG_SHARE)/*.zip

# The single-axis stand: its own project in hardware/single-rig, the gimbal's proven pivot
SINGLE = hardware/single-rig
SINGLE_PLAIN = 1:single_tower 1:single_tower_mirror 1:single_holder 4:spacer_5 3:spacer_2 2:spacer_1
SINGLE_SOLID = 2:collar_pitch 4:shim
single:
	@mkdir -p $(SINGLE)/stl
	@for e in $(SINGLE_PLAIN) $(SINGLE_SOLID); do p=$${e#*:}; echo "  $$p"; \
	  openscad -q --export-format binstl -D "part=\"$$p\"" -o $(SINGLE)/stl/$$p.stl $(SINGLE)/single_rig.scad || exit 1; \
	done
	@openscad -q -D 'part="assembly"' --camera=0,0,-60,75,0,110,800 --imgsize=1400,1100 -o $(SINGLE)/share/assembly.png $(SINGLE)/single_rig.scad

# Run after `make single`
single-share:
	@rm -rf $(SINGLE)/share/tmp $(SINGLE)/share/*.zip
	@d=$(SINGLE)/share/tmp/single-print; mkdir -p $$d/1_zvychaine $$d/2_sutsilne; \
	for e in $(SINGLE_PLAIN); do cp $(SINGLE)/stl/$${e#*:}.stl $$d/1_zvychaine/$${e%%:*}x_$${e#*:}.stl || exit 1; done; \
	for e in $(SINGLE_SOLID); do cp $(SINGLE)/stl/$${e#*:}.stl $$d/2_sutsilne/$${e%%:*}x_$${e#*:}.stl || exit 1; done; \
	cp $(SINGLE)/share/assembly.png $$d/single-assembly.png && cp $(SINGLE)/share/print.txt $$d/README.txt
	@cd $(SINGLE)/share/tmp && zip -qrX ../single-print.zip single-print
	@rm -rf $(SINGLE)/share/tmp
	@ls -l $(SINGLE)/share/*.zip

clean:
	rm -rf build

# The DFU dump holds the only copy of the bootloader that was installed, so restore from it, not the hex
restore-ardupilot:
	STM32_Programmer_CLI -c $(DFU) -w backup/dfu/flash-2026-09-25.bin 0x08000000 -v
