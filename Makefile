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

.PHONY: help build flash wait-dfu dfu monitor telemetry clean restore-ardupilot test replay sd logs

help:
	@echo "make build              compile into $(ELF)"
	@echo "make flash              build, then wait for DFU mode and write it (hold BOOT while plugging in USB)"
	@echo "make wait-dfu           block until the board appears in DFU mode"
	@echo "make dfu                check that the board is in DFU mode"
	@echo "make monitor            open the board's USB serial port (quit: Ctrl-A, K, Y)"
	@echo "make telemetry          print only the telemetry lines, blackbox bytes dropped (quit: Ctrl-C)"
	@echo "make sd                 reset the board into USB storage mode: the SD card as a drive"
	@echo "make logs               storage mode, copy new LOG*.BIN into logs/, then eject the card"
	@echo "make test               build and run the host-side tests in test/ (no board needed)"
	@echo "make replay             run Core/Src/attitude.c over a flight log, scored against ArduPilot"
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

# The board resets into USB storage mode and the SD card appears as a drive. Ignored while
# armed. Leave it by unplugging or power-cycling the board.
sd:
	@test -n "$(PORT)" || { echo "no /dev/cu.usbmodem* port - is the board plugged in and running?"; exit 1; }
	@printf 'msc\n' > $(PORT)
	@echo "asked $(PORT) for storage mode; the card shows up as a drive in a few seconds"

# Copies only files logs/ does not have yet, then ejects, so unplugging is safe: macOS warns
# about a card pulled while mounted, and a FAT card can be left dirty.
SD_VOL ?= /Volumes/FPV
logs: sd
	@for i in $$(seq 1 30); do [ -d "$(SD_VOL)" ] && ls "$(SD_VOL)" >/dev/null 2>&1 && break; sleep 1; done
	@[ -d "$(SD_VOL)" ] || { echo "$(SD_VOL) did not appear"; exit 1; }
	@mkdir -p logs
	@for f in "$(SD_VOL)"/LOG*.BIN; do [ -e "logs/$$(basename $$f)" ] || { cp "$$f" logs/ && echo "copied $$(basename $$f)"; }; done
	@diskutil eject "$(SD_VOL)" >/dev/null && echo "card ejected - safe to unplug; newest: logs/$$(ls logs | grep '^LOG' | sort | tail -1)"

# While armed the port also carries the binary blackbox, which `screen` shows as garbage
telemetry:
	@python3 tools/telemetry.py $(PORT)

clean:
	rm -rf build

# The DFU dump holds the only copy of the bootloader that was installed, so restore from it, not the hex
restore-ardupilot:
	STM32_Programmer_CLI -c $(DFU) -w backup/dfu/flash-2026-09-25.bin 0x08000000 -v
