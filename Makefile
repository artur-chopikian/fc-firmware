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

.PHONY: help build flash wait-dfu dfu monitor clean restore-ardupilot

help:
	@echo "make build              compile into $(ELF)"
	@echo "make flash              build, then wait for DFU mode and write it (hold BOOT while plugging in USB)"
	@echo "make wait-dfu           block until the board appears in DFU mode"
	@echo "make dfu                check that the board is in DFU mode"
	@echo "make monitor            open the board's USB serial port (quit: Ctrl-A, K, Y)"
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

clean:
	rm -rf build

# The DFU dump holds the only copy of the bootloader that was installed, so restore from it, not the hex
restore-ardupilot:
	STM32_Programmer_CLI -c $(DFU) -w backup/dfu/flash-2026-09-25.bin 0x08000000 -v
