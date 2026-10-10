# Shortcuts for the CMake build and the ST tools. `make help` lists them.

PRESET  ?= Debug
BUILD   := build/$(PRESET)
ELF     := $(BUILD)/fc-firmware.elf
BIN     := $(BUILD)/fc-firmware.bin
DFU     := port=usb1
# First USB serial port the board shows up as; override with `make monitor PORT=/dev/cu.usbmodemXXXX`
PORT    ?= $(firstword $(wildcard /dev/cu.usbmodem*))

.PHONY: help build flash dfu monitor clean restore-ardupilot

help:
	@echo "make build              compile into $(ELF)"
	@echo "make flash              build, then write it over DFU (hold BOOT while plugging in USB first)"
	@echo "make dfu                check that the board is in DFU mode"
	@echo "make monitor            open the board's USB serial port (quit: Ctrl-A, K, Y)"
	@echo "make clean              delete build/"
	@echo "make restore-ardupilot  put the ArduPilot backup back on the board, over DFU"

# CMake configures once before the first build; after that `cmake --build` reconfigures by itself
$(BUILD)/build.ninja:
	cmake --preset $(PRESET)

build: $(BUILD)/build.ninja
	cmake --build --preset $(PRESET)

flash: build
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
