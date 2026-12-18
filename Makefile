# Dual-SPI avionics firmware: Pico W (rp2040), Pico 2 (rp2350), host_test.
#
#   make                   host tests, then both firmware images
#   make test              host tests only (optional FILTER=bmp|mpu|lis|adxl|mmc|flash|...)
#   make hw-test           live bench test on connected Pico (optional PORT=... ONLY="...")
#   make TARGET=rp2040     Pico W   -> build/rp2040/firmware.uf2
#   make TARGET=rp2350     Pico 2   -> build/rp2350/firmware.uf2
#   make flash             auto-detect board from INFO_UF2.TXT, build & flash
#   make flash TARGET=...  verify board matches TARGET and flash
#   make size | clean
#
# ~/pico supplies the elf2uf2 tool for the Pico W when it is reachable; otherwise
# tools/make_uf2.py is used (always used for the Pico 2).

PICO_DIR ?= $(HOME)/pico

ifeq ($(origin TARGET),command line)
  TARGET_EXPLICIT := 1
  .DEFAULT_GOAL := single
else
  TARGET_EXPLICIT := 0
  TARGET := rp2040
  .DEFAULT_GOAL := all
endif

BUILD := build/$(TARGET)
CORE_SRC := core/app.c core/telemetry.c core/flash_log.c \
            drivers/bmp280.c drivers/mpu6500.c drivers/lis3dh.c \
            drivers/adxl345.c drivers/mmc56x3.c drivers/w25qxx.c
WARN := -std=c99 -Wall -Wextra -Wpedantic -Werror -MMD -MP

ifeq ($(TARGET),host_test)
  CC      := gcc
  CFLAGS  := $(WARN) -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined -I. -Ihal/host
  LDFLAGS := -fsanitize=address,undefined
  SRCS    := $(CORE_SRC) hal/host/hal_sim.c tests/test_main.c
  FINAL   := run-host
else
  CC      := arm-none-eabi-gcc
  OBJCOPY := arm-none-eabi-objcopy
  ifeq ($(TARGET),rp2040)
    CPU    := -mcpu=cortex-m0plus -mthumb
    ASM    := arch/rp2040/boot2.S arch/rp2040/startup.S
  else ifeq ($(TARGET),rp2350)
    CPU    := -mcpu=cortex-m33 -mthumb -mfloat-abi=soft -mno-unaligned-access
    ASM    := arch/rp2350/image_def.S arch/rp2350/startup.S
  else
    $(error Unknown TARGET '$(TARGET)': use rp2040, rp2350 or host_test)
  endif
  CFLAGS  := $(CPU) $(WARN) -O2 -ffreestanding -fno-builtin -ffunction-sections -fdata-sections \
             -fstack-usage -I. -Ihal/$(TARGET)
  ASFLAGS := $(CPU) -I. -Ihal/$(TARGET)
  LDFLAGS := $(CPU) -nostdlib -T arch/$(TARGET)/linker.ld -Wl,--gc-sections -Wl,-Map=$(BUILD)/firmware.map
  SRCS    := $(CORE_SRC) core/libc_min.c hal/rp_common/hal_time.c hal/rp_common/hal_uart.c \
             hal/rp_common/hal_usb_cdc.c hal/rp_common/hal_spi.c hal/rp_common/hal_i2c.c \
             arch/$(TARGET)/clocks.c arch/common/main.c
  FINAL   := $(BUILD)/firmware.uf2
endif

OBJS := $(patsubst %.c,$(BUILD)/%.o,$(SRCS)) $(patsubst %.S,$(BUILD)/%.o,$(ASM))

# Header dependencies (-MMD -MP): editing regs.h / hal.h now rebuilds the objects that use them.
-include $(OBJS:.o=.d)

.PHONY: all single test hw-test rp2040 rp2350 run-host flash size clean

all: test rp2040 rp2350

single: $(FINAL)

test:
	$(MAKE) --no-print-directory TARGET=host_test

rp2040:
	$(MAKE) --no-print-directory TARGET=rp2040

rp2350:
	$(MAKE) --no-print-directory TARGET=rp2350

$(BUILD)/%.o: %.c
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.S
	@mkdir -p $(@D)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD)/core/libc_min.o: CFLAGS += -fno-tree-loop-distribute-patterns

$(BUILD)/test_host: $(OBJS)
	$(CC) $(LDFLAGS) $(OBJS) -o $@

run-host: $(BUILD)/test_host
	./$(BUILD)/test_host $(FILTER)

hw-test:
	python3 tools/hw_test.py $(if $(PORT),--port $(PORT),) $(if $(ONLY),--only $(ONLY),)

$(BUILD)/firmware.elf: $(OBJS) arch/$(TARGET)/linker.ld
	$(CC) $(LDFLAGS) $(OBJS) -lgcc -o $@

$(BUILD)/firmware.bin: $(BUILD)/firmware.elf
	$(OBJCOPY) -O binary $< $@

ELF2UF2 := $(wildcard $(PICO_DIR)/elf2uf2)

$(BUILD)/firmware.uf2: $(BUILD)/firmware.bin
ifeq ($(TARGET)$(ELF2UF2),rp2040$(PICO_DIR)/elf2uf2)
	$(ELF2UF2) $(BUILD)/firmware.elf $@
else
	python3 tools/make_uf2.py --family $(TARGET) $< $@
endif

flash:
	@mnt="$(MOUNT)"; \
	if [ -z "$$mnt" ]; then \
		for d in "/run/media/$(USER)/RPI-RP2" "/run/media/$(USER)/RP2350" "/media/$(USER)/RPI-RP2" "/media/$(USER)/RP2350"; do \
			if [ -d "$$d" ]; then mnt="$$d"; break; fi; \
		done; \
	fi; \
	if [ -z "$$mnt" ]; then \
		for lbl in RP2350 RPI-RP2; do \
			blk="/dev/disk/by-label/$$lbl"; \
			if [ -e "$$blk" ]; then \
				mnt="$$(findmnt -nr -o TARGET -S "$$blk" 2>/dev/null | head -n 1)"; \
				if [ -z "$$mnt" ] && command -v udisksctl >/dev/null 2>&1; then \
					echo "Mounting $$blk via udisksctl..."; \
					udisksctl mount -b "$$blk" >/dev/null 2>&1 || true; \
					mnt="$$(findmnt -nr -o TARGET -S "$$blk" 2>/dev/null | head -n 1)"; \
				fi; \
				if [ -n "$$mnt" ]; then break; fi; \
			fi; \
		done; \
	fi; \
	if [ -z "$$mnt" ] || [ ! -d "$$mnt" ]; then \
		echo "No mounted BOOTSEL drive found. Hold BOOTSEL while plugging in, or mount manually:"; \
		echo "  udisksctl mount -b /dev/disk/by-label/RP2350   (or: sudo mount /dev/disk/by-label/RP2350 /mnt && make flash MOUNT=/mnt)"; \
		exit 1; \
	fi; \
	detected=""; \
	if [ -f "$$mnt/INFO_UF2.TXT" ]; then \
		if grep -qi "RP2350" "$$mnt/INFO_UF2.TXT"; then detected="rp2350"; \
		elif grep -qi "RP2" "$$mnt/INFO_UF2.TXT"; then detected="rp2040"; fi; \
	fi; \
	tgt="$(TARGET)"; \
	if [ "$(TARGET_EXPLICIT)" = "0" ] && [ -n "$$detected" ]; then \
		tgt="$$detected"; \
	elif [ "$(TARGET_EXPLICIT)" = "1" ] && [ -n "$$detected" ] && [ "$$tgt" != "$$detected" ]; then \
		echo "ERROR: Mounted board at $$mnt is $$detected (from INFO_UF2.TXT), not $$tgt!"; \
		exit 1; \
	fi; \
	echo "Detected $$tgt at $$mnt"; \
	$(MAKE) --no-print-directory TARGET=$$tgt && \
	cp "build/$$tgt/firmware.uf2" "$$mnt/" && sync && echo "Flashed $$tgt -> $$mnt"

size:
	arm-none-eabi-size build/rp2040/firmware.elf build/rp2350/firmware.elf

clean:
	rm -rf build
