# Portable build for both firmware images.
#
# The original project was an STM32CubeIDE workspace whose generated makefiles
# carried absolute Windows paths, so it only built on the machine that created
# it.  This Makefile builds the same sources on any host with
# arm-none-eabi-gcc, which is what makes the result reproducible.
#
#   make                  build both boards
#   make sensing          build one
#   make BOARD_OPT=-Os    override optimisation
#   make clean

CROSS   ?= arm-none-eabi-
CC       = $(CROSS)gcc
SIZE     = $(CROSS)size
OBJCOPY  = $(CROSS)objcopy

BOARDS   = sensing alert
BUILD   ?= build

# -O0 matches the build the reported measurements were taken with.  Anything
# else changes the code and therefore the timings; override deliberately.
BOARD_OPT ?= -O0

CPUFLAGS = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS     = -DUSE_HAL_DRIVER -DSTM32F429xx -DDEBUG

INCLUDES = \
  -IDrivers/STM32F4xx_HAL_Driver/Inc \
  -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
  -IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
  -IDrivers/CMSIS/Include \
  -IDrivers/BSP/Components \
  -IDrivers/BSP/STM32F429I-Discovery \
  -IUtilities/Fonts

CFLAGS   = $(CPUFLAGS) $(DEFS) -std=gnu11 -g3 $(BOARD_OPT) \
           -ffunction-sections -fdata-sections -Wall -fstack-usage \
           --specs=nano.specs -MMD -MP
ASFLAGS  = $(CPUFLAGS) -g3 -x assembler-with-cpp --specs=nano.specs
LDFLAGS  = $(CPUFLAGS) --specs=nosys.specs --specs=nano.specs -static \
           -Wl,--gc-sections -Wl,--start-group -lc -lm -Wl,--end-group

# Sources shared by both images: HAL, BSP and the Discovery board support.
SHARED_C := $(filter-out %_template.c,$(wildcard Drivers/STM32F4xx_HAL_Driver/Src/*.c)) \
            $(wildcard Drivers/BSP/STM32F429I-Discovery/*.c) \
            $(wildcard Drivers/BSP/Components/*/*.c)

.PHONY: all clean $(BOARDS)

all: $(BOARDS)

define BOARD_RULES
$(1)_DIR   := boards/$(1)
$(1)_C     := $$(wildcard boards/$(1)/Core/Src/*.c) $$(SHARED_C)
$(1)_S     := $$(wildcard boards/$(1)/Core/Startup/*.s)
$(1)_OBJS  := $$(patsubst %,$$(BUILD)/$(1)/%.o,$$($(1)_C) $$($(1)_S))
$(1)_ELF   := $$(BUILD)/$(1)/$(1).elf

$(1): $$($(1)_ELF)

$$(BUILD)/$(1)/%.c.o: %.c
	@mkdir -p $$(dir $$@)
	$$(CC) $$(CFLAGS) -Iboards/$(1)/Core/Inc $$(INCLUDES) -c $$< -o $$@

$$(BUILD)/$(1)/%.s.o: %.s
	@mkdir -p $$(dir $$@)
	$$(CC) $$(ASFLAGS) -c $$< -o $$@

$$($(1)_ELF): $$($(1)_OBJS) boards/$(1)/linker/STM32F429ZITX_FLASH.ld
	$$(CC) $$($(1)_OBJS) $$(LDFLAGS) \
	    -T boards/$(1)/linker/STM32F429ZITX_FLASH.ld \
	    -Wl,-Map=$$(BUILD)/$(1)/$(1).map -o $$@
	@$$(SIZE) $$@

-include $$(shell find $$(BUILD)/$(1) -name '*.d' 2>/dev/null)
endef

$(foreach b,$(BOARDS),$(eval $(call BOARD_RULES,$(b))))

clean:
	rm -rf $(BUILD)
