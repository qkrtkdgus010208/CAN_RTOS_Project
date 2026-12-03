TARGET := Motor_Controller
BUILD_DIR := build
STLINK_SERIAL ?= 066AFF504857788667213632

TOOLCHAIN_DIR ?= /home/aidl/toolchain/bin
ifneq ($(wildcard $(TOOLCHAIN_DIR)/arm-none-eabi-gcc),)
  PREFIX := $(TOOLCHAIN_DIR)/arm-none-eabi-
else
  PREFIX := arm-none-eabi-
endif

CC      := $(PREFIX)gcc
AS      := $(PREFIX)gcc -x assembler-with-cpp
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size

CPUFLAGS := -mcpu=cortex-m3 -mthumb -mfloat-abi=soft
DEFS     := -DUSE_HAL_DRIVER -DSTM32F103xB

INCLUDES := \
  -ICore/Inc \
  -IDrivers/STM32F1xx_HAL_Driver/Inc \
  -IDrivers/STM32F1xx_HAL_Driver/Inc/Legacy \
  -IDrivers/CMSIS/Device/ST/STM32F1xx/Include \
  -IDrivers/CMSIS/Include \
  -IMiddlewares/Third_Party/FreeRTOS/Source/include \
  -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM3

CFLAGS := $(CPUFLAGS) $(DEFS) $(INCLUDES) -Os -Wall -Wextra \
          -fdata-sections -ffunction-sections -MMD -MP -g3 -std=gnu11

ASFLAGS := $(CPUFLAGS) -g3

LDSCRIPT := STM32F103RBTX_FLASH.ld
LDFLAGS  := $(CPUFLAGS) -T$(LDSCRIPT) --specs=nano.specs --specs=nosys.specs \
            -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections \
            -Wl,--start-group -lc -lm -Wl,--end-group

C_SOURCES := \
  $(wildcard Core/Src/*.c) \
  $(wildcard Drivers/STM32F1xx_HAL_Driver/Src/*.c) \
  Middlewares/Third_Party/FreeRTOS/Source/list.c \
  Middlewares/Third_Party/FreeRTOS/Source/queue.c \
  Middlewares/Third_Party/FreeRTOS/Source/tasks.c \
  Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM3/port.c \
  Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c

ASM_SOURCES := Core/Startup/startup_stm32f103rbtx.s

OBJECTS := $(patsubst %.c,$(BUILD_DIR)/%.o,$(C_SOURCES)) \
           $(patsubst %.s,$(BUILD_DIR)/%.o,$(ASM_SOURCES))
DEPS    := $(patsubst %.c,$(BUILD_DIR)/%.d,$(C_SOURCES))

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin

$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	$(AS) $(ASFLAGS) -c $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(LDSCRIPT)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

flash: $(BUILD_DIR)/$(TARGET).bin
	st-flash --reset --serial $(STLINK_SERIAL) write $< 0x08000000

clean:
	rm -rf $(BUILD_DIR)

-include $(DEPS)

.PHONY: all flash clean
