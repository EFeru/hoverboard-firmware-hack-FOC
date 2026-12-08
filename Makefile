######################################
# target
######################################
TARGET = hover

######################################
# building variables
######################################
# debug build?
DEBUG = 1
# optimization
OPT = -Og

# BUILD_DIR is a root, including when a caller overrides it.
BUILD_DIR = build
OUT := $(BUILD_DIR)/$(or $(VARIANT),default)
ifneq ($(strip $(EXTRA_CFLAGS)),)
OUT := $(OUT)-$(word 1,$(shell printf '%s\n' '$(subst ','"'"',$(EXTRA_CFLAGS))' | cksum))
endif

######################################
# source
######################################
# C sources
C_SOURCES =  \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_pwr.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim_ex.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio_ex.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_adc_ex.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_cortex.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash_ex.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_adc.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_uart.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_i2c.c \
Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c \
Src/system_stm32f1xx.c \
Src/setup.c \
Src/control.c \
Src/comms.c \
Src/ball_pit_settings.c \
Src/wheel_limits.c \
Src/util.c \
Src/main.c \
Src/bldc.c \
Src/eeprom.c \
Src/hd44780.c \
Src/pcf8574.c \
Src/stm32f1xx_it.c \
Src/BLDC_controller_data.c \
Src/BLDC_controller.c

# ASM sources
ASM_SOURCES =  \
startup_stm32f103xe.s

#######################################
# binaries
#######################################
PREFIX = arm-none-eabi-
#PREFIX = gcc-arm-none-eabi-7/bin/arm-none-eabi-
CC = $(PREFIX)gcc
AS = $(PREFIX)gcc -x assembler-with-cpp
CP = $(PREFIX)objcopy
AR = $(PREFIX)ar
SZ = $(PREFIX)size
HEX = $(CP) -O ihex
BIN = $(CP) -O binary -S

#######################################
# CFLAGS
#######################################
# cpu
CPU = -mcpu=cortex-m3

# fpu
# NONE for Cortex-M0/M0+/M3

# float-abi


# mcu
MCU = $(CPU) -mthumb $(FPU) $(FLOAT-ABI)

# macros for gcc
# AS defines
AS_DEFS =

# C defines
C_DEFS =  \
-DUSE_HAL_DRIVER \
-DSTM32F103xE


# AS includes
AS_INCLUDES =

# C includes
C_INCLUDES =  \
-IInc \
-IDrivers/STM32F1xx_HAL_Driver/Inc \
-IDrivers/STM32F1xx_HAL_Driver/Inc/Legacy \
-IDrivers/CMSIS/Device/ST/STM32F1xx/Include \
-IDrivers/CMSIS/Include


# compile gcc flags
ASFLAGS = $(MCU) $(AS_DEFS) $(AS_INCLUDES) $(OPT) -Wall -fdata-sections -ffunction-sections

CFLAGS = $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -Wall -fdata-sections -ffunction-sections -std=gnu11
CFLAGS += $(EXTRA_CFLAGS)

ifeq ($(DEBUG), 1)
CFLAGS += -g -gdwarf-2
endif

# Generate dependency information
CFLAGS += -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@"

# Choose variant from env var
# make -e VARIANT=VARIANT_ADC

ifeq ($(VARIANT),BALL_PIT_USART_EMPTY_DONOR)
CFLAGS += -DBALL_PIT_USART -DBALL_PIT_ALLOW_EMPTY_SETTINGS=1
else ifneq ($(VARIANT), )
CFLAGS += -D $(VARIANT)
endif


#######################################
# LDFLAGS
#######################################
# link script
LDSCRIPT = STM32F103RCTx_FLASH.ld

# libraries
LIBS = -lc -lm -lnosys
LIBDIR =
LDFLAGS = $(MCU) -specs=nano.specs -T$(LDSCRIPT) $(LIBDIR) $(LIBS) -Wl,-Map=$(OUT)/$(TARGET).map,--cref -Wl,--gc-sections

# default action: build all
all: $(OUT)/$(TARGET).elf $(OUT)/$(TARGET).hex $(OUT)/$(TARGET).bin

HOST_CC ?= cc
.PHONY: test-wheel-limits
test-wheel-limits: | $(OUT)
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Werror -IInc tests/test_wheel_limits.c Src/wheel_limits.c -lm -o $(OUT)/test_wheel_limits
	$(OUT)/test_wheel_limits
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Werror -DBALL_PIT_TRACK_MM=600 -IInc tests/test_wheel_limits.c Src/wheel_limits.c -lm -o $(OUT)/test_narrow_track
	$(OUT)/test_narrow_track

PYTHON ?= python3
SETTINGS_TEST_DIR = $(abspath $(BUILD_DIR))/settings-tests
.PHONY: test-ball-pit-settings
test-ball-pit-settings:
	$(PYTHON) tests/test_make_profiles.py "$(SETTINGS_TEST_DIR)"
	$(PYTHON) tests/test_ball_pit_settings.py "$(SETTINGS_TEST_DIR)/BALL_PIT_USART/hover.elf" "$(SETTINGS_TEST_DIR)/BALL_PIT_USART_EMPTY_DONOR/hover.elf" "$(SETTINGS_TEST_DIR)/VARIANT_USART/hover.elf"
	$(PYTHON) tests/test_ball_pit_upload.py "$(SETTINGS_TEST_DIR)/BALL_PIT_USART/hover.elf" "$(SETTINGS_TEST_DIR)/BALL_PIT_USART_EMPTY_DONOR/hover.elf"


#######################################
# build the application
#######################################
# list of objects
OBJECTS = $(addprefix $(OUT)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
# list of ASM program objects
OBJECTS += $(addprefix $(OUT)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

$(OUT)/%.o: %.c Makefile | $(OUT)
	$(CC) -c $(CFLAGS) -Wa,-a,-ad,-alms=$(OUT)/$(notdir $(<:.c=.lst)) $< -o $@

$(OUT)/%.o: %.s Makefile | $(OUT)
	$(AS) -c $(CFLAGS) $< -o $@

$(OUT)/$(TARGET).elf: $(OBJECTS) $(LDSCRIPT) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(OUT)/%.hex: $(OUT)/%.elf | $(OUT)
	$(HEX) $< $@

$(OUT)/%.bin: $(OUT)/%.elf | $(OUT)
	$(BIN) $< $@

$(OUT):
	mkdir -p $@

format:
	find Src/ Inc/ -iname '*.h' -o -iname '*.c' | xargs clang-format -i
#######################################
# clean up
#######################################
clean:
	-rm -fR .dep $(BUILD_DIR)

.PHONY: flash
flash: $(OUT)/$(TARGET).bin
	@symbols=$$($(PREFIX)nm "$(OUT)/$(TARGET).elf") || exit 1; \
	if test -z "$$symbols" || test -n "$(filter BALL_PIT_USART BALL_PIT_USART_EMPTY_DONOR,$(VARIANT))" || \
	   printf '%s\n' "$$symbols" | grep -q ' ball_pit_policy$$'; then \
		$(PYTHON) tools/upload_ball_pit.py "$(OUT)/$(TARGET).elf"; \
	else \
		st-flash --reset write "$<" 0x8000000; \
	fi

unlock:
	openocd -f interface/stlink-v2.cfg -f target/stm32f1x.cfg -c init -c "reset halt" -c "stm32f1x unlock 0"

#######################################
# dependencies
#######################################
-include $(OBJECTS:.o=.d)

# *** EOF ***
