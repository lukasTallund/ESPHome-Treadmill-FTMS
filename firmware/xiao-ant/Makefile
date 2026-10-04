SDK_ROOT ?= $(NRF5_SDK_ROOT)
.DEFAULT_GOAL := all
ANT_ROOT ?= $(ANT_S212_ROOT)
GNU_INSTALL_ROOT ?=
CC := $(GNU_INSTALL_ROOT)arm-none-eabi-gcc
OBJCOPY := $(GNU_INSTALL_ROOT)arm-none-eabi-objcopy
BUILD := build
PRIVATE_CONFIG ?= config/ant_private.h

SDK_SOURCES := modules/nrfx/mdk/gcc_startup_nrf52840.S modules/nrfx/mdk/system_nrf52840.c \
  modules/nrfx/drivers/src/nrfx_uart.c \
  components/ant/ant_channel_config/ant_channel_config.c \
  components/ant/ant_profiles/ant_common/ant_request_controller/ant_request_controller.c \
  components/ant/ant_profiles/ant_common/pages/ant_common_page_70.c \
  components/ant/ant_profiles/ant_common/pages/ant_common_page_80.c \
  components/ant/ant_profiles/ant_common/pages/ant_common_page_81.c \
  components/ant/ant_profiles/ant_sdm/ant_sdm.c \
  components/ant/ant_profiles/ant_sdm/pages/ant_sdm_common_data.c \
  components/ant/ant_profiles/ant_sdm/pages/ant_sdm_page_1.c \
  components/ant/ant_profiles/ant_sdm/pages/ant_sdm_page_2.c \
  components/ant/ant_profiles/ant_sdm/pages/ant_sdm_page_3.c \
  components/ant/ant_profiles/ant_sdm/pages/ant_sdm_page_16.c \
  components/ant/ant_profiles/ant_sdm/pages/ant_sdm_page_22.c
INCLUDES := modules/nrfx/mdk modules/nrfx modules/nrfx/hal modules/nrfx/drivers/include \
  integration/nrfx integration/nrfx/legacy components/toolchain/cmsis/include \
  components/libraries/util components/libraries/log components/libraries/log/src \
  components/libraries/experimental_section_vars components/libraries/strerror \
  components/softdevice/common components/ant/ant_channel_config \
  components/ant/ant_profiles/ant_common/pages \
  components/ant/ant_profiles/ant_common/ant_request_controller \
  components/ant/ant_profiles/ant_sdm components/ant/ant_profiles/ant_sdm/pages \
  components/ant/ant_profiles/ant_sdm/utils
FLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 \
  -DNRF52840_XXAA -DNRF52 -DS212 -DSOFTDEVICE_PRESENT -DANT_STACK_SUPPORT_REQD -DCONFIG_GPIO_AS_PINRESET \
  -D__STACK_SIZE=8192 -D__HEAP_SIZE=0 \
  -include $(PRIVATE_CONFIG) -Iconfig -Isrc -I../../esphome/components/xiao_ant \
  -I$(ANT_ROOT)/include -I$(ANT_ROOT)/include/nrf52 $(addprefix -I$(SDK_ROOT)/,$(INCLUDES))
CFLAGS := $(FLAGS) -std=c11 -Os -g -Wall -Wextra -Werror -Wno-unused-parameter -Wno-expansion-to-defined \
  -ffunction-sections -fdata-sections -fno-strict-aliasing -fshort-enums
OBJECTS := $(addprefix $(BUILD)/,$(SDK_SOURCES:.c=.o)) $(BUILD)/main.o
OBJECTS := $(OBJECTS:.S=.o)
$(OBJECTS): Makefile

.PHONY: all check-deps
all: check-deps $(BUILD)/xiao-ant.hex
check-deps:
	@test -f "$(SDK_ROOT)/modules/nrfx/mdk/nrf52840.h" || (echo "Set NRF5_SDK_ROOT to nRF5 SDK 17.1.0"; exit 1)
	@test -f "$(ANT_ROOT)/include/ant_interface.h" || (echo "Set ANT_S212_ROOT to ANT_s212_nrf52_7.0.1.API"; exit 1)
	@test -f "$(PRIVATE_CONFIG)" || (echo "Copy config/ant_private.example.h to config/ant_private.h and configure keys and sensor IDs"; exit 1)
$(BUILD)/%.o: $(SDK_ROOT)/%.c config/sdk_config.h $(PRIVATE_CONFIG)
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@
$(BUILD)/%.o: $(SDK_ROOT)/%.S config/sdk_config.h $(PRIVATE_CONFIG)
	@mkdir -p $(@D)
	$(CC) $(FLAGS) -c $< -o $@
$(BUILD)/main.o: src/main.c src/telemetry.h ../../esphome/components/xiao_ant/frame.h config/sdk_config.h $(PRIVATE_CONFIG)
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@
$(BUILD)/xiao-ant.elf: $(OBJECTS) xiao-ant.ld
	$(CC) $(FLAGS) $(OBJECTS) -L$(SDK_ROOT)/modules/nrfx/mdk -Txiao-ant.ld \
	  -Wl,--gc-sections,-Map=$(BUILD)/xiao-ant.map --specs=nano.specs --specs=nosys.specs -o $@
$(BUILD)/xiao-ant.hex: $(BUILD)/xiao-ant.elf
	$(OBJCOPY) -O ihex $< $@
-include $(OBJECTS:.o=.d)
