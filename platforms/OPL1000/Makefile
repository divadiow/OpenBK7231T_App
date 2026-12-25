# OpenOPL1000 real-port target for the Opulinks OPL1000 A2 SDK.
#
# This builds the real OpenBeken core/web/command runtime against the Opulinks
# patch SDK. OPL1000 support is intentionally STA-only because the vendor SDK
# does not provide SoftAP.

APP_NAME ?= OpenOPL1000
APP_VERSION ?= dev
BUILD_ID ?= $(APP_VERSION)
SDK_ROOT ?= ../../sdk/OpenOPL1000
OBK_ROOT ?= ../..
BUILD_DIR ?= build
OUTPUT_DIR ?= ../../output/$(APP_VERSION)
OUTPUT_BASENAME ?= $(APP_NAME)_$(APP_VERSION)
PYTHON ?= python3
HOSTCC ?= cc
OPL_DIAGNOSTICS ?= 1

ARM_GCC_PATH ?= $(ARM_NONE_EABI_GCC_PATH)
ifneq (,$(wildcard $(ARM_GCC_PATH)/bin/arm-none-eabi-gcc))
CROSS_COMPILE ?= $(ARM_GCC_PATH)/bin/arm-none-eabi-
else ifneq (,$(wildcard $(ARM_GCC_PATH)/arm-none-eabi-gcc))
CROSS_COMPILE ?= $(ARM_GCC_PATH)/arm-none-eabi-
else
CROSS_COMPILE ?= arm-none-eabi-
endif

CC      := $(CROSS_COMPILE)gcc
OBJCOPY := $(CROSS_COMPILE)objcopy
SIZE    := $(CROSS_COMPILE)size
NO_PIE_FLAG := $(shell printf 'int main(void){return 0;}\n' | $(CC) -x c -no-pie -c -o /dev/null - >/dev/null 2>&1 && echo -no-pie)

APS_ROOT       := $(SDK_ROOT)/SDK/APS
APS_PATCH_ROOT := $(SDK_ROOT)/SDK/APS_PATCH
LINK_SCRIPT    := $(OBK_ROOT)/platforms/OPL1000/link_split_m3.ld
SYMDEFS        := $(APS_ROOT)/targets/opl1000/object/symdefs_gcc.o
PATCH_LIB      := $(APS_ROOT)/targets/opl1000/Output-GCC/opl1000_app_m3_lite.a
M0_IMAGE       := $(SDK_ROOT)/FW_Pack/opl1000_m0.bin
PATCHDATA_SCRIPT := $(OBK_ROOT)/platforms/OPL1000/pack/PatchData.txt
PACK_SCRIPT    := $(OBK_ROOT)/platforms/OPL1000/pack/pack_opl1000.py
PACK_STAGE     := $(BUILD_DIR)/pack

OBK_SRCS := $(OBK_ROOT)/src/

SOURCES := main_patch.c
SOURCES += opl1000_libc.c
SOURCES += $(OBK_SRCS)user_main.c
SOURCES += $(OBK_SRCS)base64/base64.c
SOURCES += $(OBK_SRCS)cJSON/cJSON.c
SOURCES += $(OBK_SRCS)cmnds/cmd_channels.c
SOURCES += $(OBK_SRCS)cmnds/cmd_enums.c
SOURCES += $(OBK_SRCS)cmnds/cmd_eventHandlers.c
SOURCES += $(OBK_SRCS)cmnds/cmd_if.c
SOURCES += $(OBK_SRCS)cmnds/cmd_main.c
SOURCES += $(OBK_SRCS)cmnds/cmd_repeatingEvents.c
SOURCES += $(OBK_SRCS)cmnds/cmd_tasmota.c
SOURCES += $(OBK_SRCS)cmnds/cmd_tcp.c
SOURCES += $(OBK_SRCS)cmnds/cmd_tokenizer.c
SOURCES += $(OBK_SRCS)driver/drv_deviceclock.c
SOURCES += $(OBK_SRCS)driver/drv_main.c
SOURCES += $(OBK_SRCS)driver/drv_timed_events.c
SOURCES += $(OBK_SRCS)driver/drv_uart.c
SOURCES += $(OBK_SRCS)hal/opl1000/hal_adc_opl1000.c
SOURCES += $(OBK_SRCS)hal/opl1000/hal_flashConfig_opl1000.c
SOURCES += $(OBK_SRCS)hal/opl1000/hal_fim_config_opl1000.c
SOURCES += $(OBK_SRCS)hal/opl1000/hal_flashVars_opl1000.c
SOURCES += $(OBK_SRCS)hal/opl1000/hal_generic_opl1000.c
SOURCES += $(OBK_SRCS)hal/opl1000/hal_hwtimer_opl1000.c
SOURCES += $(OBK_SRCS)hal/opl1000/hal_ota_opl1000.c
SOURCES += $(OBK_SRCS)hal/opl1000/hal_pins_opl1000.c
SOURCES += $(OBK_SRCS)hal/opl1000/hal_uart_opl1000.c
SOURCES += $(OBK_SRCS)hal/opl1000/hal_wifi_opl1000.c
SOURCES += $(OBK_SRCS)httpserver/http_basic_auth.c
SOURCES += $(OBK_SRCS)httpserver/http_fns.c
SOURCES += $(OBK_SRCS)httpserver/http_tcp_server.c
SOURCES += $(OBK_SRCS)httpserver/json_interface.c
SOURCES += $(OBK_SRCS)httpserver/new_http.c
SOURCES += $(OBK_SRCS)httpserver/new_tcp_server.c
SOURCES += $(OBK_SRCS)httpserver/rest_interface.c
SOURCES += $(OBK_SRCS)jsmn/jsmn.c
SOURCES += $(OBK_SRCS)libraries/obktime/obktime.c
SOURCES += $(OBK_SRCS)logging/logging.c
SOURCES += $(OBK_SRCS)mqtt/new_mqtt.c
SOURCES += $(OBK_SRCS)mqtt/new_mqtt_deduper.c
SOURCES += $(OBK_SRCS)httpserver/hass.c
MQTT_SDK_SOURCE := $(APS_ROOT)/middleware/third_party/lwip-2.0.3/lwip/src/apps/mqtt/mqtt.c
MQTT_TARGET_SOURCE := $(BUILD_DIR)/mqtt_target.c
SOURCES += $(MQTT_TARGET_SOURCE)
SOURCES += $(OBK_SRCS)new_cfg.c
SOURCES += $(OBK_SRCS)new_common.c
SOURCES += $(OBK_SRCS)new_pins.c
SOURCES += $(OBK_SRCS)rgb2hsv.c
SOURCES += $(OBK_SRCS)tiny_crc8.c

OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(SOURCES:.c=.o)))
VPATH := $(sort $(dir $(SOURCES)))

DEFS  := -DGCC -DUSER_SW_VER=\"$(BUILD_ID)\"
DEFS  += -DMQTT_REQ_MAX_IN_FLIGHT=12 -DMQTT_OUTPUT_RINGBUF_SIZE=2048 -DMQTT_VAR_HEADER_BUFFER_LEN=256
DEFS  += -DARMCM3
DEFS  += -DOPL1000_APS
DEFS  += -DPLATFORM_OPL1000=1
DEFS  += -DOPENOPL1000_NO_BLE=1
DEFS  += -D__noSIMULATOR__
DEFS  += -D__LWIP_TASK__
DEFS  += -D__WPA_SUPPLICANT__
DEFS  += -D__noHW_CRYPTO_ENGINE__
DEFS  += -D__WIFI_MAC_TASK__
DEFS  += -D__NL1000_An__
DEFS  += -D__PMP_ENABLE__
DEFS  += -D__PMP_REGION__
DEFS  += -D__HEAP_REGION__
DEFS  += -DnoLWIP_DYNAMIC_DEBUG_ENABLE
DEFS  += -D__noRTL_SIMULATION__
DEFS  += -D_ARMABI_PURE=
DEFS  += -DLWIP_TIMEVAL_PRIVATE=0

# Key include paths first; broad SDK paths follow for the vendor patch headers.
INCLUDES := -I.
INCLUDES += -I $(OBK_ROOT)/src
INCLUDES += -I $(OBK_ROOT)/include
INCLUDES += -I $(OBK_ROOT)/src/hal
INCLUDES += -I $(OBK_ROOT)/src/hal/opl1000
INCLUDES += -I $(APS_ROOT)/FreeRtos/Source/include
INCLUDES += -I $(APS_ROOT)/FreeRtos/Source/portable/GCC/ARM_CM3
INCLUDES += -I $(APS_PATCH_ROOT)/FreeRtos/Source/include
INCLUDES += -I $(APS_PATCH_ROOT)/FreeRtos/Source/portable/GCC/ARM_CM3
INCLUDES += -I $(APS_ROOT)/driver/CMSIS/Include
INCLUDES += -I $(APS_ROOT)/driver/CMSIS/Device/opl1000/Include
INCLUDES += -I $(APS_ROOT)/middleware/third_party/lwip-2.0.3
INCLUDES += -I $(APS_ROOT)/middleware/third_party/lwip-2.0.3/lwip/src/include
INCLUDES += -I $(APS_ROOT)/middleware/third_party/lwip-2.0.3/ports/freertos/include
INCLUDES += -I $(APS_ROOT)/middleware/third_party/lwip-2.0.3/ports/freertos/netif
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/lwip-2.0.3
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/lwip-2.0.3/lwip/src/include
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/lwip-2.0.3/ports/freertos/include
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/lwip-2.0.3/ports/freertos/netif
INCLUDES += -I $(APS_ROOT)/middleware/third_party/httpclient
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/httpclient
INCLUDES += -I $(APS_ROOT)/middleware/third_party/wpa_supplicant-0.7.3
INCLUDES += -I $(APS_ROOT)/middleware/third_party/wpa_supplicant-0.7.3/src
INCLUDES += -I $(APS_ROOT)/middleware/third_party/wpa_supplicant-0.7.3/src/rsn_supp
INCLUDES += -I $(APS_ROOT)/middleware/third_party/wpa_supplicant-0.7.3/src/drivers
INCLUDES += -I $(APS_ROOT)/middleware/third_party/wpa_supplicant-0.7.3/src/utils
INCLUDES += -I $(APS_ROOT)/middleware/third_party/wpa_supplicant-0.7.3/wpa_supplicant
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/wpa_supplicant-0.7.3
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/wpa_supplicant-0.7.3/src
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/wpa_supplicant-0.7.3/src/rsn_supp
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/wpa_supplicant-0.7.3/src/drivers
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/wpa_supplicant-0.7.3/src/utils
INCLUDES += -I $(APS_PATCH_ROOT)/middleware/third_party/wpa_supplicant-0.7.3/wpa_supplicant
INCLUDES += $(shell find \
    "$(APS_PATCH_ROOT)/apps" "$(APS_PATCH_ROOT)/driver" "$(APS_PATCH_ROOT)/middleware/netlink" "$(APS_PATCH_ROOT)/project" \
    "$(APS_ROOT)/apps" "$(APS_ROOT)/driver" "$(APS_ROOT)/middleware/netlink" "$(APS_ROOT)/project" \
    -type d \
    ! -path "*/.git*" \
    ! -path "*/FreeRtos/Source/portable/Keil*" \
    ! -path "*/FreeRtos/Source/portable/RVDS*" \
    ! -path "*/FreeRtos/Source/portable/IAR*" \
    | sed 's#^#-I #')

CFLAGS  := -mthumb -mcpu=cortex-m3 -mlittle-endian
CFLAGS  += -std=gnu99 -Os
CFLAGS  += -ffile-prefix-map=$(SDK_ROOT)=OpenOPL1000
CFLAGS  += -DOPL_DIAGNOSTICS=$(OPL_DIAGNOSTICS)
CFLAGS  += -ffunction-sections -fdata-sections
CFLAGS  += -flto -fuse-linker-plugin -fno-fat-lto-objects
CFLAGS  += -fno-unwind-tables -fno-asynchronous-unwind-tables
CFLAGS  += -fno-builtin -fno-common -fmessage-length=0
CFLAGS  += -nostartfiles $(NO_PIE_FLAG) -specs=nosys.specs -ffreestanding
CFLAGS  += -include sys_common.h
CFLAGS  += -Wall -Wextra
CFLAGS  += -Wno-implicit-function-declaration -Wno-int-conversion -Wno-unused-parameter
CFLAGS  += -Wno-missing-field-initializers -Wno-unused-function -Wno-unused-variable
CFLAGS  += -Wno-pointer-sign -Wno-format -Wno-sign-compare
CFLAGS  += $(DEFS) $(INCLUDES)

LDFLAGS := -mthumb -mcpu=cortex-m3 -mlittle-endian
LDFLAGS += -T $(LINK_SCRIPT)
LDFLAGS += -Wl,--gc-sections
LDFLAGS += -flto -fuse-linker-plugin
LDFLAGS += -Wl,--print-memory-usage -fstack-usage
LDFLAGS += -Wl,--entry=__Patch_EntryPoint
LDFLAGS += -Wl,-Map=$(BUILD_DIR)/$(OUTPUT_BASENAME).map
ifeq ($(OPL_DIAGNOSTICS),1)
LDFLAGS += -Wl,--wrap=malloc -Wl,--wrap=calloc
endif
LDFLAGS += -Wl,--wrap=at_func_init_patch
LDFLAGS += -Wl,--wrap=Diag_PatchInit
LDFLAGS += -Wl,--wrap=le_ctrl_pre_patch_init
LDFLAGS += -Wl,--wrap=wpa_cli_func_init_patch
LDFLAGS += -Xlinker --just-symbols=$(SYMDEFS)

-include $(OBJECTS:.o=.d)
.DEFAULT_GOAL := all

.PHONY: all package test-libc test-http clean
all: package

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/mqtt.o: $(MQTT_TARGET_SOURCE) Makefile | $(BUILD_DIR)
	$(CC) $(CFLAGS) -MMD -MP -c $(MQTT_TARGET_SOURCE) -o $@

$(MQTT_TARGET_SOURCE): $(MQTT_SDK_SOURCE) $(OBK_ROOT)/platforms/OPL1000/pack/patch_lwip_mqtt.py | $(BUILD_DIR)
	$(PYTHON) $(OBK_ROOT)/platforms/OPL1000/pack/patch_lwip_mqtt.py $(MQTT_SDK_SOURCE) $@

$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(BUILD_DIR)/$(OUTPUT_BASENAME).elf: $(OBJECTS) $(PATCH_LIB) $(LINK_SCRIPT) $(SYMDEFS)
	$(CC) -o $@ $(LDFLAGS) $(CFLAGS) $(OBJECTS) $(PATCH_LIB)
	$(SIZE) $@

$(BUILD_DIR)/$(OUTPUT_BASENAME)_main.bin: $(BUILD_DIR)/$(OUTPUT_BASENAME).elf
	$(OBJCOPY) -O binary --remove-section=.shm_region $< $@

$(BUILD_DIR)/$(OUTPUT_BASENAME)_shm.bin: $(BUILD_DIR)/$(OUTPUT_BASENAME).elf
	$(OBJCOPY) -O binary --only-section=.shm_region $< $@

package: $(BUILD_DIR)/$(OUTPUT_BASENAME)_main.bin $(BUILD_DIR)/$(OUTPUT_BASENAME)_shm.bin $(M0_IMAGE) $(PATCHDATA_SCRIPT) $(PACK_SCRIPT)
	mkdir -p $(OUTPUT_DIR)
	mkdir -p $(PACK_STAGE)
	cp $(PATCHDATA_SCRIPT) $(PACK_STAGE)/PatchData.txt
	cp $(BUILD_DIR)/$(OUTPUT_BASENAME)_main.bin $(PACK_STAGE)/opl1000_app_m3_main.bin
	cp $(BUILD_DIR)/$(OUTPUT_BASENAME)_shm.bin $(PACK_STAGE)/opl1000_app_m3_shm.bin
	$(PYTHON) $(PACK_SCRIPT) --patch-data $(PACK_STAGE)/PatchData.txt --m0-container $(M0_IMAGE) --output $(BUILD_DIR)/$(OUTPUT_BASENAME).ptch
	$(PYTHON) pack/dual_slot.py $(BUILD_DIR)/$(OUTPUT_BASENAME).ptch $(SDK_ROOT)/FW_Pack/opl1000_ota_loader.bin $(OUTPUT_DIR)/$(OUTPUT_BASENAME)

test-libc: | $(BUILD_DIR)
	$(HOSTCC) -std=c99 -Wall -Wextra -Werror -DOPENOPL1000_LIBC_HOST_TEST -I. opl1000_libc.c tests/test_opl1000_libc.c -o $(BUILD_DIR)/test_opl1000_libc
	$(BUILD_DIR)/test_opl1000_libc

test-http: | $(BUILD_DIR)
	$(HOSTCC) -std=c99 -Wall -Wextra -Werror tests/test_http_transport.c -o $(BUILD_DIR)/test_http_transport
	$(BUILD_DIR)/test_http_transport

clean:
	rm -rf $(BUILD_DIR)
