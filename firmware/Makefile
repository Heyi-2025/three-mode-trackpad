# 阶段二固件 Makefile（CH585M 主板 / CH584F 接收器）
#
# 工具链：WCH MounRiver Mac 工具链包（MRS_Toolchain_MAC_V240.zip）内的 GCC12
#   默认路径：$(HOME)/Applications/wch-toolchain/Toolchain/RISC-V Embedded GCC12/bin
#   可用 make WCH_TC=/path/to/wch-toolchain 覆盖
#
# 用法：
#   make            同时构建主板与接收器
#   make mainboard  只构建主板  -> build/mainboard_ch585m/mt2_mainboard.{elf,hex,bin}
#   make receiver   只构建接收器 -> build/receiver_ch584f/mt2_receiver.{elf,hex,bin}
#   make usb       单独构建主板 USB 有线对照版
#   make test      clang 主机离线回归
#   make clean
#
# 说明：本 Makefile 只做「源码 -> ELF/HEX/BIN」；烧录用 wchisp（USB ISP）或 MRS/WCHISPTool。
# 纯 C 核心（common/）+ WCH SDK（sdk/）+ 射频和平台层（radio/、*/APP/），未依赖 MRS 私有配置。

WCH_TC   ?= $(HOME)/Applications/wch-toolchain
GCC_DIR  ?= $(WCH_TC)/Toolchain/RISC-V Embedded GCC12/bin
CC       := "$(GCC_DIR)/riscv-wch-elf-gcc"
OBJCOPY  := "$(GCC_DIR)/riscv-wch-elf-objcopy"
SIZE     := "$(GCC_DIR)/riscv-wch-elf-size"

ARCH     := -march=rv32imac_zicsr -mabi=ilp32
CFLAGS   := -MMD -MP -DCLK_OSC32K=2 $(ARCH) -msmall-data-limit=8 -mno-save-restore -Os \
            -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections \
            -fno-common -std=gnu11 -Wall -Wextra -Wno-unused-parameter
ASFLAGS  := $(ARCH) -x assembler-with-cpp
LDFLAGS  := $(ARCH) -T $(LDSCRIPT) -nostartfiles -Wl,--gc-sections \
            -Wl,--print-memory-usage -Wl,-Map=$(BUILD)/$(TARGET).map \
            --specs=nano.specs --specs=nosys.specs

# 在 firmware/ 下执行，保留相对路径，支持解压到含空格的目录。
ROOT     := ./
SDK      := $(ROOT)sdk
COMMON   := $(ROOT)common
# libISP585.a：FLASH_EEPROM_CMD 等 ROM/ISP 符号（CH58x_flash/pwr/sys 引用），仅来自 WCH SDK
BLE      := $(SDK)/BLE
RADIO    := $(ROOT)radio
LIBS     := $(SDK)/StdPeriphDriver/libISP585.a
BUILDDIR := $(ROOT)build
APP_COMMON_INC := -I$(SDK)/StdPeriphDriver/inc -I$(SDK)/RVMSIS -I$(COMMON) -I$(RADIO) -I$(BLE)/HAL/include -I$(BLE)/LIB

SDK_C    := $(wildcard $(SDK)/StdPeriphDriver/*.c)
COMMON_C := $(wildcard $(COMMON)/*.c)

ifeq ($(USB_ONLY),1)
CFLAGS   += -DMT2_USB_ONLY=1
COMMON_C := $(filter-out %/mt2_radio.c,$(COMMON_C))
else
CFLAGS   += -DRF_8K=1 -DBLE_SNV=0
SDK_C    += $(BLE)/HAL/MCU.c $(BLE)/HAL/RTC.c $(wildcard $(RADIO)/*.c)
LIBS     += $(BLE)/LIB/libCH58xBLE.a
RF_ASM   := $(BUILD)/ble_task_scheduler.o
endif
LDLIBS   := -Wl,--start-group $(LIBS) -lm -lc -Wl,--end-group

# ---- 主板 CH585M ----
BOARD_MB     := $(ROOT)mainboard_ch585m/APP
BUILD_MB     := $(BUILDDIR)/mainboard_ch585m
TARGET_MB    := mt2_mainboard
LDSCRIPT_MB  := $(SDK)/Ld/Link.ld
APP_C_MB     := $(wildcard $(BOARD_MB)/*.c)

# ---- 接收器 CH584F ----
BOARD_RX     := $(ROOT)receiver_ch584f/APP
BUILD_RX     := $(BUILDDIR)/receiver_ch584f
TARGET_RX    := mt2_receiver
LDSCRIPT_RX  := $(BOARD_RX)/Link_CH584F.ld
APP_C_RX     := $(wildcard $(BOARD_RX)/*.c)

.PHONY: all mainboard receiver usb clean test
all: mainboard receiver

mainboard:
	@$(MAKE) --no-print-directory _build \
		BOARD_DIR=$(BOARD_MB) BUILD=$(BUILD_MB) TARGET=$(TARGET_MB) \
		LDSCRIPT=$(LDSCRIPT_MB) APP_C="$(filter-out %/usbhs_device_port.c,$(APP_C_MB))"

# 保留独立有线对照版。使用单独的对象目录，避免覆盖默认无线镜像。
usb:
	@$(MAKE) --no-print-directory _build USB_ONLY=1 \
		BOARD_DIR=$(BOARD_MB) BUILD=$(BUILD_MB)_usb TARGET=$(TARGET_MB)_usb \
		LDSCRIPT=$(LDSCRIPT_MB) APP_C="$(filter-out %/rf_link_port.c,$(APP_C_MB))"

test:
	@sh tests/run_host_tests.sh

receiver:
	@$(MAKE) --no-print-directory _build \
		BOARD_DIR=$(BOARD_RX) BUILD=$(BUILD_RX) TARGET=$(TARGET_RX) \
		LDSCRIPT=$(LDSCRIPT_RX) APP_C="$(APP_C_RX)"

# 通用构建规则（由 mainboard/receiver 递归调用）
_build: $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin
	@$(SIZE) $(BUILD)/$(TARGET).elf

OBJS := $(addprefix $(BUILD)/,$(notdir $(COMMON_C:.c=.o) $(APP_C:.c=.o) $(SDK_C:.c=.o))) \
        $(BUILD)/startup_CH585.o $(RF_ASM)

ifneq ($(BUILD),)
-include $(OBJS:.o=.d)
endif

# 厂商 HAL 在使用内部 RC 时未使用 x32Kpw，保留原文件。
$(BUILD)/MCU.o: CFLAGS += -Wno-unused-variable
$(OBJS): $(ROOT)Makefile

$(BUILD)/ble_task_scheduler.o: $(BLE)/LIB/ble_task_scheduler.S | $(BUILD)
	@$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD):
	@mkdir -p $(BUILD)

$(BUILD)/%.o: %.c | $(BUILD)
	@echo "[$(TARGET)] CC $(notdir $<)"
	@$(CC) $(CFLAGS) $(APP_COMMON_INC) -I$(BOARD_DIR) -c $< -o $@

$(BUILD)/startup_CH585.o: $(SDK)/Startup/startup_CH585.S | $(BUILD)
	@echo "[$(TARGET)] AS $(notdir $<)"
	@$(CC) $(ASFLAGS) -c $< -o $@

# 让 VPATH 能按名字找到三类源文件（common / 板级 APP / SDK 外设库）
VPATH := $(COMMON):$(BOARD_DIR):$(SDK)/StdPeriphDriver:$(SDK)/Startup:$(RADIO):$(BLE)/HAL

$(BUILD)/$(TARGET).elf: $(OBJS) $(LDSCRIPT) $(LIBS)
	@echo "[$(TARGET)] LD $@"
	@$(CC) $(LDFLAGS) $(OBJS) $(LDLIBS) -o $@

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).elf
	@$(OBJCOPY) -O ihex $< $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	@$(OBJCOPY) -O binary $< $@

clean:
	rm -rf $(BUILDDIR)
