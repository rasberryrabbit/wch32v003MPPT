# CH32V003 MPPT - Makefile
# 툴체인: MRS(문강) GCC 또는 xpack riscv-none-elf-gcc
#   사용 예: PATH=<툴체인 bin 경로>:$PATH make
#   cross 프리픽스가 다르면 make CROSS=riscv64-unknown-elf-

TARGET  := ch32v003_mppt
BUILD   := build
CROSS   ?= riscv-none-elf-
CC      := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
SIZE    := $(CROSS)size

# 참고: 구형 WCH GCC 8(MRS 1.85 이전)에서는 rv32ec_zicsr를 rv32ec로 바꿀 것
ARCH    := -march=rv32ec_zicsr_zifencei -mabi=ilp32e -mcmodel=medany
CFLAGS  := $(ARCH) -DMPPT_NO_WCH_GCC \
            -std=gnu99 -Os -g -Wall \
           -ffunction-sections -fdata-sections \
           -DUSE_STDPERIPH_DRIVER \
           -IUser -IPeripheral/inc -ICore
ASFLAGS := $(ARCH) -x assembler-with-cpp -IUser -IPeripheral/inc -ICore
LDFLAGS := $(ARCH) -nostdlib -T Link.ld \
           -Wl,--gc-sections -Wl,--print-memory-usage \
           -Wl,-Map=$(BUILD)/$(TARGET).map
LIBS    := -lc -lgcc

SRCS_C  := User/main.c \
           User/system_ch32v00x.c \
           Core/core_riscv.c \
           Peripheral/src/ch32v00x_adc.c \
           Peripheral/src/ch32v00x_flash.c \
           Peripheral/src/ch32v00x_gpio.c \
           Peripheral/src/ch32v00x_iwdg.c \
           Peripheral/src/ch32v00x_misc.c \
           Peripheral/src/ch32v00x_rcc.c \
           Peripheral/src/ch32v00x_tim.c
SRCS_S  := Startup/startup_ch32v00x.S
OBJS    := $(patsubst %.c,$(BUILD)/%.o,$(SRCS_C)) $(patsubst %.S,$(BUILD)/%.o,$(SRCS_S))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex
	$(SIZE) $(BUILD)/$(TARGET).elf

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.S
	@mkdir -p $(dir $@)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS) Link.ld
	$(CC) $(LDFLAGS) $(OBJS) $(LIBS) -o $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex $< $@

clean:
	rm -rf $(BUILD)

.PHONY: all clean
