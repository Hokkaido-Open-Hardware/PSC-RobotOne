TARGET := riscv32imac-unknown-none-elf
ELF := target/$(TARGET)/release/led_blink
BIN := firmware.bin
CROSS := riscv64-unknown-elf-

.PHONY: all build clean flash size disasm

all: build
	$(CROSS)objcopy -O binary $(ELF) $(BIN)

build:
	cargo build --release --target-dir target

clean:
	cargo clean --target-dir target
	$(RM) $(BIN) firmware.disasm

flash: all
	sudo dfu-util -d 28e9:0189 -a 0 -s 0x08000000:leave -D $(BIN)

size: build
	$(CROSS)size $(ELF)

disasm: build
	$(CROSS)objdump -d -M max $(ELF) > firmware.disasm
