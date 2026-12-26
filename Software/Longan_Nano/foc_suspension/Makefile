TARGET := riscv32imac-unknown-none-elf
ELF := target/$(TARGET)/release/foc_suspension
BIN := firmware.bin
CROSS := riscv64-unknown-elf-

.PHONY: all test build clean flash size disasm

all: build
	$(CROSS)objcopy -O binary $(ELF) $(BIN)

build:
	cargo build --release --target-dir target

test:
	cargo test --lib --target $$(rustc --print host-tuple) --target-dir target
	python3 -B -m unittest test_motor_ident test_swing_log test_swing_model

clean:
	cargo clean --target-dir target
	$(RM) $(BIN) firmware.disasm

flash: all
	sudo dfu-util -d 28e9:0189 -a 0 -s 0x08000000:leave -D $(BIN)

size: build
	$(CROSS)size $(ELF)

disasm: build
	$(CROSS)objdump -d -M max $(ELF) > firmware.disasm
