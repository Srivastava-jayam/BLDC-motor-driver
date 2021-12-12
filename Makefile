CC = arm-none-eabi-gcc
SIZE = arm-none-eabi-size
GDB = arm-none-eabi-gdb
OPENOCD = openocd -f board/st_nucleo_f4.cfg

CPU = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS = $(CPU) -std=gnu11 -O2 -g -Wall -Wextra -MMD -ffunction-sections -fdata-sections
LDFLAGS = $(CPU) -nostartfiles --specs=nano.specs -T src/f446.ld -Wl,--gc-sections

HOSTCC = gcc
SIMSRC = $(addprefix src/,bridge.c gpio.c hall.c motor.c sense.c)
TESTS = speed range limit coast reverse brake locked short trip hall driver \
	motor1 motor2 motor3 motor4

OBJ = $(patsubst src/%.c,build/%.o,$(wildcard src/*.c))

build/bldc.elf: $(OBJ) src/f446.ld
	$(CC) $(LDFLAGS) $(OBJ) -lm -o $@
	$(SIZE) $@

build/%.o: src/%.c
	@mkdir -p build
	$(CC) $(CFLAGS) -c $< -o $@

flash: build/bldc.elf
	$(OPENOCD) -c "program $< verify reset exit"

openocd:
	$(OPENOCD)

gdb: build/bldc.elf
	$(GDB) $< -ex "target extended-remote :3333"

# control code against a simulated motor, needs a normal gcc
build/sim: sim/sim.c $(SIMSRC) $(wildcard src/*.h)
	@mkdir -p build
	$(HOSTCC) -std=gnu11 -O2 -Wall -Wextra -Wno-pointer-to-int-cast -Isrc sim/sim.c $(SIMSRC) -lm -o $@

test: $(TESTS:%=test-%)

test-%: build/sim
	@build/sim $*

clean:
	rm -rf build

.PHONY: flash openocd gdb test clean

-include $(wildcard build/*.d)
