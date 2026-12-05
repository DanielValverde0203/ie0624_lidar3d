CC      = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
CFLAGS  = -mcpu=cortex-m33 -mthumb -O2 -Wall -Wextra -ffreestanding -nostdlib -Iinc
LDFLAGS = -T linker.ld -Wl,--gc-sections
GROUP   = 09

all: firmware.bin

firmware.elf: src/main.c linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) src/main.c -o firmware.elf

firmware.bin: firmware.elf
	$(OBJCOPY) -O binary firmware.elf firmware.bin

flash: firmware.bin
	adb push firmware.bin /tmp/firmware.bin
	adb shell "sudo /opt/openocd/bin/openocd -s /opt/openocd/share/openocd/scripts -s /opt/openocd -f /opt/openocd/openocd_gpiod.cfg -c 'init; reset halt; flash write_image erase /tmp/firmware.bin 0x08000000; reset run; shutdown'"

package: clean
	tar -czvf datos_II-2026_$(GROUP).tar.gz Makefile linker.ld readme.md src/ inc/ host_python/ docs/

clean:
	rm -f *.elf *.bin *.tar.gz
