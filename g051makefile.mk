# G051 shares the G071 startup, CMSIS, drivers and bootloader code.
G0_MCU := G051
include g071makefile.mk
G0_MCU :=

CFLAGS_G051 += -DMCU_G051 -DBOARD_RAM_SIZE=18
LDFLAGS_G051 := -Wl,--defsym=BOARD_RAM_BYTES=18432
LDFLAGS_G051_32K := -Wl,--defsym=BOARD_FLASH_BYTES=32768
LDFLAGS_G051_64K := -Wl,--defsym=BOARD_FLASH_BYTES=65536
