ASSERT(__flash_binary_end <= ORIGIN(FLASH) + LENGTH(FLASH) - 28672, "Firmware overlaps persistent arm settings")
