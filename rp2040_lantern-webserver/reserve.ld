ASSERT(__flash_binary_end <= ORIGIN(FLASH) + LENGTH(FLASH) - 4096, "Firmware overlaps persistent lantern settings")
