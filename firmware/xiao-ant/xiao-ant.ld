SEARCH_DIR(.)
GROUP(-lgcc -lc -lnosys)
MEMORY
{
  FLASH (rx) : ORIGIN = 0x12000, LENGTH = 0xEE000
  RAM (rwx) : ORIGIN = 0x20000B80, LENGTH = 0x3F480
}
SECTIONS {}
INCLUDE "nrf_common.ld"
