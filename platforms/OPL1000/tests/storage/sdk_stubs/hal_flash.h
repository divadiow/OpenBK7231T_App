#ifndef OPL1000_TEST_HAL_FLASH_H
#define OPL1000_TEST_HAL_FLASH_H
#include <stdint.h>
#define SPI_IDX_0 0
#define SUPPORTED_FLASH 1
uint8_t Hal_Flash_Check(uint8_t spi);
uint8_t Hal_Flash_AddrRead(uint8_t spi, uint32_t addr, uint32_t offset, uint32_t size, uint8_t *dst);
uint8_t Hal_Flash_AddrProgram(uint8_t spi, uint32_t addr, uint32_t offset, uint32_t size, uint8_t *src);
uint8_t Hal_Flash_4KSectorAddrErase(uint8_t spi, uint32_t addr);
#endif
