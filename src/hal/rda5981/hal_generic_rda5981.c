#if PLATFORM_RDA5981
#include "../hal_generic.h"
#include "../hal_ota.h"
#include <string.h>
#include <easyflash.h>
#include "rda5981.h"
#include "rda_ccfg_api.h"
#include "rda_flash.h"
#include "../../littlefs/our_lfs.h"

void HAL_RebootModule(void)
{
	// Match RDA's hal_reboot and Mbed rda_sys_softreset. Restore the boot
	// clocks and reset the MAC before returning control to the ROM.
	__disable_irq();
	rda_ccfg_ckrst();
	rda_ccfg_perrst();
	__DSB();
	SCB->AIRCR = (0x5FAUL << SCB_AIRCR_VECTKEY_Pos) |
		(SCB->AIRCR & SCB_AIRCR_PRIGROUP_Msk) | SCB_AIRCR_VECTRESET_Msk;
	__DSB();
	for (;;) __NOP();
}

void HAL_Delay_us(int us)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	while (us > 0) {
		unsigned int interval = us > 1000 ? 1000 : us;
		uint32_t cycles = interval * (SystemCoreClock / 1000000U);
		uint32_t start = DWT->CYCCNT;
		while ((uint32_t)(DWT->CYCCNT - start) < cycles) {}
		us -= interval;
	}
}

void HAL_Configure_WDT(void)
{
	rda_ccfg_wdt_en();
	RDA_WDT->WDTCFG = (RDA_WDT->WDTCFG & ~(15U << 11)) | (10U << 11);
	RDA_WDT->WDTCFG |= 1U << 9;
}

void HAL_Run_WDT(void)
{
	RDA_WDT->WDTCFG |= 1U << 10;
}

int HAL_RDA5981_FlashLength(void)
{
	return rda5981_get_flash_size();
}

int HAL_FlashRead(char *data, int len, int addr)
{
	if (!data || addr < 0x1000 || len < 0 || addr > HAL_RDA5981_FlashLength() - len)
		return -1;
	return rda5981_read_flash(addr, data, len);
}

// A larger flash extends reads only. Keep EasyFlash and LittleFS writes
// confined to their own partitions even when the two regions are adjacent.
static int inConfig(unsigned int addr, unsigned int len)
{
	return addr >= EF_START_ADDR && len <= ENV_AREA_SIZE &&
		addr - EF_START_ADDR <= ENV_AREA_SIZE - len;
}

static int programFlash(const void *src, unsigned int len, unsigned int addr)
{
	const unsigned char *data = src;
	uint32_t page[64], check[64];
	if (!data) return -1;
	while (len) {
		unsigned int offset = addr % sizeof(page);
		unsigned int base = addr - offset;
		unsigned int n = sizeof(page) - offset;
		if (n > len) n = len;
		if (rda5981_read_flash(base, (char *)page, sizeof(page))) return -1;
		// EasyFlash advances status bits with masks such as 0x7f then
		// 0xbf. NOR programming leaves previously cleared bits at zero.
		for (unsigned int i = 0; i < n; ++i)
			((unsigned char *)page)[offset + i] &= data[i];
		if (rda5981_write_flash(base, (char *)page, sizeof(page)) ||
			rda5981_read_flash(base, (char *)check, sizeof(check)) ||
			memcmp(page, check, sizeof(page))) return -1;
		addr += n;
		data += n;
		len -= n;
	}
	return 0;
}

int HAL_FlashWrite(const void *src, unsigned int len, unsigned int addr)
{
	return inConfig(addr, len) ? programFlash(src, len, addr) : -1;
}

int HAL_FlashEraseSector(unsigned int addr)
{
	if (addr % EF_ERASE_MIN_SIZE || !inConfig(addr, EF_ERASE_MIN_SIZE)) return -1;
	return rda5981_erase_flash(addr, EF_ERASE_MIN_SIZE);
}

#if ENABLE_LITTLEFS
#include "hal_lfs_rda5981.h"
#include "../hal_flashConfig.h"

// Use the same recursive mutex as EasyFlash. A failed lock must propagate
// as an I/O failure, never as a request to format an existing filesystem.
int RDA_LFS_Lock(const struct lfs_config *c)
{
	return HAL_RDA5981_LockConfig() ? 0 : LFS_ERR_IO;
}

int RDA_LFS_Unlock(const struct lfs_config *c)
{
	HAL_RDA5981_UnlockConfig();
	return 0;
}

#if !ENABLE_LFS_SPI
#if LFS_BLOCKS_END != EF_START_ADDR || LFS_BLOCK_SIZE != SECTOR_SIZE
#error "RDA5981 LittleFS layout does not match the flash geometry"
#endif

static unsigned int fsAddress(lfs_block_t block, lfs_off_t off, lfs_size_t len)
{
	if (LFS_Start < LFS_BLOCKS_START_MIN || LFS_Start >= LFS_BLOCKS_END ||
		LFS_Start % LFS_BLOCK_SIZE || block >= (LFS_BLOCKS_END - LFS_Start) / LFS_BLOCK_SIZE ||
		off >= LFS_BLOCK_SIZE || len > LFS_BLOCK_SIZE - off)
		return 0;
	return LFS_Start + block * LFS_BLOCK_SIZE + off;
}

int RDA_LFS_Read(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, void *dst, lfs_size_t len)
{
	unsigned int addr = fsAddress(block, off, len);
	return addr && !HAL_FlashRead(dst, len, addr) ? 0 : LFS_ERR_IO;
}

int RDA_LFS_Write(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, const void *src, lfs_size_t len)
{
	unsigned int addr = fsAddress(block, off, len);
	return addr && !programFlash(src, len, addr) ? 0 : LFS_ERR_IO;
}

int RDA_LFS_Erase(const struct lfs_config *c, lfs_block_t block)
{
	unsigned int addr = fsAddress(block, 0, LFS_BLOCK_SIZE);
	return addr && !rda5981_erase_flash(addr, LFS_BLOCK_SIZE) ? 0 : LFS_ERR_IO;
}
#endif
#endif
#endif
