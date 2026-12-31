#if PLATFORM_RDA5981_ALT
#include "../hal_generic.h"
#include "../hal_ota.h"
#include <string.h>
#include <easyflash.h>
#include "rda5981.h"
#include "rda_ccfg_api.h"
#include "rda_flash.h"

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

// RDA SLEEP_POWERDOWN reboots through the ROM and Ali loader on wake.
// The always-on timer counts 10 ms units. No FreeRTOS context is retained.
void HAL_RDA5981_DeepSleep(unsigned int seconds)
{
	const uint32_t writeEnable = 1U << 8;
	const uint32_t timerEnable = (1U << 17) | (1U << 18);
	const uint32_t timerClear = (1U << 27) | (1U << 28);
	const uint32_t powerDown = 1U << 25;

	if (!seconds || seconds > UINT32_MAX / 100U)
		return;

	__disable_irq();
	HAL_Run_WDT();
	RDA_SCU->CLKGATE1 |= 1U << 3; // APB timer clock
	rda_ccfg_aontmr();
	if (rda_ccfg_hwver() <= 4)
		rda_ccfg_aontmr_cksrc(0); // LPO runs with the crystal off
	HAL_Delay_us(300);

	RDA_SCU->PWRCTRL |= writeEnable;
	RDA_SCU->BOOTJUMPADDRCFG = 0x18001004U; // loader reset vector slot
	RDA_SCU->PWRCTRL &= ~(timerEnable | (1U << 3) | (1U << 4)); // no GPIO/UART wake
	RDA_TIM1->TCTRL &= ~(1U << 4);
	RDA_SCU->FTMRINITVAL = seconds * 100U;
	RDA_SCU->FTMRPREVAL = 327;
	RDA_SCU->PWRCTRL |= timerClear | timerEnable;
	RDA_TIM1->TCTRL |= 1U << 4;
	RDA_SCU->CLKGATE2 |= 1U << 8;
	RDA_SCU->PWRCTRL &= ~writeEnable;
	__DSB();

	// Refuse to power down with a stationary timer. Return to the normal
	// reboot path if either the clock or the power-down request fails.
	HAL_Delay_us(1000);
	uint32_t stamp = RDA_SCU->FTMRTS;
	HAL_Delay_us(25000);
	if (stamp == RDA_SCU->FTMRTS)
		return;

	rda_ccfg_ckrst();
	RDA_WDT->WDTCFG &= ~(1U << 9); // allow sleep beyond the watchdog timeout
	__DSB();
	RDA_SCU->PWRCTRL |= powerDown;
	__DSB();
	for (unsigned int i = 0; i < 1000000; ++i)
		__NOP();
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

int HAL_FlashRead(char *data, int len, int addr)
{
	if (!data || addr < 0x1000 || len < 0 || addr > 0x100000 - len)
		return -1;
	return rda5981_read_flash(addr, data, len);
}

// Restrict writes to the existing OBK EasyFlash partition. The SDK
// masks addresses to 20 bits and expects full 256-byte program pages.
static int inConfig(unsigned int addr, unsigned int len)
{
	return addr >= EF_START_ADDR && len <= ENV_AREA_SIZE &&
		addr - EF_START_ADDR <= ENV_AREA_SIZE - len;
}

int HAL_FlashWrite(const void *src, unsigned int len, unsigned int addr)
{
	const unsigned char *data = src;
	uint32_t page[64], check[64];
	if (!data || !inConfig(addr, len)) return -1;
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

int HAL_FlashEraseSector(unsigned int addr)
{
	if (addr % EF_ERASE_MIN_SIZE || !inConfig(addr, EF_ERASE_MIN_SIZE)) return -1;
	return rda5981_erase_flash(addr, EF_ERASE_MIN_SIZE);
}
#endif
