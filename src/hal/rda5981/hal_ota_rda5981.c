#if PLATFORM_RDA5981

#include "../../obk_config.h"
#include "../../new_common.h"
#include "../../new_cfg.h"
#include "../../logging/logging.h"
#include "../../httpserver/new_http.h"
#include "../hal_ota.h"

#define RDA_OTA_ADDRESS 0x18095000U

#include "rda_flash.h"
#include "lwip/sockets.h"
#include <easyflash.h>
#include "../../littlefs/our_lfs.h"

#define OTA_START (RDA_OTA_ADDRESS - 0x18000000U)
#define OTA_HEADER_SIZE 36U
// Ali bootloader compares the compressed length at offset 32 against this limit.
#define OTA_MAX_PAYLOAD 0x5D000U
// Reserve the entire 80 KiB legacy filesystem, including unmounted space.
#define OTA_END 0xE0000U
#define PAGE_SIZE 256U
#if !ENABLE_LFS_SPI && OTA_END != LFS_BLOCKS_START_MIN
#error "RDA5981 OTA must stop at the LittleFS partition"
#endif

// Exclude uploads, MAC changes and the final reboot save from each other.
static bool otaBusy;
int HAL_RDA5981_TryLockOTA(void)
{
	taskENTER_CRITICAL();
	bool acquired = !otaBusy;
	otaBusy = true;
	taskEXIT_CRITICAL();
	return acquired;
}

void HAL_RDA5981_UnlockOTA(void)
{
	taskENTER_CRITICAL();
	otaBusy = false;
	taskEXIT_CRITICAL();
}

// Read exactly one page, including any bytes received with the HTTP header.
static int readPage(http_request_t *request, unsigned int offset, char *page, int len)
{
	int n = request->bodylen - (int)offset;
	if (n < 0) n = 0;
	if (n > len) n = len;
	if (n) memcpy(page, request->bodystart + offset, n);
	while (n < len) {
		int received = recv(request->fd, page + n, len - n, 0);
		if (received <= 0) return -1;
		n += received;
	}
	return 0;
}

static int programPage(unsigned int addr, char *page)
{
	uint32_t verify[PAGE_SIZE / 4];
	if (rda5981_write_flash(addr, page, PAGE_SIZE) ||
		rda5981_read_flash(addr, (char *)verify, PAGE_SIZE))
		return -1;
	return memcmp(page, verify, PAGE_SIZE);
}

static int stageImage(http_request_t *request)
{
	uint32_t first[PAGE_SIZE / 4], page[PAGE_SIZE / 4];
	unsigned int size = request->contentLength;
	if (size < PAGE_SIZE || size > OTA_HEADER_SIZE + OTA_MAX_PAYLOAD ||
		size > OTA_END - OTA_START ||
		(unsigned int)request->bodylen > size)
		return 400;
	if (readPage(request, 0, (char *)first, PAGE_SIZE)) return 400;

	// Little-endian RDA header followed by an LZMA-alone stream.
	// The SDK packer stores the expanded size at LZMA offset 5.
	uint64_t expanded;
	memcpy(&expanded, (char *)first + OTA_HEADER_SIZE + 5, sizeof(expanded));
	if (first[0] != 0xAEAE || first[8] != size - OTA_HEADER_SIZE ||
		!expanded || expanded > OTA_START - 0x4000U)
		return 400;

	// Leave the bootloader magic erased until the entire upload passes CRC.
	uint32_t crc = ef_calc_crc32(0, (char *)first + OTA_HEADER_SIZE, PAGE_SIZE - OTA_HEADER_SIZE);
	for (unsigned int addr = 0; addr < size; addr += PAGE_SIZE) {
		if (addr % SECTOR_SIZE == 0) {
			if (rda5981_erase_flash(OTA_START + addr, SECTOR_SIZE)) return 500;
			delay_ms(1);
		}
		if (!addr) continue;
		unsigned int n = size - addr;
		if (n > PAGE_SIZE) n = PAGE_SIZE;
		memset(page, 0xff, sizeof(page));
		if (readPage(request, addr, (char *)page, n)) return 400;
		crc = ef_calc_crc32(crc, page, n);
		if (programPage(OTA_START + addr, (char *)page)) return 500;
	}
	if (~crc != first[7]) return 400;
	return programPage(OTA_START, (char *)first) ? 500 : 0;
}


int http_rest_post_flash(http_request_t* request, int startaddr, int maxaddr)
{
	if (!HAL_RDA5981_TryLockOTA()) return http_rest_error(request, 409, "OTA already in progress");
	int result = stageImage(request);
	if (result) {
		HAL_RDA5981_UnlockOTA();
		return http_rest_error(request, result, "RDA5981 OTA upload failed");
	}
	int total = request->contentLength;
	ADDLOG_DEBUG(LOG_FEATURE_OTA, "%d total bytes written", total);
	http_setup(request, httpMimeTypeJson);
	hprintf255(request, "{\"size\":%d}", total);
	poststr(request, NULL);
	CFG_IncrementOTACount();
	HAL_RDA5981_UnlockOTA();
	return 0;
}

#endif
