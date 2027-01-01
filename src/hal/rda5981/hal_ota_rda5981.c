#if PLATFORM_RDA5981 || PLATFORM_RDA5981_ALT

#include "../../obk_config.h"
#include "../../new_common.h"
#include "../../new_cfg.h"
#include "../../logging/logging.h"
#include "../../httpserver/new_http.h"
#include "../hal_ota.h"

#define RDA_OTA_ADDRESS 0x18095000U

#if PLATFORM_RDA5981_ALT
#include "rda_flash.h"
#include "lwip/sockets.h"
#include <easyflash.h>

#define OTA_START (RDA_OTA_ADDRESS - 0x18000000U)
#define OTA_HEADER_SIZE 36U
// Ali bootloader compares the compressed length at offset 32 against this limit.
#define OTA_MAX_PAYLOAD 0x5D000U
#define PAGE_SIZE 256U

// The scheduled power-down path must exclude flash staging, including
// uploads started after the sleep command was accepted.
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
		size > EF_START_ADDR - OTA_START ||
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

#else
#include "rda5981_ota.h"

uint32_t OTA_Offset = RDA_OTA_ADDRESS;
#endif

int http_rest_post_flash(http_request_t* request, int startaddr, int maxaddr)
{
#if PLATFORM_RDA5981_ALT
	if (!HAL_RDA5981_TryLockOTA()) return http_rest_error(request, 409, "OTA already in progress");
	int result = stageImage(request);
	if (result) {
		HAL_RDA5981_UnlockOTA();
		return http_rest_error(request, result, "RDA5981 OTA upload failed");
	}
	int total = request->contentLength;
#else
	int total = 0;
	int towrite = request->bodylen;
	char* writebuf = request->bodystart;
	int writelen = request->bodylen;

	ADDLOG_DEBUG(LOG_FEATURE_OTA, "OTA post len %d", request->contentLength);

	int ret = 0;

	if (request->contentLength <= 0)
	{
		ret = -1;
		ADDLOG_ERROR(LOG_FEATURE_OTA, "Content-length is 0");
		goto update_ota_exit;
	}
	else
	{
		towrite = request->contentLength;
	}
	startaddr = OTA_Offset;
	int ret1 = rda5981_erase_flash(startaddr, towrite);
	if(ret1 != 0)
	{
		ret = -1;
		ADDLOG_ERROR(LOG_FEATURE_OTA, "rda5981_erase_flash failed. %i", ret);
		goto update_ota_exit;
	}

	do
	{
		ADDLOG_DEBUG(LOG_FEATURE_OTA, "Writelen %i at %i", writelen, total);
		ret1 = HAL_FlashWrite(writebuf, writelen, startaddr - 0x18000000);
		if(ret1 != 0)
		{
			ret = -1;
			ADDLOG_ERROR(LOG_FEATURE_OTA, "flash_write failed. %i", ret1);
			goto update_ota_exit;
		}
		delay_ms(5);
		total += writelen;
		startaddr += writelen;
		towrite -= writelen;
		if(towrite > 0)
		{
			writebuf = request->received;
			writelen = recv(request->fd, writebuf, 1024, 0);
			if (writelen < 0)
			{
				ADDLOG_DEBUG(LOG_FEATURE_OTA, "recv returned %d - end of data - remaining %d", writelen, towrite);
				ret = -1;
				goto update_ota_exit;
			}
		}
	} while ((towrite > 0) && (writelen >= 0));

update_ota_exit:
	if (ret != -1)
	{
		ADDLOG_INFO(LOG_FEATURE_OTA, "OTA is successful");
	}
	else
	{
		ADDLOG_ERROR(LOG_FEATURE_OTA, "OTA failed. Reboot to retry");
		return http_rest_error(request, ret, "error");
	}

#endif
	ADDLOG_DEBUG(LOG_FEATURE_OTA, "%d total bytes written", total);
	http_setup(request, httpMimeTypeJson);
	hprintf255(request, "{\"size\":%d}", total);
	poststr(request, NULL);
	CFG_IncrementOTACount();
#if PLATFORM_RDA5981_ALT
	HAL_RDA5981_UnlockOTA();
#endif
	return 0;
}

#endif
