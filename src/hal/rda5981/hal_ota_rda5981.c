#if PLATFORM_RDA5981

#include "../../new_common.h"
#include "../../new_cfg.h"
#include "../../logging/logging.h"
#include "../../httpserver/new_http.h"
#include "../../httpclient/http_client.h"
#include "../../driver/drv_public.h"
#include "../../driver/drv_bl_shared.h"
#include "../hal_generic.h"
#include "../hal_ota.h"
#include "rda_flash.h"
#include "lwip/sockets.h"
#include <easyflash.h>

#define OTA_START 0x95000U
#define OTA_END 0xE0000U
#define OTA_HEADER_SIZE 36U
#define OTA_MIN_SIZE (OTA_HEADER_SIZE + 13U + 5U) // LZMA header and range initialisation
#define OTA_URL_SIZE 256U
#define OTA_IDLE_SECONDS 10
#define FLASH_PAGE 256U
#define FLASH_SECTOR 4096U

uint32_t g_ota_start_addr = OTA_START;
uint32_t g_ota_end_addr = OTA_END;

// POST and the HTTP client run on different tasks. Reserve before connecting.
static bool busy;

static bool reserve_writer(void)
{
	taskENTER_CRITICAL();
	bool available = !busy;
	busy = true;
	taskEXIT_CRITICAL();
	return available;
}

static void release_writer(void)
{
	taskENTER_CRITICAL();
	busy = false;
	taskEXIT_CRITICAL();
}

typedef struct {
	uint32_t first[FLASH_PAGE / 4];
	uint32_t page[FLASH_PAGE / 4];
	uint32_t check[FLASH_PAGE / 4];
	unsigned int start, size, received;
	uint32_t crc;
} flash_writer_t;

// Check against the original bytes. HAL_FlashWrite verifies old & new for
// EasyFlash, which can hide an ignored erase when replacing an OTA image.
static int program_page(flash_writer_t *w, unsigned int addr, uint32_t *data)
{
	if(rda5981_write_flash(addr, (char *)data, FLASH_PAGE) ||
		rda5981_read_flash(addr, (char *)w->check, FLASH_PAGE) ||
		memcmp(data, w->check, FLASH_PAGE))
		return 500;
	return 0;
}

static int prepare_image(flash_writer_t *w)
{
	const unsigned char *header = (const unsigned char *)w->first;
	unsigned int type = header[2];
	unsigned int prop = header[OTA_HEADER_SIZE];
	uint64_t expanded;
	// The first LZMA symbol must be a literal (initial range probability 1024/2048).
	uint32_t code = ((uint32_t)header[OTA_HEADER_SIZE + 14] << 24) |
		((uint32_t)header[OTA_HEADER_SIZE + 15] << 16) |
		((uint32_t)header[OTA_HEADER_SIZE + 16] << 8) | header[OTA_HEADER_SIZE + 17];

	// Ali type 1 also carries a raw size for unknown-length LZMA streams.
	memcpy(&expanded, header + OTA_HEADER_SIZE + 5, sizeof(expanded));
	if(type == 1 && expanded == UINT64_MAX)
		expanded = w->first[6];
	if((w->first[0] & 0xffff) != 0xaeae || type > 1 ||
		w->first[8] != w->size - OTA_HEADER_SIZE ||
		expanded < 8 || expanded >= OTA_START - 0x4000U ||
		(type == 1 && expanded != w->first[6]) ||
		prop >= 225 || prop % 9 + (prop / 9) % 5 > 3 ||
		header[OTA_HEADER_SIZE + 13] || code >= 0x7ffffc00U)
		return 400;

	// Keep the boot marker erased until the whole transfer has succeeded.
	if(rda5981_erase_flash(OTA_START, FLASH_SECTOR) ||
		rda5981_read_flash(OTA_START, (char *)w->check, FLASH_PAGE))
		return 500;
	for(unsigned int i = 0; i < FLASH_PAGE / 4; i++)
		if(w->check[i] != UINT32_MAX)
			return 500;
	return 0;
}

static int write_data(flash_writer_t *w, const char *data, unsigned int len)
{
	if(len > w->size - w->received || (len && !data))
		return 400;
	while(len)
	{
		unsigned int offset = w->received % FLASH_PAGE;
		unsigned int n = FLASH_PAGE - offset;
		if(n > len)
			n = len;
		memcpy((char *)w->page + offset, data, n);
		w->received += n;
		data += n;
		len -= n;
		unsigned int used = offset + n;
		if(used < FLASH_PAGE && w->received != w->size)
			continue;

		unsigned int addr = w->start + w->received - used;
		memset((char *)w->page + used, 0xff, FLASH_PAGE - used);
		if(addr == OTA_START)
		{
			memcpy(w->first, w->page, FLASH_PAGE);
			int err = prepare_image(w);
			if(err)
				return err;
			w->crc = ef_calc_crc32(0, (char *)w->first + OTA_HEADER_SIZE, used - OTA_HEADER_SIZE);
			continue;
		}

		if(addr % FLASH_SECTOR == 0)
		{
			if(rda5981_erase_flash(addr, FLASH_SECTOR))
				return 500;
			rtos_delay_milliseconds(1);
		}
		if(program_page(w, addr, w->page))
			return 500;
		if(w->start == OTA_START)
		{
			w->crc = ef_calc_crc32(w->crc, w->page, used);
			OTA_IncrementProgress(used);
		}
	}
	return 0;
}

static int finish_write(flash_writer_t *w)
{
	if(!w->size || w->received != w->size)
		return 400;
	if(w->start != OTA_START)
		return 0;
	if(~w->crc != w->first[7])
		return 400;
	if(program_page(w, OTA_START, w->first))
	{
		// Best effort if the final write or its readback failed.
		rda5981_erase_flash(OTA_START, FLASH_SECTOR);
		return 500;
	}
	OTA_IncrementProgress(w->size < FLASH_PAGE ? w->size : FLASH_PAGE);
	return 0;
}

static bool valid_size(unsigned int size)
{
	return size >= OTA_MIN_SIZE && size <= OTA_END - OTA_START;
}

int http_rest_post_flash(http_request_t *request, int startaddr, int maxaddr)
{
	int size = request->contentLength;
	// The advanced flash endpoint also uses this handler for raw sectors.
	if(size <= 0 || request->bodylen < 0 || request->bodylen > size ||
		startaddr < 0 || startaddr % FLASH_SECTOR || startaddr > maxaddr ||
		size > maxaddr - startaddr ||
		(startaddr == OTA_START && !valid_size(size)) ||
		(startaddr != OTA_START && startaddr < START_ADR_OF_BK_PARTITION_OTA))
		return http_rest_error(request, 400, "Invalid flash range or length");
	if(!reserve_writer())
		return http_rest_error(request, 409, "OTA already in progress");

	flash_writer_t *w = os_malloc(sizeof(*w));
	if(!w)
	{
		release_writer();
		return http_rest_error(request, 500, "No OTA buffer");
	}
	w->start = startaddr;
	w->size = size;
	w->received = 0;
	int err = write_data(w, request->bodystart, request->bodylen);
	while(!err && w->received < w->size)
	{
		int n = size - w->received;
		if(n > request->receivedLenmax)
			n = request->receivedLenmax;
		int got = n > 0 ? recv(request->fd, request->received, n, 0) : -1;
		err = got <= 0 ? 400 : write_data(w, request->received, got);
	}
	if(!err)
		err = finish_write(w);
	os_free(w);
	if(!err && startaddr == OTA_START)
		CFG_IncrementOTACount();
	release_writer();
	if(err)
		return http_rest_error(request, err, "RDA5981 flash upload failed");
	http_setup(request, httpMimeTypeJson);
	hprintf255(request, "{\"size\":%d}", size);
	poststr(request, NULL);
	return 0;
}

// The client frees the request after the final callback. Keep the URL,
// receive buffer and writer in that same allocation, including on retries.
typedef struct {
	httprequest_t request;
	flash_writer_t writer;
	int error;
	char url[OTA_URL_SIZE];
	char buffer[512];
} ota_download_t;

// The default TCP reader waits indefinitely in select(). Limit each idle
// interval on this connection without imposing a deadline on a slow OTA.
static int read_response(utils_network_pt net, char *buf, uint32_t len, uint32_t timeout_ms)
{
	int fd = net->handle;
	fd_set readers;
	struct timeval idle = { OTA_IDLE_SECONDS, 0 };

	(void)timeout_ms;
	if(!len || fd < LWIP_SOCKET_OFFSET || fd >= LWIP_SELECT_MAXNFDS)
		return -1;
	FD_ZERO(&readers);
	FD_SET(fd, &readers);
	if(select(fd + 1, &readers, NULL, NULL, &idle) <= 0)
		return -1;
	int n = recv(fd, buf, len, MSG_DONTWAIT);
	return n > 0 ? n : -1;
}

// A reset peer may make shutdown fail. The shared disconnect would then
// skip close and leak a socket on every failed update.
static int close_response(utils_network_pt net)
{
	int ret = lwip_close(net->handle);
	net->handle = 0;
	return ret;
}

// The HTTP parser expects the status line in its first read. Preserve any
// header or body bytes received with it and stream subsequent reads normally.
static int read_status(utils_network_pt net, char *buf, uint32_t len, uint32_t timeout_ms)
{
	uint32_t used = 0;
	while(used < len)
	{
		int n = read_response(net, buf + used, len - used, timeout_ms);
		if(n < 0)
			return -1;
		used += n;
		if(memchr(buf, '\n', used))
		{
			net->doRead = read_response;
			return used;
		}
	}
	return -1;
}

static int download_callback(httprequest_t *request)
{
	ota_download_t *download = (ota_download_t *)request;
	flash_writer_t *w = &download->writer;
	httpclient_data_t *data = &request->client_data;

	if(request->state == 0)
	{
		request->client.net.doRead = read_status;
		request->client.net.doDisconnect = close_response;
		return 0;
	}
	if(request->state == 1)
	{
		// Only the first callback can legitimately contain just HTTP headers.
		if(request->client.response_code != 200 || data->is_chunked ||
			!valid_size(data->response_content_len) ||
			(w->size && (!data->response_buf_filled || w->size != data->response_content_len)) ||
			data->response_buf_filled > data->response_buf_len)
			download->error = 400;
		if(!download->error)
		{
			w->size = data->response_content_len;
			download->error = write_data(w, data->response_buf, data->response_buf_filled);
			OTA_SetTotalBytes(w->received);
			if(!download->error)
			{
				// A rejected concurrent /api/ota POST may reset shared progress.
				// Restore verified bytes, excluding the deferred first page.
				unsigned int flashed = w->received == w->size ? w->received :
					w->received / FLASH_PAGE * FLASH_PAGE;
				int progress = flashed > FLASH_PAGE ? flashed - FLASH_PAGE : 0;
				taskENTER_CRITICAL();
				OTA_IncrementProgress(progress - OTA_GetProgress());
				taskEXIT_CRITICAL();
			}
		}
		return download->error;
	}
	// State 2 also follows connection errors, receive errors and early aborts.
	if(request->state != 2)
	{
		download->error = 400;
		return 1;
	}
	if(!download->error)
		download->error = finish_write(w);
	OTA_ResetProgress();
	if(download->error)
	{
		OTA_SetTotalBytes(0);
		ADDLOG_ERROR(LOG_FEATURE_OTA, "RDA OTA failed (%d) at %u bytes", download->error, w->received);
		release_writer();
		return 0;
	}

	CFG_IncrementOTACount();
	CFG_Save_IfThereArePendingChanges();
#if ENABLE_BL_SHARED
	if(DRV_IsMeasuringPower())
		BL09XX_SaveEmeteringStatistics();
#endif
	DRV_SavePowerMeterDriverStatistics();
	rtos_delay_milliseconds(1000);
	HAL_RebootModule();
	return 0;
}

int otarequest(const char *urlin)
{
	if(!urlin || !*urlin || strlen(urlin) >= OTA_URL_SIZE || !reserve_writer())
		return -1;
	ota_download_t *download = os_malloc(sizeof(*download));
	if(download)
	{
		memset(download, 0, sizeof(*download));
		strcpy(download->url, urlin);
		download->writer.start = OTA_START;
		httprequest_t *request = &download->request;
		request->flags = HTTPREQUEST_FLAG_FREE_SELFONDONE;
		request->client_data.response_buf = download->buffer;
		request->client_data.response_buf_len = sizeof(download->buffer) - 1;
		// Retain the GET headers used by KS's original OTA client.
		request->client_data.post_buf = "";
		request->client_data.post_content_type = "text/csv";
		request->data_callback = download_callback;
		request->port = 80;
		request->url = download->url;
		request->method = HTTPCLIENT_GET;
		request->timeout = OTA_IDLE_SECONDS * 1000;
		OTA_SetTotalBytes(0);
		OTA_ResetProgress();
		OTA_IncrementProgress(1);
		if(HTTPClient_Async_SendGeneric(request) == 0)
			return 0;
		OTA_ResetProgress();
		os_free(download);
	}
	release_writer();
	return -1;
}

#endif
