#if PLATFORM_OPL1000

#include <stdio.h>
#include <string.h>
#include "../hal_ota.h"
#include "../../httpserver/new_http.h"
#include "../../logging/logging.h"

#include "../../new_common.h"
#include "../../new_cfg.h"
#include "../hal_generic.h"
#include "hal_fim_config_opl1000.h"
#include "FreeRTOS.h"
#include "task.h"
#include "lwip/sockets.h"
#include "hal_flash.h"
#include "mw_ota.h"

extern const char oplIdentity[32];
extern int8_t g_bMwOtaImageIdx;
extern T_MwOtaFlashHeader g_tMwOtaCurrentHeaderInfo;
extern void OPL_BeginResponse(void);

static TickType_t started;
static int slotReady(void)
{
    return !OpenOPL1000_FimFault() && !g_cfg_pendingChanges &&
        (TickType_t)(xTaskGetTickCount()-started) < 180u * configTICK_RATE_HZ;
}

static int slotRead(uint32_t addr, uint8_t *buf, unsigned n)
{
    HAL_Run_WDT();
    return Hal_Flash_AddrRead(SPI_IDX_0,addr,0,n,buf) == 0;
}

static int slotErase(uint32_t addr)
{
    HAL_Run_WDT();
    vTaskDelay(1);
    return slotReady() && Hal_Flash_4KSectorAddrErase(SPI_IDX_0,addr) == 0;
}

static int slotProgram(uint32_t addr, uint8_t *buf, unsigned n)
{
    HAL_Run_WDT();
    return Hal_Flash_AddrProgram(SPI_IDX_0,addr,0,n,buf) == 0;
}

static void slotProgress(unsigned n)
{
    OTA_IncrementProgress(n);
}

static int slotInput(void *ctx, uint8_t *buf, unsigned n)
{
    http_request_t *r = ctx;
    unsigned k = (unsigned)r->bodylen < n ? (unsigned)r->bodylen : n;
    if (k) {
        memcpy(buf,r->bodystart,k);
        r->bodystart += k;
        r->bodylen -= k;
    }
    while (k < n) {
        if (!slotReady()) return 0;
        HAL_Run_WDT();
        int got = recv(r->fd,buf+k,n-k,0);
        if (got <= 0 || (unsigned)got > n-k) return 0;
        k += got;
    }
    return 1;
}

#include "../../../platforms/OPL1000/ota_slot.h"

/* The synchronous HTTP task owns the request and the reply buffer. Reuse
 * one page of the reply until the final status is ready to send. */
__attribute__((noinline)) int OPL_ReceiveOTA(http_request_t *r)
{
    static int committed;
    int result = OTA_BUSY;
    if (!committed && OTA_GetProgress() == -1 && r->replymaxlen >= (int)PAGE &&
        r->fd >= 0 && r->bodylen >= 0 && r->contentLength >= 32 &&
        r->bodylen <= r->contentLength && r->contentLength <= (int)SLOT_SIZE+32 &&
        Hal_Flash_AddrRead && Hal_Flash_AddrProgram && Hal_Flash_4KSectorAddrErase) {
        started = xTaskGetTickCount();
        if (slotReady() && OpenOPL1000_FimBeginOTA()) {
            OTA_SetTotalBytes(r->contentLength-32);
            OTA_IncrementProgress(1);
            result = installSlot(g_bMwOtaImageIdx,&g_tMwOtaCurrentHeaderInfo,
                                 r->contentLength,(uint8_t *)r->reply,r);
            committed = result == OTA_OK || result == OTA_COMMIT_UNKNOWN;
            OpenOPL1000_FimEndOTA();
            OTA_ResetProgress();
            OTA_SetTotalBytes(0);
        }
    }
    OPL_BeginResponse();
    poststr(r,result == OTA_OK ? "HTTP/1.1 200 OK\r\n" : "HTTP/1.1 400 OTA failed\r\n");
    poststr(r,"Connection: close\r\nContent-Type: text/plain\r\n\r\n");
    if (result == OTA_OK) {
        poststr(r,"Verified. Rebooting.");
        RESET_ScheduleModuleReset(3);
    } else if (committed) {
        poststr(r,"Restart and check the running version before retrying.");
    } else {
        static const char *const reason[] = {
            "Verified", "Wrong OTA package", "Running layout or image mismatch",
            "Flash operation failed", "Upload interrupted or timed out",
            "Image verification failed", "Check running version",
            "Busy or storage fault. Check pending saves."
        };
        poststr(r,reason[result]);
    }
    poststr(r,NULL);
    extern void OPL_ReportMemory(const char *);
    OPL_ReportMemory("ota");
    return 0;
}

int otarequest(const char *urlin)
{
    (void)urlin;
    return -1;
}

int HAL_FlashRead(char *buffer, int readlen, int startaddr)
{
    (void)startaddr;
    (void)buffer;
    (void)readlen;
    /* No flash read implementation. Never return synthetic erased data. */
    return -1;
}

int http_rest_post_flash(http_request_t* request, int startaddr, int maxaddr)
{
    (void)request;
    (void)startaddr;
    (void)maxaddr;
    ADDLOG_ERROR(LOG_FEATURE_OTA, "Raw flash writes disabled");
    return -1;
}

#endif
