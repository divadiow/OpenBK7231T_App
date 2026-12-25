#if PLATFORM_OPL1000

#include <stdio.h>
#include <string.h>
#include "../hal_ota.h"
#include "../../httpserver/new_http.h"
#include "../../logging/logging.h"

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
    ADDLOG_ERROR(LOG_FEATURE_OTA, "OTA flash write is not implemented yet");
    return -1;
}

#endif
