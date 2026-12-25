#if PLATFORM_OPL1000

#include <stddef.h>
#include <stdint.h>

#include "mw_fim_default.h"
#include "../hal_flashVars.h"
#include "hal_fim_config_opl1000.h"

static uint32_t s_OpenOPL1000CfgAddr[OPENOPL1000_FIM_CFG_RECORDS];
static uint32_t s_OpenOPL1000FlashVarsAddr[OPENOPL1000_FIM_FLASHVARS_RECORDS];

const T_MwFimFileInfo g_OpenOPL1000FimGroupTable11[] =
{
    {OPENOPL1000_FIM_CFG_FILE_ID, OPENOPL1000_FIM_CFG_RECORDS, OPENOPL1000_FIM_CFG_SIZE, NULL, s_OpenOPL1000CfgAddr},
    {OPENOPL1000_FIM_FLASHVARS_FILE_ID, OPENOPL1000_FIM_FLASHVARS_RECORDS, OPENOPL1000_FIM_FLASHVARS_SIZE, NULL, s_OpenOPL1000FlashVarsAddr},
    {0xFFFFFFFF, 0x00, 0x00, NULL, NULL}
};

/* Both application records share a swap sector. APS_PATCH mutates the
 * address table before committing its group header. On an I/O error it
 * can leave a replacement marker, a partial sector, or a committed new
 * group. Reparse on cold boot before allowing another write to either file.
 * Contention before entering the SDK is retryable. */
enum { FIM_IDLE, FIM_BUSY, FIM_FAULT };
static uint8_t oplFimState;

int OpenOPL1000_FimFault(void)
{
    return __atomic_load_n(&oplFimState, __ATOMIC_ACQUIRE) == FIM_FAULT;
}

/* Block new application saves while the HTTP task owns the update.
 * Busy saves keep their dirty state for the normal retry path. */
int OpenOPL1000_FimBeginOTA(void)
{
    uint8_t idle = FIM_IDLE;
    return __atomic_compare_exchange_n(&oplFimState, &idle, FIM_BUSY, 0,
                                       __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

void OpenOPL1000_FimEndOTA(void)
{
    __atomic_store_n(&oplFimState, FIM_IDLE, __ATOMIC_RELEASE);
}

int OpenOPL1000_FimRead(uint32_t id, uint16_t size, uint8_t *data)
{
    /* Both files are read once at boot before writes or worker startup. */
    uint8_t idle = FIM_IDLE;
    if (!__atomic_compare_exchange_n(&oplFimState, &idle, FIM_BUSY, 0,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return MW_FIM_FAIL;
    int status = MwFim_FileRead(id, 0, size, data);
    __atomic_store_n(&oplFimState, FIM_IDLE, __ATOMIC_RELEASE);
    return status;
}

int OpenOPL1000_FimWrite(uint32_t id, uint16_t size, uint8_t *data)
{
    uint8_t idle = FIM_IDLE;
    if (!__atomic_compare_exchange_n(&oplFimState, &idle, FIM_BUSY, 0,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return MW_FIM_FAIL;
    int status = MwFim_FileWrite(id, 0, size, data);
    __atomic_store_n(&oplFimState, status == MW_FIM_OK ? FIM_IDLE : FIM_FAULT,
                     __ATOMIC_RELEASE);
    return status;
}

void OpenOPL1000_FimRegister(void)
{
    T_MwFimZoneInfo zone =
    {
        OPENOPL1000_FIM_ZONE_BASE_ADDR,
        OPENOPL1000_FIM_ZONE_BLOCK_SIZE,
        OPENOPL1000_FIM_ZONE_BLOCK_NUM,
        g_ubaMwFimVersionTable[1]
    };

    MwFim_ZoneInfoUpdate(1, &zone);
    MwFim_GroupInfoUpdate(1, 1, (T_MwFimFileInfo *)g_OpenOPL1000FimGroupTable11);
    MwFim_GroupVersionUpdate(1, 1, OPENOPL1000_FIM_CFG_VERSION);
}

#endif
