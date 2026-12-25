#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define PLATFORM_OPL1000 1
#define __NEW_COMMON_H__
#define __HALK_FLASH_VARS_H__
typedef unsigned char byte;
#define MAX_RETAIN_CHANNELS 12
typedef struct {
    float TotalConsumption, TodayConsumpion, YesterdayConsumption;
    int32_t save_counter;
    float ConsumptionHistory[2];
    int64_t ConsumptionResetTime;
    unsigned char reseved[3];
    char actual_mday;
} ENERGY_METERING_DATA;
typedef struct { float Import, Export; } ENERGY_DATA;
typedef enum { ENERGY_CHANNEL_A = 0, ENERGY_CHANNEL_B = 1 } ENERGY_CHANNEL;
typedef struct {
    unsigned short boot_count, boot_success_count;
    short savedValues[MAX_RETAIN_CHANNELS];
    ENERGY_METERING_DATA emetering;
    unsigned char rgb[3], len;
} FLASH_VARS_STRUCTURE;

#include "mw_fim.h"
#include "mw_fim_default.h"
#include "../../../../src/hal/opl1000/hal_fim_config_opl1000.h"
uint8_t g_ubaMwFimVersionTable[MW_FIM_ZONE_MAX][MW_FIM_GROUP_MAX];

static int read_result, write_result;
static uint32_t read_id, write_id;
static uint16_t read_size, write_size;
static uint8_t persisted[3584];
static uint8_t persisted_vars[sizeof(FLASH_VARS_STRUCTURE)];
static int write_calls;
static int zone_calls, group_calls, version_calls;
static T_MwFimZoneInfo registered_zone;

uint8_t MwFim_FileRead(uint32_t id, uint16_t rec, uint16_t size, uint8_t *dst)
{
    assert(rec == 0);
    read_id = id;
    read_size = size;
    if (read_result == MW_FIM_OK)
    {
        const uint8_t *stored = id == OPENOPL1000_FIM_FLASHVARS_FILE_ID ? persisted_vars : persisted;
        memcpy(dst, stored, size);
    }
    return (uint8_t)read_result;
}
uint8_t MwFim_FileWrite(uint32_t id, uint16_t rec, uint16_t size, uint8_t *src)
{
    assert(rec == 0);
    write_calls++;
    write_id = id;
    write_size = size;
    if (write_result == MW_FIM_OK)
    {
        uint8_t *stored = id == OPENOPL1000_FIM_FLASHVARS_FILE_ID ? persisted_vars : persisted;
        memcpy(stored, src, size);
    }
    return (uint8_t)write_result;
}
uint8_t MwFim_ZoneInfoUpdate(uint32_t zone, T_MwFimZoneInfo *info)
{
    assert(zone == 1);
    registered_zone = *info;
    zone_calls++;
    return MW_FIM_OK;
}
uint8_t MwFim_GroupInfoUpdate(uint32_t zone, uint32_t group, T_MwFimFileInfo *info)
{
    assert(zone == 1 && group == 1);
    assert(info[0].ulFileId == OPENOPL1000_FIM_CFG_FILE_ID);
    assert(info[1].ulFileId == OPENOPL1000_FIM_FLASHVARS_FILE_ID);
    assert(info[2].ulFileId == 0xFFFFFFFF);
    group_calls++;
    return MW_FIM_OK;
}
uint8_t MwFim_GroupVersionUpdate(uint32_t zone, uint32_t group, uint8_t version)
{
    assert(zone == 1 && group == 1);
    assert(version == OPENOPL1000_FIM_CFG_VERSION);
    version_calls++;
    return MW_FIM_OK;
}

#include "../../../../src/hal/opl1000/hal_fim_config_opl1000.c"
#include "../../../../src/hal/opl1000/hal_flashConfig_opl1000.c"
#include "../../../../src/hal/opl1000/hal_flashVars_opl1000.c"

int main(void)
{
    uint8_t cfg[sizeof(mainConfig_t)], before[sizeof(mainConfig_t)];
    memset(cfg, 0x5A, sizeof(cfg));
    memcpy(before, cfg, sizeof(cfg));

    OpenOPL1000_FimRegister();
    assert(zone_calls == 1 && group_calls == 1 && version_calls == 1);
    assert(registered_zone.ulBaseAddr == 0xb0000);
    assert(registered_zone.ulBlockSize == 0x1000);
    assert(registered_zone.ulBlockNum == 3);
    assert(g_OpenOPL1000FimGroupTable11[0].uwDataSize == sizeof(mainConfig_t));
    assert(g_OpenOPL1000FimGroupTable11[1].uwDataSize == sizeof(FLASH_VARS_STRUCTURE));
    assert(sizeof(mainConfig_t) == 3584);
    assert(sizeof(FLASH_VARS_STRUCTURE) == 80);
    assert(sizeof(mainConfig_t) + sizeof(FLASH_VARS_STRUCTURE) + 2 * 12 + 12 <= 0x1000);

    assert(HAL_Configuration_ReadConfigMemory(NULL, sizeof(cfg)) == 0);
    assert(HAL_Configuration_ReadConfigMemory(cfg, 0) == 0);
    assert(memcmp(cfg, before, sizeof(cfg)) == 0);
    assert(HAL_Configuration_ReadConfigMemory(cfg, sizeof(cfg) - 1) == 0);
    for (size_t i = 0; i < sizeof(cfg) - 1; ++i) assert(cfg[i] == 0);
    assert(cfg[sizeof(cfg) - 1] == before[sizeof(cfg) - 1]);

    read_result = MW_FIM_OK;
    for (size_t i = 0; i < sizeof(persisted); ++i) persisted[i] = (uint8_t)(i * 37u);
    assert(HAL_Configuration_ReadConfigMemory(cfg, sizeof(cfg)) == sizeof(cfg));
    assert(read_id == OPENOPL1000_FIM_CFG_FILE_ID && read_size == sizeof(cfg));
    assert(memcmp(cfg, persisted, sizeof(cfg)) == 0);

    memset(cfg, 0xA6, sizeof(cfg));
    write_result = MW_FIM_OK;
    assert(HAL_Configuration_SaveConfigMemory(cfg, sizeof(cfg)) == sizeof(cfg));
    assert(write_id == OPENOPL1000_FIM_CFG_FILE_ID && write_size == sizeof(cfg));
    assert(memcmp(cfg, persisted, sizeof(cfg)) == 0);
    assert(HAL_Configuration_SaveConfigMemory(NULL, sizeof(cfg)) == 0);
    assert(HAL_Configuration_SaveConfigMemory(cfg, sizeof(cfg) + 1) == 0);
    write_result = MW_FIM_FAIL;
    memset(persisted, 0x3C, sizeof(persisted));
    assert(HAL_Configuration_SaveConfigMemory(cfg, sizeof(cfg)) == 0);
    for (size_t i = 0; i < sizeof(persisted); ++i) assert(persisted[i] == 0x3C);

    memset(cfg, 0x77, sizeof(cfg));
    read_result = MW_FIM_FAIL;
    assert(HAL_Configuration_ReadConfigMemory(cfg, sizeof(cfg)) == 0);
    for (size_t i = 0; i < sizeof(cfg); ++i) assert(cfg[i] == 0);

    memset(cfg, 0, sizeof(cfg));
    assert(beken_hal_flash_read(0, cfg, sizeof(cfg)) == -1);
    for (size_t i = 0; i < sizeof(cfg); ++i) assert(cfg[i] == 0);
    assert(beken_hal_flash_read(0, NULL, sizeof(cfg)) == -1);

    assert(OpenOPL1000_FimFault());
    HAL_FlashVars_SaveChannel(0, 43);
    assert(write_calls == 2);
    oplFimState = FIM_IDLE; /* simulate cold reinitialization */

    /* A failed changed-value write must remain retryable on an identical call. */
    read_result = MW_FIM_FAIL;
    write_result = MW_FIM_FAIL;
    HAL_FlashVars_SaveChannel(0, 42);
    assert(write_calls == 3);
    oplFimState = FIM_IDLE; /* model recovery before checking dirty tracking */
    write_result = MW_FIM_OK;
    HAL_FlashVars_SaveChannel(0, 42);
    assert(write_calls == 4);
    assert(HAL_FlashVars_GetChannelValue(0) == 42);
    assert(((FLASH_VARS_STRUCTURE *)persisted_vars)->savedValues[0] == 42);

    write_result = MW_FIM_FAIL;
    HAL_FlashVars_SaveLED(1, 22, 33, 1, 2, 3, 1);
    assert(write_calls == 5);
    oplFimState = FIM_IDLE;
    write_result = MW_FIM_OK;
    HAL_FlashVars_SaveLED(1, 22, 33, 1, 2, 3, 1);
    assert(write_calls == 6);
    assert(((FLASH_VARS_STRUCTURE *)persisted_vars)->rgb[2] == 3);

    int calls = write_calls;
    HAL_FlashVars_IncreaseBootCount();
    assert(write_calls == calls);
    OpenOPL1000_CommitBootCount();
    assert(((FLASH_VARS_STRUCTURE *)persisted_vars)->boot_count == 1);
    HAL_FlashVars_SaveBootComplete();
    assert(((FLASH_VARS_STRUCTURE *)persisted_vars)->boot_success_count == 1);

    puts("OPL1000 FIM config HAL tests passed");
    return 0;
}
