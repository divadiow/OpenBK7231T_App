#ifndef HAL_FIM_CONFIG_OPL1000_H
#define HAL_FIM_CONFIG_OPL1000_H

#if PLATFORM_OPL1000

#include "mw_fim.h"
#include "new_pins.h"
#include "../hal_flashVars.h"

#define OPENOPL1000_FIM_ZONE_BASE_ADDR  0x000B0000
#define OPENOPL1000_FIM_ZONE_BLOCK_SIZE 0x1000
#define OPENOPL1000_FIM_ZONE_BLOCK_NUM  3

#define OPENOPL1000_FIM_CFG_FILE_ID     0x01010001
#define OPENOPL1000_FIM_CFG_RECORDS     1
#define OPENOPL1000_FIM_CFG_SIZE        sizeof(mainConfig_t)
#define OPENOPL1000_FIM_CFG_VERSION     0x01

#define OPENOPL1000_FIM_FLASHVARS_FILE_ID 0x01010002
#define OPENOPL1000_FIM_FLASHVARS_RECORDS 1
#define OPENOPL1000_FIM_FLASHVARS_SIZE    sizeof(FLASH_VARS_STRUCTURE)

/* The SDK FIM format uses a 12-byte group header and 12-byte file headers.
 * Keep both current records within one 4 KiB group block and its uint16 size
 * fields. A third record or a larger config needs a layout change. */
typedef char OpenOPL1000FimRecordSizesFit[
    (sizeof(mainConfig_t) <= 0xFFFF && sizeof(FLASH_VARS_STRUCTURE) <= 0xFFFF) ? 1 : -1];
typedef char OpenOPL1000FimGroupFits[
    (sizeof(mainConfig_t) + sizeof(FLASH_VARS_STRUCTURE) + 12 + 2 * 12 <= OPENOPL1000_FIM_ZONE_BLOCK_SIZE) ? 1 : -1];

extern const T_MwFimFileInfo g_OpenOPL1000FimGroupTable11[];

void OpenOPL1000_FimRegister(void);
int OpenOPL1000_FimWrite(uint32_t id, uint16_t size, uint8_t *data);
int OpenOPL1000_FimFault(void);
int OpenOPL1000_FimBeginOTA(void);
void OpenOPL1000_FimEndOTA(void);
int OpenOPL1000_FimRead(uint32_t id, uint16_t size, uint8_t *data);

#endif

#endif
