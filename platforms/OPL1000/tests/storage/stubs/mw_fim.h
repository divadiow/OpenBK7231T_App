#ifndef TEST_MW_FIM_H
#define TEST_MW_FIM_H
#include <stdint.h>
#define MW_FIM_OK 1
#define MW_FIM_FAIL 0
typedef struct { uint32_t ulFileId; uint16_t uwRecordMax, uwDataSize; uint8_t *pubDefaultValue; uint32_t *pulDataAddr; } T_MwFimFileInfo;
typedef struct { uint32_t ulBaseAddr, ulBlockSize, ulBlockNum; uint8_t *pubVersionTable; } T_MwFimZoneInfo;
uint8_t MwFim_FileRead(uint32_t, uint16_t, uint16_t, uint8_t *);
uint8_t MwFim_FileWrite(uint32_t, uint16_t, uint16_t, uint8_t *);
uint8_t MwFim_ZoneInfoUpdate(uint32_t, T_MwFimZoneInfo *);
uint8_t MwFim_GroupInfoUpdate(uint32_t, uint32_t, T_MwFimFileInfo *);
uint8_t MwFim_GroupVersionUpdate(uint32_t, uint32_t, uint8_t);
#endif
