/*
 * Host fixture for the pinned SDK FIM implementation. Only the flash and RTOS
 * boundaries are replaced; mw_fim.c itself is compiled from the SDK checkout.
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define RET_DATA
#include "mw_fim.h"
#include "mw_fim_default.h"
#include "mw_fim_internal.h"
#include "hal_flash.h"
#include "cmsis_os.h"

#define TEST_ZONE 1u
#define TEST_BASE 0xB0000u
#define TEST_BLOCK_SIZE 0x1000u
#define TEST_BLOCKS 3u
#define TEST_FILE_ID ((TEST_ZONE << 24) | (1u << 16) | 1u)
#ifdef TEST_APS_PATCH
#define DATA_SIZE 3584u
static uint32_t vars_addr[1];
#else
#define DATA_SIZE 128u
#endif
#define FLASH_SIZE (TEST_BLOCK_SIZE * TEST_BLOCKS)

/* Kept intact across simulated FIM cold boots, as external NOR would be. */
static uint8_t nor[FLASH_SIZE];
static uint32_t fail_program_call;
static uint32_t program_calls;
static uint32_t fail_erase_call;
static uint32_t erase_calls;
static uint32_t cut_after_program_bytes;

uint8_t g_ubaMwFimVersionTable[MW_FIM_ZONE_MAX][MW_FIM_GROUP_MAX];
T_MwFimZoneInfo g_taMwFimZoneInfoTable[MW_FIM_ZONE_MAX];
T_MwFimFileInfo *g_ptaMwFimGroupInfoTable[MW_FIM_ZONE_MAX][MW_FIM_GROUP_MAX];

static uint32_t file_addr[1];
static T_MwFimFileInfo swap_files[] = {{0xFFFFFFFFu, 0, 0, NULL, NULL}};
static T_MwFimFileInfo data_files[] = {
    {TEST_FILE_ID, 1, DATA_SIZE, NULL, file_addr},
#ifdef TEST_APS_PATCH
    {TEST_FILE_ID + 1, 1, 80, NULL, vars_addr},
#endif
    {0xFFFFFFFFu, 0, 0, NULL, NULL}
};
static T_MwFimFileInfo empty_files[] = {{0xFFFFFFFFu, 0, 0, NULL, NULL}};
static uint8_t versions[MW_FIM_GROUP_MAX];

static size_t flash_offset(uint32_t addr, uint32_t size)
{
    assert(addr >= TEST_BASE);
    size_t off = (size_t)(addr - TEST_BASE);
    assert(off <= FLASH_SIZE && size <= FLASH_SIZE - off);
    return off;
}

uint8_t Hal_Flash_Check(uint8_t spi) { assert(spi == SPI_IDX_0); return SUPPORTED_FLASH; }
uint8_t Hal_Flash_AddrRead(uint8_t spi, uint32_t addr, uint32_t offset, uint32_t size, uint8_t *dst)
{
    assert(spi == SPI_IDX_0);
    memcpy(dst, nor + flash_offset(addr + offset, size), size);
    return 0;
}
uint8_t Hal_Flash_AddrProgram(uint8_t spi, uint32_t addr, uint32_t offset, uint32_t size, uint8_t *src)
{
    assert(spi == SPI_IDX_0);
    size_t off = flash_offset(addr + offset, size);
    ++program_calls;
    if (fail_program_call == program_calls) {
        uint32_t n = cut_after_program_bytes < size ? cut_after_program_bytes : size;
        for (uint32_t i = 0; i < n; ++i) nor[off + i] &= src[i];
        return 1;
    }
    for (uint32_t i = 0; i < size; ++i) {
        if ((nor[off + i] & src[i]) != src[i]) return 1;
        nor[off + i] &= src[i];
    }
    return 0;
}
uint8_t Hal_Flash_4KSectorAddrErase(uint8_t spi, uint32_t addr)
{
    assert(spi == SPI_IDX_0);
    size_t off = flash_offset(addr, TEST_BLOCK_SIZE);
    ++erase_calls;
    if (fail_erase_call == erase_calls) return 1;
    memset(nor + off, 0xFF, TEST_BLOCK_SIZE);
    return 0;
}

static int semaphore_token;
osSemaphoreId osSemaphoreCreate(const osSemaphoreDef_t *def, int32_t count)
{ (void)def; assert(count == 1); return &semaphore_token; }
int32_t osSemaphoreWait(osSemaphoreId semaphore, uint32_t timeout)
{ assert(semaphore == &semaphore_token && timeout == osWaitForever); return 1; }
int32_t osSemaphoreRelease(osSemaphoreId semaphore)
{ assert(semaphore == &semaphore_token); return 1; }
int Boot_CheckWarmBoot(void) { return 0; }

#include "mw_fim.c"
#ifdef TEST_APS_PATCH
#include "mw_fim_patch.c"
#endif

static void cold_boot(void)
{
    memset(g_taMwFimZoneInfoTable, 0, sizeof(g_taMwFimZoneInfoTable));
    memset(g_ptaMwFimGroupInfoTable, 0, sizeof(g_ptaMwFimGroupInfoTable));
    memset(versions, 0, sizeof(versions));
    versions[0] = versions[1] = versions[2] = 1;
    T_MwFimZoneInfo zone = {TEST_BASE, TEST_BLOCK_SIZE, TEST_BLOCKS, versions};
    MwFim_PreInitCold();
#ifdef TEST_APS_PATCH
    MwFim_PreInit_patch();
#endif
    assert(MwFim_ZoneInfoUpdate(TEST_ZONE, &zone) == MW_FIM_OK);
    assert(MwFim_GroupInfoUpdate(TEST_ZONE, 0, swap_files) == MW_FIM_OK);
    assert(MwFim_GroupInfoUpdate(TEST_ZONE, 1, data_files) == MW_FIM_OK);
    assert(MwFim_GroupInfoUpdate(TEST_ZONE, 2, empty_files) == MW_FIM_OK);
    MwFim_GroupSizeCheck();
    MwFim_GroupStatusFill();
    MwFim_GroupBlockParser();
#ifdef TEST_APS_PATCH
    MwFim_FileDataDefaultFill();
#endif
    g_tMwFimSemaphoreId = osSemaphoreCreate(NULL, 1);
    g_ubMwFimInit = 1;
}

static void write_value(uint8_t value)
{
    uint8_t data[DATA_SIZE];
    memset(data, value, sizeof(data));
    assert(MwFim_FileWrite(TEST_FILE_ID, 0, sizeof(data), data) == MW_FIM_OK);
}

static uint8_t read_value(void)
{
    uint8_t data[DATA_SIZE];
    assert(MwFim_FileRead(TEST_FILE_ID, 0, sizeof(data), data) == MW_FIM_OK);
    for (size_t i = 1; i < sizeof(data); ++i) assert(data[i] == data[0]);
    return data[0];
}

#ifdef TEST_APS_PATCH
static void check_pair(uint8_t value)
{
    uint8_t vars[80];
    assert(read_value() == value);
    assert(MwFim_FileRead(TEST_FILE_ID+1, 0, sizeof(vars), vars) == MW_FIM_OK);
    for (size_t i = 0; i < sizeof(vars); ++i) assert(vars[i] == 0x42);
}

int main(void)
{
    uint8_t vars[80], next[DATA_SIZE];
    memset(nor, 0xff, sizeof(nor));
    memset(vars, 0x42, sizeof(vars));
    memset(next, 0x75, sizeof(next));
    cold_boot();
    assert(MwFim_FileWrite(TEST_FILE_ID+1, 0, sizeof(vars), vars) == MW_FIM_OK);
    for (unsigned i = 0; i < 1000; i++) {
        write_value((uint8_t)i);
        cold_boot();
        check_pair((uint8_t)i);
    }
    /* Each config replacement commits its group header last. */
    for (unsigned i = 1; i <= 6; i++) {
        fail_program_call = program_calls + i;
        cut_after_program_bytes = 5;
        assert(MwFim_FileWrite(TEST_FILE_ID, 0, sizeof(next), next) == MW_FIM_FAIL);
        if (i <= 2) assert(file_addr[0] == MW_FIM_SWAP_DATA_REPLACE);
        fail_program_call = 0;
        cold_boot();
        check_pair((uint8_t)999);
    }
    write_value(0x75);
    cold_boot();
    check_pair(0x75);
    fail_erase_call = erase_calls + 1;
    memset(next, 0x43, sizeof(next));
    assert(MwFim_FileWrite(TEST_FILE_ID, 0, sizeof(next), next) == MW_FIM_FAIL);
    fail_erase_call = 0;
    cold_boot();
    check_pair(0x43); /* reported failure after metadata commit */
    write_value(0x55);
    cold_boot();
    check_pair(0x55);
    puts("SDK patch 3584+80 rotation, reboot and interrupted swaps passed");
    return 0;
}
#else
static void fresh_near_full(void)
{
    memset(nor, 0xFF, sizeof(nor));
    fail_program_call = fail_erase_call = 0;
    program_calls = erase_calls = 0;
    cold_boot();
    write_value(0x31);
    while (g_taMwFimGroupStatusTable[TEST_ZONE][1].ulFreeOffset
           + sizeof(T_MwFimFileHeader) + DATA_SIZE <= TEST_BLOCK_SIZE)
        write_value((uint8_t)(read_value() + 1u));
}

static void cut_swap_at(uint32_t operation)
{
    fresh_near_full();
    uint8_t old = read_value();
    fail_program_call = program_calls + operation;
    cut_after_program_bytes = operation == 1 || operation == 4 || operation == 6 ? 5 : 31;
    uint8_t next[DATA_SIZE];
    memset(next, (uint8_t)(old + 1u), sizeof(next));
    assert(MwFim_FileWrite(TEST_FILE_ID, 0, sizeof(next), next) == MW_FIM_FAIL);
    fail_program_call = 0;
    cold_boot();
    assert(read_value() == old);
}

int main(void)
{
    memset(nor, 0xFF, sizeof(nor));
    cold_boot();
    write_value(0x10);
    assert(read_value() == 0x10);

    /* Fill the append-only group and force repeated group swaps/rotation. */
    for (uint8_t i = 0; i < 90; ++i) write_value((uint8_t)(0x20u + i));
    assert(read_value() == (uint8_t)(0x20u + 89u));
    cold_boot();
    assert(read_value() == (uint8_t)(0x20u + 89u));
    assert(erase_calls > 3);

    /* Cuts in data/header append preserve the previously committed record. */
    memset(nor, 0xFF, sizeof(nor));
    fail_program_call = fail_erase_call = 0;
    program_calls = erase_calls = 0;
    cold_boot();
    write_value(0x51);
    fail_program_call = program_calls + 1;
    cut_after_program_bytes = 47;
    uint8_t incomplete[DATA_SIZE];
    memset(incomplete, 0x52, sizeof(incomplete));
    assert(MwFim_FileWrite(TEST_FILE_ID, 0, sizeof(incomplete), incomplete) == MW_FIM_FAIL);
    fail_program_call = 0;
    cold_boot();
    assert(read_value() == 0x51);

    fresh_near_full();
    uint8_t prior = read_value();
    fail_program_call = program_calls + 2; /* cut while copying swap data */
    cut_after_program_bytes = 39;
    memset(incomplete, (uint8_t)(prior + 1u), sizeof(incomplete));
    assert(MwFim_FileWrite(TEST_FILE_ID, 0, sizeof(incomplete), incomplete) == MW_FIM_FAIL);
    fail_program_call = 0;
    cold_boot();
    assert(read_value() == prior);

    /* Exercise each write boundary in the swap and subsequent append. */
    for (uint32_t op = 1; op <= 6; ++op) cut_swap_at(op);

    /* SDK ignores the erase result after committing the replacement block. */
    fresh_near_full();
    prior = read_value();
    fail_erase_call = erase_calls + 1;
    memset(incomplete, (uint8_t)(prior + 1u), sizeof(incomplete));
    assert(MwFim_FileWrite(TEST_FILE_ID, 0, sizeof(incomplete), incomplete) == MW_FIM_OK);
    fail_erase_call = 0;
    cold_boot();
    assert(read_value() == (uint8_t)(prior + 1u));

    /* A bad newest file header makes boot recover the preceding record. */
    uint8_t before_corrupt = read_value();
    write_value(0xE1);
    assert(read_value() == 0xE1);
    nor[flash_offset(file_addr[0] - sizeof(T_MwFimFileHeader), 1)] = 0;
    cold_boot();
    assert(read_value() == before_corrupt);

    puts("SDK FIM rotation and corrupt-newest checks passed");
    return 0;
}
#endif
