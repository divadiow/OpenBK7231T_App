#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The SDK lookup is the hardware boundary. Keep its full partition layout. */
typedef struct {
    unsigned int partition_owner;
    const char *partition_description;
    uint32_t partition_start_addr;
    uint32_t partition_length;
    uint32_t partition_options;
} bk_logic_partition_t;

enum { BK_PARTITION_OTA = 2 };
static bk_logic_partition_t partition;
static int missing;

bk_logic_partition_t *bk_flash_get_info(int which)
{
    if (which != BK_PARTITION_OTA) abort();
    return missing ? NULL : &partition;
}

/* This file is generated from the production C source by run_tests.py. */
#include "production_function.inc"

int main(int argc, char **argv)
{
    if (argc != 4) return 2;
    partition.partition_owner = 0;
    partition.partition_description = "ota";
    partition.partition_start_addr = (uint32_t)strtoul(argv[1], NULL, 0);
    partition.partition_length = (uint32_t)strtoul(argv[2], NULL, 0);
    partition.partition_options = 1;
    missing = strcmp(argv[3], "missing") == 0;
    printf("0x%x\n", HAL_Beken_OTAPartitionStart());
    return 0;
}
