#pragma once
#include "../../littlefs/lfs.h"

int RDA_LFS_Lock(const struct lfs_config *c);
int RDA_LFS_Unlock(const struct lfs_config *c);
int RDA_LFS_Read(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, void *dst, lfs_size_t len);
int RDA_LFS_Write(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, const void *src, lfs_size_t len);
int RDA_LFS_Erase(const struct lfs_config *c, lfs_block_t block);
