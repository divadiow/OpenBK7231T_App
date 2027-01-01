#if PLATFORM_RDA5981 || PLATFORM_RDA5981_ALT

#include "../hal_flashConfig.h"
#include <easyflash.h>

static int g_easyFlash_Ready = 0;
void InitEasyFlashIfNeeded()
{
	if(g_easyFlash_Ready == 0)
	{
#if PLATFORM_RDA5981_ALT
		g_easyFlash_Ready = easyflash_init() == EF_NO_ERR;
#else
		easyflash_init();
		g_easyFlash_Ready = 1;
#endif
	}
}

#if PLATFORM_RDA5981_ALT
// The outer lock orders snapshots as well as writes. EasyFlash takes
// this recursive mutex again inside ef_set_env_blob().
int HAL_RDA5981_LockConfig(void)
{
	InitEasyFlashIfNeeded();
	if (!g_easyFlash_Ready) return 0;
	ef_port_env_lock();
	return 1;
}

void HAL_RDA5981_UnlockConfig(void)
{
	ef_port_env_unlock();
}
#endif

int HAL_Configuration_ReadConfigMemory(void* target, int dataLen)
{
	InitEasyFlashIfNeeded();
#if PLATFORM_RDA5981_ALT
	if (!g_easyFlash_Ready) return -1;
#endif
	return ef_get_env_blob("ObkCfg", target, dataLen, NULL);
}

int HAL_Configuration_SaveConfigMemory(void* src, int dataLen)
{
	InitEasyFlashIfNeeded();
#if PLATFORM_RDA5981_ALT
	return g_easyFlash_Ready && ef_set_env_blob("ObkCfg", src, dataLen) == EF_NO_ERR;
#else
	ef_set_env_blob("ObkCfg", src, dataLen);
	return 1;
#endif
}

#endif // PLATFORM_RDA5981
