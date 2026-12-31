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

int HAL_Configuration_ReadConfigMemory(void* target, int dataLen)
{
	InitEasyFlashIfNeeded();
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
