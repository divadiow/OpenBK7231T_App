#if defined(PLATFORM_RDA5981) || defined(PLATFORM_RDA5981_ALT)

#include "../../new_common.h"
#include "../hal_flashVars.h"
#include "../../logging/logging.h"
#include <easyflash.h>

FLASH_VARS_STRUCTURE flash_vars;
static int g_loaded = 0;

#define KV_KEY_FLASH_VARS "OBK_FV"
#define SAVE_CHANGE_IF_REQUIRED_AND_COUNT(target, source, counter) \
	if((target) != (source)) { \
		(target) = (source); \
		counter++; \
	}

#if PLATFORM_RDA5981_ALT
#include "../hal_flashConfig.h"
#else
extern void InitEasyFlashIfNeeded();
#endif

static int ReadFlashVars(void* target, int dataLen)
{
#if PLATFORM_RDA5981_ALT
	if (!HAL_RDA5981_LockConfig()) return 0;
#else
	InitEasyFlashIfNeeded();
#endif
	int readLen;
	ADDLOG_DEBUG(LOG_FEATURE_CFG, "ReadFlashVars: will read %d bytes", dataLen);
	readLen = ef_get_env_blob(KV_KEY_FLASH_VARS, target, dataLen, NULL);
	ADDLOG_DEBUG(LOG_FEATURE_CFG, "ReadFlashVars: really loaded %d bytes", readLen);
	g_loaded = 1;
#if PLATFORM_RDA5981_ALT
	HAL_RDA5981_UnlockConfig();
	return readLen;
#else
	return dataLen;
#endif
}

static int SaveFlashVars(void* src, int dataLen)
{
#if PLATFORM_RDA5981_ALT
	if (!g_loaded || !HAL_RDA5981_LockConfig()) return 0;
	FLASH_VARS_STRUCTURE snapshot;
	taskENTER_CRITICAL();
	memcpy(&snapshot, src, sizeof(snapshot));
	taskEXIT_CRITICAL();
	EfErrCode res = ef_set_env_blob(KV_KEY_FLASH_VARS, &snapshot, sizeof(snapshot));
	// Boot status and retained channels have no periodic save retry.
	if (res == EF_WRITE_ERR)
		res = ef_set_env_blob(KV_KEY_FLASH_VARS, &snapshot, sizeof(snapshot));
	HAL_RDA5981_UnlockConfig();
	if (res != EF_NO_ERR) {
		ADDLOG_ERROR(LOG_FEATURE_CFG, "Flash variables save failed (%d)", res);
		return 0;
	}
#else
	InitEasyFlashIfNeeded();
	EfErrCode res;

	res = ef_set_env_blob(KV_KEY_FLASH_VARS, src, dataLen);
	if(res == EF_ENV_INIT_FAILED)
	{
		ADDLOG_DEBUG(LOG_FEATURE_CFG, "SaveFlashVars: EF_ENV_INIT_FAILED for %d bytes", dataLen);
		return 0;
	}
	if(res == EF_ENV_NAME_ERR)
	{
		ADDLOG_DEBUG(LOG_FEATURE_CFG, "SaveFlashVars: EF_ENV_ARG_ERR for %d bytes", dataLen);
		return 0;
	}
#endif
	ADDLOG_DEBUG(LOG_FEATURE_CFG, "SaveFlashVars: saved %d bytes", dataLen);
	return dataLen;
}

// call at startup
void HAL_FlashVars_IncreaseBootCount()
{
	memset(&flash_vars, 0, sizeof(flash_vars));
	ReadFlashVars(&flash_vars, sizeof(flash_vars));
	flash_vars.boot_count++;
	SaveFlashVars(&flash_vars, sizeof(flash_vars));
}

void HAL_FlashVars_SaveChannel(int index, int value)
{
	if(index < 0 || index >= MAX_RETAIN_CHANNELS)
		return;
	if(g_loaded == 0)
	{
		ReadFlashVars(&flash_vars, sizeof(flash_vars));
	}
	flash_vars.savedValues[index] = value;
	// save after increase
	SaveFlashVars(&flash_vars, sizeof(flash_vars));
}

void HAL_FlashVars_ReadLED(byte* mode, short* brightness, short* temperature, byte* rgb, byte* bEnableAll)
{
	if(g_loaded == 0)
	{
		ReadFlashVars(&flash_vars, sizeof(flash_vars));
	}
	*bEnableAll = flash_vars.savedValues[MAX_RETAIN_CHANNELS - 4];
	*mode = flash_vars.savedValues[MAX_RETAIN_CHANNELS - 3];
	*temperature = flash_vars.savedValues[MAX_RETAIN_CHANNELS - 2];
	*brightness = flash_vars.savedValues[MAX_RETAIN_CHANNELS - 1];
	rgb[0] = flash_vars.rgb[0];
	rgb[1] = flash_vars.rgb[1];
	rgb[2] = flash_vars.rgb[2];
}

void HAL_FlashVars_SaveLED(byte mode, short brightness, short temperature, byte r, byte g, byte b, byte bEnableAll)
{
	int iChangesCount = 0;

	if(g_loaded == 0)
	{
		ReadFlashVars(&flash_vars, sizeof(flash_vars));
	}

	SAVE_CHANGE_IF_REQUIRED_AND_COUNT(flash_vars.savedValues[MAX_RETAIN_CHANNELS - 1], brightness, iChangesCount);
	SAVE_CHANGE_IF_REQUIRED_AND_COUNT(flash_vars.savedValues[MAX_RETAIN_CHANNELS - 2], temperature, iChangesCount);
	SAVE_CHANGE_IF_REQUIRED_AND_COUNT(flash_vars.savedValues[MAX_RETAIN_CHANNELS - 3], mode, iChangesCount);
	SAVE_CHANGE_IF_REQUIRED_AND_COUNT(flash_vars.savedValues[MAX_RETAIN_CHANNELS - 4], bEnableAll, iChangesCount);
	SAVE_CHANGE_IF_REQUIRED_AND_COUNT(flash_vars.rgb[0], r, iChangesCount);
	SAVE_CHANGE_IF_REQUIRED_AND_COUNT(flash_vars.rgb[1], g, iChangesCount);
	SAVE_CHANGE_IF_REQUIRED_AND_COUNT(flash_vars.rgb[2], b, iChangesCount);

	if(iChangesCount > 0)
	{
		ADDLOG_INFO(LOG_FEATURE_CFG, "####### Flash Save LED #######");
		SaveFlashVars(&flash_vars, sizeof(flash_vars));
	}
}

short HAL_FlashVars_ReadUsage()
{
	return 0;
}

void HAL_FlashVars_SaveTotalUsage(short usage)
{

}

// call once started (>30s?)
#if PLATFORM_RDA5981_ALT
int HAL_RDA5981_MarkBootComplete(void)
{
	flash_vars.boot_success_count = flash_vars.boot_count;
	return SaveFlashVars(&flash_vars, sizeof(flash_vars)) != 0;
}
#endif
void HAL_FlashVars_SaveBootComplete()
{
#if PLATFORM_RDA5981_ALT
	HAL_RDA5981_MarkBootComplete();
#else
	flash_vars.boot_success_count = flash_vars.boot_count;
	SaveFlashVars(&flash_vars, sizeof(flash_vars));
#endif
}

// call to return the number of boots since a HAL_FlashVars_SaveBootComplete
int HAL_FlashVars_GetBootFailures()
{
	int diff = 0;
	diff = flash_vars.boot_count - flash_vars.boot_success_count;
	return diff;
}

int HAL_FlashVars_GetBootCount()
{
	return flash_vars.boot_count;
}

int HAL_FlashVars_GetChannelValue(int ch)
{
	if(ch < 0 || ch >= MAX_RETAIN_CHANNELS)
		return 0;
	if(g_loaded == 0)
	{
		ReadFlashVars(&flash_vars, sizeof(flash_vars));
	}
	return flash_vars.savedValues[ch];
}

int HAL_GetEnergyMeterStatus(ENERGY_METERING_DATA* data)
{
	if(data != NULL)
	{
		if(g_loaded == 0)
		{
			ReadFlashVars(&flash_vars, sizeof(flash_vars));
		}
		memcpy(data, &flash_vars.emetering, sizeof(ENERGY_METERING_DATA));
	}
	return 0;
}

int HAL_SetEnergyMeterStatus(ENERGY_METERING_DATA* data)
{
	if(data != NULL)
	{
		memcpy(&flash_vars.emetering, data, sizeof(ENERGY_METERING_DATA));
		SaveFlashVars(&flash_vars, sizeof(flash_vars));
	}
	return 0;
}

void HAL_FlashVars_SaveTotalConsumption(float total_consumption)
{
	flash_vars.emetering.TotalConsumption = total_consumption;
}

#endif // PLATFORM_RDA5981

