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
#include <stddef.h>
static bool bootIncrementPending;
_Static_assert(sizeof(FLASH_VARS_STRUCTURE) == MAGIC_FLASHVARS_SIZE &&
	offsetof(FLASH_VARS_STRUCTURE, emetering) == 28 &&
	offsetof(FLASH_VARS_STRUCTURE, emetering.ConsumptionResetTime) == 52 &&
	offsetof(FLASH_VARS_STRUCTURE, emetering.reseved) == 56 &&
	offsetof(FLASH_VARS_STRUCTURE, rgb) == 60, "RDA5981 OBK_FV layout");
#else
extern void InitEasyFlashIfNeeded();
#endif

static int ReadFlashVars(void* target, int dataLen)
{
#if PLATFORM_RDA5981_ALT
	if (!HAL_RDA5981_LockConfig()) return 0;
	if (g_loaded) {
		HAL_RDA5981_UnlockConfig();
		return dataLen;
	}
#else
	InitEasyFlashIfNeeded();
#endif
	int readLen;
	ADDLOG_DEBUG(LOG_FEATURE_CFG, "ReadFlashVars: will read %d bytes", dataLen);
#if PLATFORM_RDA5981_ALT
	// Early ALT firmware used 64-bit time_t and padded OBK_FV to 80 bytes.
	// Strip the alignment gaps and keep the low word of its little-endian
	// timestamp. The normal boot count save writes the Mbed format back.
	byte raw[80];
	size_t stored = 0;
	readLen = ef_get_env_blob(KV_KEY_FLASH_VARS, raw, sizeof(raw), &stored);
	if (readLen == sizeof(raw) && stored == sizeof(raw)) {
		memmove(raw + 28, raw + 32, 28); // metering and 32-bit timestamp
		memcpy(raw + 56, raw + 64, 4);   // reserved bytes and day
		memcpy(raw + 60, raw + 72, 4);   // RGB and length
		readLen = MAGIC_FLASHVARS_SIZE;
	} else if (stored != MAGIC_FLASHVARS_SIZE) {
		readLen = 0;
	}
	if (readLen == dataLen)
		memcpy(target, raw, dataLen);
	// EasyFlash may become available only after startup. Apply this boot
	// once, including when a channel read is the first successful load.
	if (bootIncrementPending) {
		flash_vars.boot_count++;
		bootIncrementPending = false;
	}
#else
	readLen = ef_get_env_blob(KV_KEY_FLASH_VARS, target, dataLen, NULL);
#endif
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
#if PLATFORM_RDA5981_ALT
	g_loaded = 0;
	bootIncrementPending = true;
	ReadFlashVars(&flash_vars, sizeof(flash_vars));
	if (!g_loaded) // retry once before the safe-mode decision
		ReadFlashVars(&flash_vars, sizeof(flash_vars));
#else
	ReadFlashVars(&flash_vars, sizeof(flash_vars));
	flash_vars.boot_count++;
#endif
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
	if (!g_loaded)
		ReadFlashVars(&flash_vars, sizeof(flash_vars));
	if (!g_loaded)
		return 0;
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

