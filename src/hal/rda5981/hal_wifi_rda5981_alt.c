#if PLATFORM_RDA5981_ALT


#include "../hal_wifi.h"
#include "../../new_common.h"
#include "../../logging/logging.h"
#include "../../new_cfg.h"
#include "rda59xx_daemon.h"
#include "maclib_task.h"
#include "rda59xx_lwip.h"
#include "rda5981_sys_data.h"
bool g_bOpenAccessPointMode = 0;
static void (*g_wifiStatusCallback)(int code);
extern uint8_t macaddr[6];
static char g_ipStr[16] = "unknown";
static char g_gwStr[16] = "unknown";
static char g_maskStr[16] = "unknown";
static char g_dnsStr[16] = "unknown";

const char* HAL_GetMyIPString()
{
	rda59xx_bss_info bss_info;
	unsigned int state = 0;
	state = rda59xx_get_module_state();
	rda59xx_sta_get_bss_info(&bss_info);
	strcpy(g_ipStr, ip4addr_ntoa(&bss_info.ipaddr));
	strcpy(g_maskStr, ip4addr_ntoa(&bss_info.mask));
	strcpy(g_gwStr, ip4addr_ntoa(&bss_info.gateway));
	strcpy(g_dnsStr, ip4addr_ntoa(&bss_info.dns1));
	return g_ipStr;
}

const char* HAL_GetMyGatewayString()
{
	return g_gwStr;
}

const char* HAL_GetMyDNSString()
{
	return g_dnsStr;
}

const char* HAL_GetMyMaskString()
{
	return g_maskStr;
}

void WiFI_GetMacAddress(char* mac)
{
	memcpy(mac, macaddr, sizeof(mac));
}

int WiFI_SetMacAddress(char* mac)
{
	return rda5981_flash_write_mac_addr((uint8_t*)mac) == 0;
}

//uint8_t HAL_GetWiFiChannel(uint8_t *chan)
//{
//	*chan = wifi.get_channel();
//	return *chan;
//};

const char* HAL_GetMACStr(char* macstr)
{
	unsigned char mac[32];
	WiFI_GetMacAddress((char*)mac);
	sprintf(macstr, MACSTR, MAC2STR(mac));
	return macstr;
}

void HAL_PrintNetworkInfo()
{
	uint8_t mac[6];
	WiFI_GetMacAddress((char*)mac);
	ADDLOG_DEBUG(LOG_FEATURE_GENERAL, "+--------------- net device info ------------+\r\n");
	ADDLOG_DEBUG(LOG_FEATURE_GENERAL, "|netif type    : %-16s            |\r\n", g_bOpenAccessPointMode == 0 ? "STA" : "AP");
	ADDLOG_DEBUG(LOG_FEATURE_GENERAL, "|netif rssi    = %-16i            |\r\n", HAL_GetWifiStrength());
	ADDLOG_DEBUG(LOG_FEATURE_GENERAL, "|netif ip      = %-16s            |\r\n", HAL_GetMyIPString());
	ADDLOG_DEBUG(LOG_FEATURE_GENERAL, "|netif mask    = %-16s            |\r\n", HAL_GetMyMaskString());
	ADDLOG_DEBUG(LOG_FEATURE_GENERAL, "|netif gateway = %-16s            |\r\n", HAL_GetMyGatewayString());
	ADDLOG_DEBUG(LOG_FEATURE_GENERAL, "|netif mac     : ["MACSTR"] %-6s  |\r\n", MAC2STR(mac), "");
	ADDLOG_DEBUG(LOG_FEATURE_GENERAL, "+--------------------------------------------+\r\n");
}

int HAL_GetWifiStrength()
{
	rda59xx_bss_info bss_info;
	unsigned int state = rda59xx_get_module_state();
	if(state & STATE_STA)
	{
		rda59xx_sta_get_bss_info(&bss_info);
		if(bss_info.rssi > 0)
			bss_info.rssi -= 128;
		return bss_info.rssi;
	}
	return 0;
}

void obk_wifi_cb(WIFI_EVENT evt, void* info)
{
	switch(evt)
	{
		case EVENT_STA_DISCONNECTTED:
			if(g_wifiStatusCallback != NULL)
			{
				g_wifiStatusCallback(WIFI_STA_DISCONNECTED);
			}
			break;
		case EVENT_STA_CONNECT_FAIL:
			if(g_wifiStatusCallback != NULL)
			{
				g_wifiStatusCallback(WIFI_STA_AUTH_FAILED);
			}
			break;
		case EVENT_STA_GOT_IP:
			if(g_wifiStatusCallback != NULL)
			{
				g_wifiStatusCallback(WIFI_STA_CONNECTED);
			}
		default:
			break;
	}
}
void HAL_WiFi_SetupStatusCallback(void (*cb)(int code))
{
	g_wifiStatusCallback = cb;
	rda59xx_wifi_set_event_cb(obk_wifi_cb);
}

void HAL_ConnectToWiFi(const char* oob_ssid, const char* connect_key, obkStaticIP_t* ip)
{
	if(g_wifiStatusCallback != NULL)
	{
		g_wifiStatusCallback(WIFI_STA_CONNECTING);
	}
	static rda59xx_sta_info sta_info = { 0 };
	memset(&sta_info, 0, sizeof(rda59xx_sta_info));
	memcpy(sta_info.ssid, oob_ssid, 32 + 1);
	memcpy(sta_info.pw, connect_key, 64 + 1);
	sta_info.dhcp = 1;
	rda59xx_sta_connect(&sta_info);
}

void HAL_DisconnectFromWifi()
{
	rda59xx_sta_disconnect();
}

int HAL_SetupWiFiOpenAccessPoint(const char* ssid)
{
	g_bOpenAccessPointMode = 1;
	rda59xx_ap_info ap_info;
	memset((void*)&ap_info, 0, sizeof(ap_info));

	strncpy(ap_info.ssid, ssid, sizeof(ap_info.ssid));

	ap_info.channel = 1;
	ap_info.hidden = false;
	ap_info.beacon = 0;

	ap_info.dhcps = inet_addr("192.168.4.100");
	ap_info.dhcpe = inet_addr("192.168.4.255");
	ap_info.ip = inet_addr("192.168.4.1");
	ap_info.gateway = inet_addr("192.168.4.1");
	ap_info.netmask = inet_addr("255.255.255.0");

	return rda59xx_ap_enable(&ap_info);
}

#endif