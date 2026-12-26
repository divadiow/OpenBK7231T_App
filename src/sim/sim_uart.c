#include "../new_common.h"
#include "../driver/drv_uart.h"
#include "sim_import.h"

static byte *g_recvBuf = 0;
static int g_recvBufSize = 0;
static int g_recvBufIn = 0;
static int g_recvBufOut = 0;

void SIM_UART_InitReceiveRingBuffer(int size) {
	if (g_recvBuf != 0)
		free(g_recvBuf);
	g_recvBuf = (byte*)malloc(size);
	memset(g_recvBuf, 0, size);
	g_recvBufSize = size;
	g_recvBufIn = 0;
	g_recvBufOut = 0;
}

void SIM_ClearUART() {
	g_recvBufIn = 0;
	g_recvBufOut = 0;
}

int SIM_UART_GetDataSize()
{
    int ret = (g_recvBufIn >= g_recvBufOut
                ? g_recvBufIn - g_recvBufOut
                : g_recvBufIn + (g_recvBufSize - g_recvBufOut) + 1);
	return ret;
}

byte SIM_UART_GetByte(int idx) {
    return g_recvBuf[(g_recvBufOut + idx) % g_recvBufSize];
}

void SIM_UART_ConsumeBytes(int idx) {
    g_recvBufOut += idx;
    g_recvBufOut %= g_recvBufSize;
}

void SIM_AppendUARTByte(byte rc) {
    if (SIM_UART_GetDataSize() < (g_recvBufSize - 1)) {
        g_recvBuf[g_recvBufIn++] = rc;
        g_recvBufIn %= g_recvBufSize;
    }
}

bool SIM_UART_ExpectAndConsumeHByte(byte b) {
	byte nextB;
	int dataSize = SIM_UART_GetDataSize();
	if (dataSize == 0)
		return false;
	nextB = SIM_UART_GetByte(0);
	if (nextB == b) {
		SIM_UART_ConsumeBytes(1);
		return true;
	}
	return false;
}

bool SIM_UART_ExpectAndConsumeHexStr(const char *hexString) {
	const char *p;
	byte b;
	int correctBytes;


	correctBytes = 0;
	p = hexString;
	while (*p) {
		if (*p == ' ' || *p == '\t') {
			p++;
			continue;
		}
		b = hexbyte(p);
		p += 2;
		if (SIM_UART_ExpectAndConsumeHByte(b) == false) {
			return false;
		}
		correctBytes++;
	}
	return true;
}

static void BL0942_WriteLE24(byte *dest, unsigned int value) {
	dest[0] = (byte)value;
	dest[1] = (byte)(value >> 8);
	dest[2] = (byte)(value >> 16);
}

// Use the default calibration and a 50 Hz line period in both simulators.
void Sim_SendFakeBL0942Packet(float v, float c, float p, unsigned int cfCount) {
	byte data[23] = { 0x55 };
	byte checksum = 0x58; // read command
	BL0942_WriteLE24(data + 1, (int)(251210.0f * c));
	BL0942_WriteLE24(data + 4, (int)(15188.0f * v));
	BL0942_WriteLE24(data + 10, (int)(598.0f * p));
	BL0942_WriteLE24(data + 13, cfCount);
	data[16] = (byte)(20000 & 0xFF);
	data[17] = (byte)(20000 >> 8);
	for (int i = 0; i < 22; i++) {
		checksum += data[i];
	}
	data[22] = (byte)~checksum;
	for (int i = 0; i < 23; i++) {
		UART_AppendByteToReceiveRingBuffer(data[i]);
	}
}
