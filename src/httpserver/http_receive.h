#ifndef OBK_HTTP_RECEIVE_H
#define OBK_HTTP_RECEIVE_H

#include <limits.h>
#include <string.h>
#include "new_http.h"

// These POST handlers consume any buffered bytes, then stream from the socket.
static bool HTTP_HandlerReadsBody(const char *buf)
{
	return !strncmp(buf, "POST /api/lfs/", 14) ||
		!strncmp(buf, "POST /api/ota ", 14) ||
		!strncmp(buf, "POST /api/flash/", 16) ||
		!strncmp(buf, "POST /api/fsblock ", 18);
}

// Both TCP servers use the same framing. The caller owns request->received,
// including after a successful realloc followed by a failed read.
static bool HTTP_ReadRequest(http_request_t *request, int bufferSize)
{
	int headerLen = 0;
	int bodyLen = 0;
	bool haveLength = false;

	for (;;) {
		int remaining = request->receivedLenmax - request->receivedLen;
#if !NEW_TCP_SERVER && !LWIP_SO_RCVTIMEO
		// The legacy listener already uses select, even on ports without SO_RCVTIMEO.
		fd_set readable;
		struct timeval timeout = { 30, 0 };
		FD_ZERO(&readable);
		FD_SET(request->fd, &readable);
		if (select(request->fd + 1, &readable, NULL, NULL, &timeout) <= 0) {
			return false;
		}
#endif
		int received = recv(request->fd, request->received + request->receivedLen, remaining, 0);
		if (received <= 0) {
			return false;
		}
		request->receivedLen += received;
		request->received[request->receivedLen] = 0;

		// A short read can end anywhere, even in the final CRLF.
		if (!headerLen) {
			const char *line = request->received;
			const char *end = strstr(line, "\r\n\r\n");
			if (end) {
				headerLen = (int)(end - line) + 4;
				while (line < end) {
					line = strstr(line, "\r\n") + 2;
					if (line < end && !my_strnicmp(line, "Content-Length:", 15)) {
						const char *p = line + 15;
						while (*p == ' ' || *p == '\t') p++;
						if (haveLength || *p < '0' || *p > '9') return false;
						haveLength = true;
						while (*p >= '0' && *p <= '9') {
							int digit = *p++ - '0';
							if (bodyLen > (INT_MAX - digit) / 10) return false;
							bodyLen = bodyLen * 10 + digit;
						}
						while (*p == ' ' || *p == '\t') p++;
						if (*p != '\r') return false;
					} else if (line < end && !my_strnicmp(line, "Transfer-Encoding:", 18)) {
						// The downstream parser only supports Content-Length framing.
						return false;
					}
				}
				if (HTTP_HandlerReadsBody(request->received)) {
					return haveLength && request->receivedLen - headerLen <= bodyLen;
				}
			}
		}
		if (headerLen && request->receivedLen - headerLen >= bodyLen) {
			return true;
		}
		if (received == remaining) {
#if PLATFORM_BL602 && !NEW_TCP_SERVER
			// Retain the legacy BL602 fixed buffer (c00f1a96).
			return false;
#else
			if (request->receivedLenmax > INT_MAX - 2 - bufferSize) return false;
			int capacity = request->receivedLenmax + bufferSize;
			char *buf = (char *)realloc(request->received, capacity + 2);
			if (!buf) {
				return false;
			}
			request->received = buf;
			request->receivedLenmax = capacity;
#endif
		}
	}
}

#endif
