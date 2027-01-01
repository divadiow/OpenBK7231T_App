#ifndef OBK_HTTP_RECEIVE_H
#define OBK_HTTP_RECEIVE_H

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

	for (;;) {
		int remaining = request->receivedLenmax - request->receivedLen;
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
				if (HTTP_HandlerReadsBody(line)) {
					return true;
				}
				headerLen = (int)(end - line) + 4;
				while (line < end) {
					line = strstr(line, "\r\n") + 2;
					if (line < end && !my_strnicmp(line, "Content-Length:", 15)) {
						bodyLen = atoi(line + 15);
					}
				}
			}
		}
		if (headerLen && request->receivedLen - headerLen >= bodyLen) {
			return true;
		}
		if (received == remaining) {
			int capacity = request->receivedLenmax + bufferSize;
			char *buf = (char *)realloc(request->received, capacity + 2);
			if (!buf) {
				return false;
			}
			request->received = buf;
			request->receivedLenmax = capacity;
		}
	}
}

#endif
