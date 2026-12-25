/* Bounded HTTP/1 request framing and short-write helpers for OPL1000. */
#ifndef OPL_HTTP_TRANSPORT_H
#define OPL_HTTP_TRANSPORT_H

#include <stddef.h>
#include <string.h>
#include <stdint.h>

typedef int (*opl_http_send_fn)(void *context, const void *data, size_t length);

static int opl_http_ascii_equal_ci(const char *a, const char *b, size_t n)
{
	for (size_t i = 0; i < n; ++i) {
		char ac = a[i];
		char bc = b[i];
		if (ac >= 'A' && ac <= 'Z') ac = (char)(ac + ('a' - 'A'));
		if (bc >= 'A' && bc <= 'Z') bc = (char)(bc + ('a' - 'A'));
		if (ac != bc) return 0;
	}
	return 1;
}

/* Only the exact upload route can stream after header completion.
 * Returns 1 when dispatchable, 0 when more bytes are
 * needed, and -1 for malformed framing or an input larger than capacity. */
static int opl_http_request_complete(const char *data, size_t length, size_t capacity)
{
	size_t header_end = 0;
	size_t content_length = 0;
	int has_content_length = 0;
	int found_end = 0;

	if (length > capacity) return -1;
	for (size_t i = 0; i + 3 < length; ++i) {
		if (data[i] == '\r' && data[i + 1] == '\n' && data[i + 2] == '\r' && data[i + 3] == '\n') {
			header_end = i + 4;
			found_end = 1;
			break;
		}
	}
	if (!found_end) return 0;
	for (size_t i = 0; i < header_end; i++)
		if (data[i] == 0) return -1;

	/* Walk complete header lines, excluding the request line. */
	int upload = length >= 14 && !memcmp(data, "POST /api/ota ", 14);
	size_t limit = upload ? 0x39000 + 32 : capacity;
	size_t line = 0;
	while (line + 1 < header_end && !(data[line] == '\r' && data[line + 1] == '\n')) line++;
	if (line + 1 >= header_end) return -1;
	line += 2;
	while (line + 1 < header_end - 2) {
		size_t end = line;
		while (end + 1 < header_end && !(data[end] == '\r' && data[end + 1] == '\n')) end++;
		if (end + 1 >= header_end) return -1;
		if (end == line) break;
		const char encoding[] = "Transfer-Encoding:";
		if (end - line >= sizeof(encoding)-1 &&
			opl_http_ascii_equal_ci(data + line, encoding, sizeof(encoding)-1))
			return -1;
		const char key[] = "Content-Length:";
		if (end - line >= sizeof(key) - 1 && opl_http_ascii_equal_ci(data + line, key, sizeof(key) - 1)) {
			if (has_content_length) return -1;
			has_content_length = 1;
			size_t p = line + sizeof(key) - 1;
			while (p < end && (data[p] == ' ' || data[p] == '\t')) p++;
			if (p == end) return -1;
			for (; p < end; ++p) {
				unsigned int digit;
				if (data[p] < '0' || data[p] > '9') return -1;
				digit = (unsigned int)(data[p] - '0');
				if (digit > limit || content_length > (limit - digit) / 10) return -1;
				content_length = content_length * 10 + digit;
			}
		}
		line = end + 2;
	}
	if (upload) {
		if (!has_content_length || content_length < 32 || length - header_end > content_length)
			return -1;
		return 1;
	}
	if (content_length > capacity - header_end) return -1;
	return length >= header_end + content_length ? 1 : 0;
}

static int opl_http_expired(uint32_t now, uint32_t start, uint32_t limit)
{
	return (uint32_t)(now - start) >= limit;
}

static int opl_http_send_all(opl_http_send_fn send_fn, void *context, const void *data, size_t length)
{
	const uint8_t *bytes = (const uint8_t *)data;
	size_t sent = 0;
	if (send_fn == 0 || (data == 0 && length != 0)) return -1;
	while (sent < length) {
		int result = send_fn(context, bytes + sent, length - sent);
		if (result <= 0 || (size_t)result > length - sent) return -1;
		sent += (size_t)result;
	}
	return 0;
}

#endif
