#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../../../src/httpserver/opl_http_transport.h"

typedef struct {
	char data[64];
	size_t used;
	size_t max_chunk;
	int fail;
} send_context_t;

static int fake_send(void *opaque, const void *data, size_t length)
{
	send_context_t *context = (send_context_t *)opaque;
	if (context->fail == 1) return -1;
	if (context->fail == 2 && opl_http_expired(UINT32_MAX - 2 + (uint32_t)context->used,
	    UINT32_MAX - 2, 5)) return -1;
	if (length > context->max_chunk) length = context->max_chunk;
	if (length > sizeof(context->data) - context->used) return -1;
	memcpy(context->data + context->used, data, length);
	context->used += length;
	return (int)length;
}

static void test_fragmented_get(void)
{
	char request[128] = "GET /status HTTP/1.1\r\nHost: device\r\n";
	size_t length = strlen(request);
	assert(opl_http_request_complete(request, length, sizeof(request)) == 0);
	memcpy(request + length, "\r\n", 2);
	length += 2;
	assert(opl_http_request_complete(request, length, sizeof(request)) == 1);
}

static void test_fragmented_post_body(void)
{
	char request[128] = "POST /cm HTTP/1.1\r\nContent-Length: 5\r\n\r\na";
	size_t length = strlen(request);
	assert(opl_http_request_complete(request, length, sizeof(request)) == 0);
	memcpy(request + length, "bcde", 4);
	length += 4;
	assert(opl_http_request_complete(request, length, sizeof(request)) == 1);
}

static void test_reject_bad_and_oversize_lengths(void)
{
	const char chunked[] = "POST / HTTP/1.1\r\nTransfer-Encoding: chunked\r\n\r\n";
	const char nul[] = "GET / HTTP/1.1\r\nHost: a\0b\r\n\r\n";
	assert(opl_http_request_complete(chunked, sizeof(chunked)-1, 128) == -1);
	assert(opl_http_request_complete(nul, sizeof(nul)-1, 128) == -1);
	const char *bad = "POST / HTTP/1.1\r\nContent-Length: x\r\n\r\n";
	const char *duplicate = "POST / HTTP/1.1\r\nContent-Length: 1\r\nContent-Length: 1\r\n\r\na";
	const char *large = "POST / HTTP/1.1\r\nContent-Length: 1000\r\n\r\n";
	assert(opl_http_request_complete(bad, strlen(bad), 128) == -1);
	assert(opl_http_request_complete(duplicate, strlen(duplicate), 128) == -1);
	assert(opl_http_request_complete(large, strlen(large), 128) == -1);
	assert(opl_http_request_complete("GET /", 5, 4) == -1);
}

static void test_upload_framing(void)
{
	const char max[] = "POST /api/ota HTTP/1.1\r\nContent-Length: 233504\r\n\r\n";
	const char over[] = "POST /api/ota HTTP/1.1\r\nContent-Length: 233505\r\n\r\n";
	const char extra[] = "POST /api/otaX HTTP/1.1\r\nContent-Length: 233504\r\n\r\n";
	const char missing[] = "POST /api/ota HTTP/1.1\r\n\r\n";
	for (size_t i=0; i<strlen(max); ++i)
		assert(opl_http_request_complete(max, i, 1150) == 0);
	assert(opl_http_request_complete(max, strlen(max), 1150) == 1);
	assert(opl_http_request_complete(over, strlen(over), 1150) == -1);
	assert(opl_http_request_complete(extra, strlen(extra), 1150) == -1);
	assert(opl_http_request_complete(missing, strlen(missing), 1150) == -1);
}

static void test_short_writes_and_error(void)
{
	const char response[] = "response-body";
	send_context_t context = {{0}, 0, 3, 0};
	assert(opl_http_send_all(fake_send, &context, response, sizeof(response) - 1) == 0);
	assert(context.used == sizeof(response) - 1);
	assert(memcmp(context.data, response, context.used) == 0);
	context = (send_context_t){{0}, 0, 1, 2};
	assert(opl_http_send_all(fake_send, &context, response, sizeof(response) - 1) == -1);
	assert(context.used == 5);
	context = (send_context_t){{0}, 0, 2, 0};
	assert(opl_http_send_all(fake_send, &context, response, sizeof(response) - 1) == 0);
	context.fail = 1;
	assert(opl_http_send_all(fake_send, &context, response, sizeof(response) - 1) == -1);
}

int main(void)
{
	test_fragmented_get();
	test_upload_framing();
	test_fragmented_post_body();
	test_reject_bad_and_oversize_lengths();
	test_short_writes_and_error();
	puts("HTTP transport tests passed");
	return 0;
}
