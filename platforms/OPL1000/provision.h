#ifndef OPL_PROVISION_H
#define OPL_PROVISION_H

#include <stdint.h>
#include <string.h>

/* A single producer (debug UART IRQ) and one consumer (OBK task).
 * No parsing, allocations, logging or flash operations in the interrupt.
 * The sender waits for a reply before submitting the next line. */
typedef struct {
    char line[sizeof("wifi ") + 64 + 1 + 126];
    unsigned length;
    uint8_t ready;
} OplInput;

static inline void opl_receive(OplInput *in, uint32_t ch)
{
    if (__atomic_load_n(&in->ready, __ATOMIC_ACQUIRE))
        return;
    if (ch == '\r' || ch == '\n') {
        if (in->length) {
            in->line[in->length] = 0;
            __atomic_store_n(&in->ready, 1, __ATOMIC_RELEASE);
        }
    } else if (ch < 32 || ch > 126 || in->length >= sizeof(in->line)-1) {
        in->line[0] = '!'; /* discard entire malformed frame */
        in->length = 1;
    } else {
        in->line[in->length++] = (char)ch;
    }
}

static inline int opl_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static inline int opl_decode(char *s, unsigned min, unsigned max)
{
    size_t n = strlen(s);
    if ((n & 1) || n > max * 2 || n < min * 2) return 0;
    for (size_t i = 0; i < n; i += 2) {
        int a = opl_nibble(s[i]), b = opl_nibble(s[i+1]);
        if (a < 0 || b < 0 || !(a | b)) return 0;
        s[i/2] = (char)(a*16 + b);
    }
    s[n/2] = 0;
    return 1;
}

enum { OPL_INVALID, OPL_WIFI, OPL_RESET };
static inline int opl_parse(char *line, char **ssid, char **pass)
{
    if (!strcmp(line, "reset CONFIRM")) return OPL_RESET;
    if (strncmp(line, "wifi ", 5)) return OPL_INVALID;
    *ssid = line + 5;
    char *sep = strchr(*ssid, ' ');
    if (!sep) return OPL_INVALID;
    *sep = 0;
    *pass = sep + 1;
    if (!strcmp(*pass, "-")) **pass = 0;
    else if (!opl_decode(*pass, 8, 63)) return OPL_INVALID;
    return opl_decode(*ssid, 1, 32) ? OPL_WIFI : OPL_INVALID;
}
#endif
