#include "../provision.h"
#include <assert.h>

static void check(const char *s, int expected)
{
    OplInput in = {0};
    char *ssid = NULL, *pass = NULL;
    while (*s) opl_receive(&in, *s++);
    assert(!in.ready);
    opl_receive(&in, '\r');
    opl_receive(&in, '\n');
    opl_receive(&in, 'x');
    assert(in.ready);
    assert(opl_parse(in.line, &ssid, &pass) == expected);
    if (expected == OPL_WIFI) {
        assert(strlen(ssid) && strlen(ssid) <= 32);
        assert(strlen(pass) <= 63);
    }
}

int main(void)
{
    check("reset", OPL_INVALID);
    check("reset CONFIRM", OPL_RESET);
    check("wifi 412042 -", OPL_WIFI);
    check("wifi 00 -", OPL_INVALID);
    check("wifi 41 4142", OPL_INVALID);
    check("wifi 414 -", OPL_INVALID);
    check("wifi 4Z -", OPL_INVALID);
    check("wifi 41 -\t", OPL_INVALID);
    char line[201] = "wifi ";
    memset(line+5, '4', 64);
    line[69] = ' ';
    memset(line+70, '5', 126);
    line[196] = 0;
    check(line, OPL_WIFI);
    line[196] = '5';
    line[197] = 0;
    check(line, OPL_INVALID);
    return 0;
}
