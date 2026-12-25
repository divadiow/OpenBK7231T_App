"""Build the exact shared MQTT receive functions against a controllable mutex."""
import os
from pathlib import Path
import subprocess
import tempfile

src = (Path(__file__).resolve().parents[3] / "src/mqtt/new_mqtt.c").read_text()
def part(a, b):
    start = src.index(a)
    return src[start:src.index(b, start)]

code = """
#include <assert.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#define PLATFORM_OPL1000 1
#define addLogAdv(...) ((void)0)
static int take = 1;
#define MQTT_RX_Mutex_Take(d) take
#define MQTT_RX_Mutex_Free() ((void)0)
"""
code += part("#define MQTT_RX_BUFFER_MAX", "#if PLATFORM_OPL1000\n_Static_assert")
code += part("int MQTT_Post_Received(", "#define MQTT_QUEUE_ITEM_IS_REUSABLE")
code += """
int main(void) {
    char *t; unsigned char *d; int tl, dl;
    unsigned char payload[2047]; char topic[127];
    memset(topic, 'a', sizeof(topic)); memset(payload, 'b', sizeof(payload));
    for (int i=0; i<500; i++) {
        assert(MQTT_Post_Received_Str("a","one"));
        assert(MQTT_Post_Received(topic,127,payload,i,false));
        assert(get_received(&t,&tl,&d,&dl) && !strcmp(t,"a") && !strcmp((char *)d,"one"));
        assert(!get_received(&t,&tl,&d,&dl));
        assert(MQTT_Post_Received(topic,127,payload+i,2047-i,true));
        assert(get_received(&t,&tl,&d,&dl) && tl==127 && dl==2047);
        assert(!memcmp(t,topic,127) && !memcmp(d,payload,2047));
    }
    for (int pos=0; pos<3; pos++) {
        assert(MQTT_Post_Received_Str("a",""));
        for (int k=0;k<=pos;k++) {
            take=k!=pos;
            assert(MQTT_Post_Received("b",1,payload,1,k==2)==take);
        }
        take=1;
        assert(get_received(&t,&tl,&d,&dl) && dl==0 && !strcmp(t,"a"));
        assert(!get_received(&t,&tl,&d,&dl));
        assert(MQTT_Post_Received_Str("c","last"));
        assert(get_received(&t,&tl,&d,&dl) && !strcmp(t,"c") && !strcmp((char*)d,"last"));
    }
    mqtt_rx_buffer_tail=mqtt_rx_buffer_head=MQTT_RX_BUFFER_MAX-4;
    assert(MQTT_Post_Received("a",1,payload,1,false));
    assert(MQTT_Post_Received("a",1,payload,2,true));
    assert(get_received(&t,&tl,&d,&dl) && dl==3);
    int n=0;
    while(MQTT_Post_Received(topic,127,payload,128,true)) n++;
    assert(n==15);
    while(n--) assert(get_received(&t,&tl,&d,&dl) && tl==127 && dl==128);
    assert(!mqtt_rx_buffer_count);
    assert(MQTT_Post_Received(topic,127,payload,2047,false));
    assert(!MQTT_Post_Received(topic,127,payload,1,true));
    assert(!mqtt_rx_buffer_count && OPL_RxDrops() >= 5);
}
"""
with tempfile.TemporaryDirectory() as d:
    f = Path(d)/"rx.c"
    f.write_text(code)
    exe = Path(d)/"rx"
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-no-pie",
                    "-fsanitize=address,undefined","-fno-sanitize-recover=all",str(f),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],cwd=d,check=True,env=dict(os.environ,ASAN_OPTIONS="detect_leaks=1"))
    print("MQTT RX passed")
