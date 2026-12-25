/* Deterministic lwIP callback peer. No radio, scheduler or broker required. */
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#define ERR_OK 0
#define ERR_MEM -1
#define ERR_ABRT -13
#define CGF_MQTT_CLIENT_ID_SIZE 64
#define OPL_ROUTE_COUNT 8
typedef int err_t;
typedef int mqtt_client_t;
static int g_just_connected;
static char client_id[CGF_MQTT_CLIENT_ID_SIZE] = "node";
static char broker_node_status[16], broker_renamed_status[16];
typedef struct { const char *subscriptionTopic; } route;
static route a={"node/+/set"}, b={"cmnd/node/+"}, extra={"homeassistant/+"};
static route *callbacks[8] = {&a,0,&b,0,0,0,0,&extra};
static int numCallbacks=8;
static const char *CFG_GetMQTTClientId(void) {return client_id;}
static void (*ack[9])(void *,err_t);
static void *arg[9];
static unsigned sends[9];
static int fail;
static int mqtt_sub_unsub(mqtt_client_t *client,const char *topic,int qos,
                          void (*cb)(void*,err_t),void *token,int sub)
{
    assert(client && qos==1 && sub);
    unsigned i=topic==a.subscriptionTopic?0:topic==b.subscriptionTopic?2:7;
    ack[i]=cb; arg[i]=token; sends[i]++;
    return i==0 && fail==1 ? ERR_MEM:ERR_OK;
}
static int mqtt_publish(mqtt_client_t *client,const char *topic,const char *payload,
                        int length,int qos,int retain,void (*cb)(void*,err_t),void *token)
{
    char expected[CGF_MQTT_CLIENT_ID_SIZE+16];
    snprintf(expected,sizeof(expected),"%s/connected",client_id);
    assert(client && !strcmp(topic,expected) && !strcmp(payload,"online"));
    assert(length==6 && qos==2 && retain);
    ack[8]=cb; arg[8]=token; sends[8]++;
    return fail==2 ? ERR_MEM:ERR_OK;
}

/* The pinned lwIP mqtt_disconnect() does not send MQTT DISCONNECT. It closes
 * the TCP connection, so the broker publishes the retained last will. This
 * tiny broker model records that protocol consequence; it is not a live-broker
 * test and cannot validate a broker's persistence policy. */
static void broker_accept_online(void)
{
    ack[8](arg[8],ERR_OK); /* QoS2 PUBCOMP */
    strcpy(!strcmp(client_id,"node")?broker_node_status:broker_renamed_status,"online");
}
static void broker_observe_sdk_disconnect(void)
{
    strcpy(!strcmp(client_id,"node")?broker_node_status:broker_renamed_status,"offline");
}
#include "../mqtt_session.h"
int main(void)
{
    mqtt_client_t c=1;
    fail=1;
    opl_session_begin(&c);
    assert(sends[0]==1 && sends[2]==1 && !sends[8] && !opl_session.ready);
    ack[7](arg[7],ERR_ABRT);
    for(int i=0;i<3;i++) opl_session_tick(&c);
    assert(!sends[8] && sends[2]==1);
    fail=0;
    for(int i=0;i<32;i++) opl_session_tick(&c);
    ack[0](arg[0],ERR_OK);
    assert(!sends[8]);
    ack[2](arg[2],ERR_ABRT);
    for(int i=0;i<32;i++) opl_session_tick(&c);
    assert(sends[2]==2 && !sends[8]);
    ack[2](arg[2],ERR_OK);
    fail=2;
    opl_session_tick(&c);
    assert(sends[8]==1 && !opl_session.ready && !g_just_connected);
    fail=0;
    for(int i=0;i<32;i++) opl_session_tick(&c);
    assert(sends[8]==2);
    ack[8](arg[8],ERR_ABRT);
    for(int i=0;i<32;i++) opl_session_tick(&c);
    assert(sends[8]==3 && !opl_session.ready);
    void *old=arg[8];
    opl_session_end();
    opl_session_begin(&c);
    void *stale=arg[2];
    opl_session_end();
    opl_session_begin(&c);
    ack[8](old,ERR_OK); ack[2](stale,ERR_OK); ack[0](arg[0],ERR_OK);
    opl_session_tick(&c);
    assert(sends[8]==3 && !opl_session.ready && !g_just_connected);
    ack[2](arg[2],ERR_OK);
    opl_session_tick(&c);
    assert(sends[8]==4 && !opl_session.ready);
    broker_accept_online();
    assert(opl_session.ready && g_just_connected);
    for(int i=0;i<100;i++) opl_session_tick(&c);
    assert(sends[8]==4);

    /* Forced reconnect: SDK TCP close causes retained LWT offline. The next
     * completed online publish restores availability for the same client ID. */
    opl_session_end();
    assert(!opl_session.ready && !g_just_connected);
    broker_observe_sdk_disconnect();
    assert(!strcmp(broker_node_status,"offline"));
    opl_session_begin(&c);
    ack[0](arg[0],ERR_OK); ack[2](arg[2],ERR_OK);
    opl_session_tick(&c);
    broker_accept_online();
    assert(!strcmp(broker_node_status,"online"));
    opl_session_end();
    broker_observe_sdk_disconnect();

    /* A client ID change leaves the old retained key offline and creates an
     * independent online key for the new identity. */
    strcpy(client_id,"renamed");
    opl_session_begin(&c);
    ack[0](arg[0],ERR_OK); ack[2](arg[2],ERR_OK);
    opl_session_tick(&c);
    broker_accept_online();
    assert(!strcmp(broker_node_status,"offline"));
    assert(!strcmp(broker_renamed_status,"online"));
    opl_session_end();
    broker_observe_sdk_disconnect();
    assert(!strcmp(broker_renamed_status,"offline"));
}
