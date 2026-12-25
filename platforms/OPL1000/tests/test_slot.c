#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FLASH_SIZE 0x100000u
static uint8_t flash[FLASH_SIZE];
static int failEraseAt = -1, failProgramAt = -1, failInputAt = -1;
static int lostAck, stuckErase, busy;
static int eraseCount, programCount, inputCount, signaturePrograms;
static uint32_t lastProgramAddress;
static const uint8_t *package;
static size_t packageSize, inputPos;
static char oplIdentity[32];

static int slotRead(uint32_t addr, uint8_t *buf, unsigned n);
static int slotErase(uint32_t addr);
static int slotProgram(uint32_t addr, const uint8_t *buf, unsigned n);
static int slotInput(void *context, uint8_t *buf, unsigned n);
static void slotProgress(unsigned n);
static int slotReady(void);
#include "../ota_slot.h"

static int slotRead(uint32_t a, uint8_t *b, unsigned n) {
    if (a > FLASH_SIZE || n > FLASH_SIZE-a) return 0;
    memcpy(b, flash+a, n); return 1;
}
static int slotErase(uint32_t a) {
    int ix=eraseCount++;
    if (ix==failEraseAt || a%SECTOR || a+SECTOR>FLASH_SIZE) return 0;
    if (!stuckErase) memset(flash+a, 0xff, SECTOR);
    return 1;
}
static int slotProgram(uint32_t a, const uint8_t *b, unsigned n) {
    int ix=programCount++;
    lastProgramAddress=a;
    if (ix==failProgramAt || a>FLASH_SIZE || n>FLASH_SIZE-a) return 0;
    if (n==4 && a>=0x3000 && a<0x5000 && *(const uint32_t *)b==SIGNATURE) signaturePrograms++;
    for (unsigned i=0;i<n;i++) if ((flash[a+i]&b[i])!=b[i]) return 0;
    for (unsigned i=0;i<n;i++) flash[a+i]&=b[i];
    return !(lostAck && a == headersAt[1]);
}
static int slotInput(void *ctx, uint8_t *b, unsigned n) {
    (void)ctx; int ix=inputCount++;
    if (ix==failInputAt || inputPos>packageSize || n>packageSize-inputPos) return 0;
    memcpy(b,package+inputPos,n); inputPos+=n; return 1;
}
static void slotProgress(unsigned n) {(void)n;}
static int slotReady(void) {return !busy;}

static uint16_t seqAt(unsigned s) { OplHeader h; memcpy(&h,flash+headersAt[s],sizeof(h)); return h.sequence; }
static void setup(const uint8_t *wired, const uint8_t *ota, size_t otaSize) {
    memset(flash,0xff,sizeof(flash));
    memcpy(flash,wired,132);
    memcpy(flash+headersAt[0],wired+headersAt[0],sizeof(OplHeader));
    OplHeader h; memcpy(&h,wired+headersAt[0],sizeof(h));
    memcpy(flash+slotsAt[0],wired+slotsAt[0],h.bytes);
    memset(flash+0xb0000,0x5a,0x3000);
    memcpy(&h,flash+headersAt[0],sizeof(h));
    memcpy(oplIdentity,flash+slotsAt[0]+ID_OFFSET,32);
    assert(h.sequence==1 && compatible(&h,0));
    package=ota; packageSize=otaSize; inputPos=0;
    lostAck=stuckErase=busy=0;
    failEraseAt=failProgramAt=failInputAt=-1;
    eraseCount=programCount=inputCount=signaturePrograms=0; lastProgramAddress=0;
}
static int update(unsigned active, uint32_t length) {
    OplHeader snapshot; memcpy(&snapshot,flash+headersAt[active],sizeof(snapshot));
    uint8_t buf[PAGE]; inputPos=0; inputCount=0;
    return installSlot(active,&snapshot,length,buf,NULL);
}
static void preserveConfig(void) {for(unsigned i=0;i<0x3000;i++) assert(flash[0xb0000+i]==0x5a);}
static uint8_t *readFile(const char *name,size_t *length) {
    FILE *f=fopen(name,"rb"); assert(f); assert(!fseek(f,0,SEEK_END)); long n=ftell(f); assert(n>0); rewind(f);
    uint8_t *p=malloc((size_t)n); assert(p && fread(p,1,(size_t)n,f)==(size_t)n); fclose(f); *length=(size_t)n; return p;
}

int main(int argc,char **argv) {
    assert(argc==3);
    size_t wn,on; uint8_t *wired=readFile(argv[1],&wn), *ota=readFile(argv[2],&on);
    assert(wn>=0x5000 && on>32);
    OplEnvelope m; memcpy(&m,ota,32); assert(on==m.bytes+32);
    assert(wn>=0x5000+m.bytes);
    assert(!memcmp(wired+0x5000,ota+32,m.bytes));
    assert(wn%SECTOR==0 && wn>=0x5000+m.bytes+4);

    setup(wired,ota,on);
    memset(flash+slotsAt[1],0,SLOT_SIZE);
    assert(update(0,(uint32_t)on)==OTA_OK && seqAt(1)==2 && signaturePrograms==1 && lastProgramAddress==headersAt[1]); preserveConfig();
    assert(update(1,(uint32_t)on)==OTA_OK && seqAt(0)==3); preserveConfig();

    /* SDK odd/even sequence wrap from B=0xfffe to A=1. */
    OplHeader a,b; memcpy(&a,flash+headersAt[0],sizeof(a)); memcpy(&b,flash+headersAt[1],sizeof(b));
    a.sequence=0xfffd; a.check=byteSum(&a,20); memcpy(flash+headersAt[0],&a,sizeof(a));
    b.sequence=0xfffe; b.check=byteSum(&b,20); memcpy(flash+headersAt[1],&b,sizeof(b));
    assert(update(1,(uint32_t)on)==OTA_OK && seqAt(0)==1); preserveConfig();

    setup(wired,ota,on); failInputAt=4;
    assert(update(0,(uint32_t)on)==OTA_CANCEL && seqAt(0)==1 && flash[headersAt[1]]==0xff);
    setup(wired,ota,on); failProgramAt=0;
    assert(update(0,(uint32_t)on)==OTA_IO && seqAt(0)==1);
    setup(wired,ota,on);
    assert(update(0,(uint32_t)on-1)==OTA_BAD_PACKAGE && eraseCount==0 && seqAt(0)==1);
    setup(wired,ota,on); ota[on/2]^=1;
    assert(update(0,(uint32_t)on)==OTA_VERIFY && seqAt(0)==1); ota[on/2]^=1;
    setup(wired,ota,on);
    OplHeader old; memcpy(&old,flash+headersAt[0],sizeof(old)); old.sequence=5;
    assert(installSlot(0,&old,(uint32_t)on,(uint8_t[PAGE]){0},NULL)==OTA_LAYOUT && eraseCount==0);
    setup(wired,ota,on); failEraseAt=0;
    assert(update(0,(uint32_t)on)==OTA_IO && seqAt(0)==1);
    setup(wired,ota,on); failProgramAt=(int)((m.bytes+PAGE-1)/PAGE)+1;
    assert(update(0,(uint32_t)on)==OTA_COMMIT_UNKNOWN && seqAt(0)==1 && flash[headersAt[1]]==0xff);
    /* Last program was durable even though the controller lost its ACK.
     * The running A cannot overwrite a newer committed B on a second try. */
    setup(wired,ota,on); lostAck=1;
    assert(update(0,(uint32_t)on)==OTA_COMMIT_UNKNOWN && seqAt(1)==2);
    int writes=programCount;
    assert(update(0,(uint32_t)on)==OTA_LAYOUT && programCount==writes);
    setup(wired,ota,on); stuckErase=1; flash[headersAt[1]]=0;
    assert(update(0,(uint32_t)on)==OTA_IO && !programCount);
    setup(wired,ota,on); busy=1;
    assert(update(0,(uint32_t)on)==OTA_BUSY && !signaturePrograms);
    setup(wired,ota,on); flash[slotsAt[0]+300]^=1;
    assert(update(0,(uint32_t)on)==OTA_LAYOUT && !eraseCount);
    setup(wired,ota,on); flash[0]^=1;
    assert(update(0,(uint32_t)on)==OTA_LAYOUT && !eraseCount);
    setup(wired,ota,on); oplIdentity[9]^=1;
    assert(update(0,(uint32_t)on)==OTA_LAYOUT && !eraseCount);
    setup(wired,ota,on); ota[0]^=1;
    assert(update(0,(uint32_t)on)==OTA_BAD_PACKAGE && !eraseCount);
    ota[0]^=1;
    preserveConfig();
    puts("production OTA slot tests passed");
    free(ota); free(wired); return 0;
}
