/* OPL1000 A2 internal PMU only. Included by the HAL and the NOR fixture.
 * All writes are relative to the inactive slot chosen here, never a host address.
 * The public SDK flash entry points own the SPI lock for each operation. */
#include <stdint.h>
#include <string.h>

#define SLOT_SIZE 0x39000u
#define SECTOR 4096u
#define PAGE 256u
#define SIGNATURE 0x4f544173u
#define ID_OFFSET (180u + 192u)
#define M0_SIZE 44900u

typedef struct {
    char tag[8];
    uint32_t bytes, crc, sum, identity, config, check;
} OplEnvelope;

typedef struct {
    uint32_t signature;
    uint16_t project, chip, firmware, sequence;
    uint32_t bytes, sum, check;
    OplEnvelope meta;
} OplHeader;

_Static_assert(sizeof(OplEnvelope) == 32 && sizeof(OplHeader) == 56, "OTA ABI");

enum { OTA_OK, OTA_BAD_PACKAGE, OTA_LAYOUT, OTA_IO, OTA_CANCEL, OTA_VERIFY,
       OTA_COMMIT_UNKNOWN, OTA_BUSY };
static const uint32_t headersAt[2] = {0x3000, 0x4000};
static const uint32_t slotsAt[2] = {0x5000, 0x3e000};
static const char family[8] = "OBK2A2I1";

/* Incremental IEEE CRC32. The SDK byte sum alone misses reordered bytes. */
static uint32_t crcPart(uint32_t crc, const void *buf, unsigned len)
{
    const uint8_t *p = buf;
    static const uint32_t lut[16] = {
        0,0x1db71064,0x3b6e20c8,0x26d930ac,0x76dc4190,0x6b6b51f4,0x4db26158,0x5005713c,
        0xedb88320,0xf00f9344,0xd6d6a3e8,0xcb61b38c,0x9b64c2b0,0x86d3d2d4,0xa00ae278,0xbdbdf21c
    };
    crc = ~crc;
    while (len--) {
        crc ^= *p++;
        crc = (crc >> 4) ^ lut[crc & 15];
        crc = (crc >> 4) ^ lut[crc & 15];
    }
    return ~crc;
}

static uint32_t byteSum(const void *buf, unsigned len)
{
    const uint8_t *p = buf;
    uint32_t sum = 0;
    while (len--) sum += *p++;
    return sum;
}

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0]<<24) | ((uint32_t)p[1]<<16) | ((uint32_t)p[2]<<8) | p[3];
}

static int metaOK(const OplEnvelope *m)
{
    return !memcmp(m->tag, family, 8) && m->config == 0xb0000 &&
        m->bytes > ID_OFFSET + 32 + M0_SIZE && m->bytes <= SLOT_SIZE - 4 &&
        !(m->bytes & 3) && crcPart(0, m, 28) == m->check;
}

static int sdkValid(const OplHeader *h)
{
    return h->signature == SIGNATURE && h->sequence && byteSum(h,20) == h->check;
}

static uint16_t nextSeq(uint16_t n) { return n == 0xfffe ? 1 : n+1; }

static int compatible(const OplHeader *h, unsigned slot)
{
    return h->project == 1000 && h->chip == 2 && h->sequence < 0xffff &&
        (h->sequence & 1) != slot && metaOK(&h->meta) &&
        h->bytes == h->meta.bytes && h->sum == h->meta.sum &&
        h->firmware == (uint16_t)h->meta.identity;
}

/* Read the finished image back independently of the stream. Check the fixed
 * patch tables, each M3 record, and the exact paired M0 records from the SDK. */
static int imageOK(uint32_t base, const OplEnvelope *m, uint8_t *buf, int running)
{
    uint32_t pos = 160, crc, sum, tail = m->bytes - M0_SIZE;
    if (!slotRead(base + ID_OFFSET, buf, 32) || memcmp(buf, family, 8) ||
        crcPart(0,buf,32) != m->identity || (running && memcmp(buf, oplIdentity,32))) return 0;
    if (!slotRead(base,buf,pos) || (crc = crcPart(0,buf,pos)) != 0xa798a21b) return 0;
    sum = byteSum(buf,pos);
    for (unsigned i=0; i<2; ++i) {
        if (tail-pos < 24 || !slotRead(base+pos,buf,20)) return 0;
        uint32_t n = be32(buf+8);
        if (be32(buf) != 0x50544348 || be32(buf+4) != 0x40114 ||
            be32(buf+12) != byteSum(buf,12) || be32(buf+16) != (i ? 0x80000400 : 0x4164a0) ||
            n < (i ? 8u : 228u) || (n & 3) || n-4 > (i ? 0x3c00u : 0x29b60u) ||
            n > tail-pos-20) return 0;
        crc = crcPart(crc,buf,20);
        sum += byteSum(buf,20);
        uint32_t check = byteSum(buf+16,4);
        pos += 20;
        n -= 4;
        while (n) {
            unsigned k = n > PAGE ? PAGE : n;
            if (!slotRead(base+pos,buf,k)) return 0;
            crc = crcPart(crc,buf,k);
            uint32_t part = byteSum(buf,k);
            check += part;
            sum += part;
            pos += k;
            n -= k;
        }
        if (!slotRead(base+pos,buf,4) || be32(buf) != check) return 0;
        crc = crcPart(crc,buf,4);
        sum += byteSum(buf,4);
        pos += 4;
    }
    if (pos != tail) return 0;
    uint32_t m0 = 0;
    while (pos < m->bytes) {
        unsigned k = m->bytes-pos > PAGE ? PAGE : m->bytes-pos;
        if (!slotRead(base+pos,buf,k)) return 0;
        crc = crcPart(crc,buf,k);
        m0 = crcPart(m0,buf,k);
        sum += byteSum(buf,k);
        pos += k;
    }
    /* The loader scans up to the slot limit regardless of SDK header length.
     * Check an erased next record marker, including after a shorter update. */
    if (!slotRead(base+pos,buf,4) || be32(buf) != 0xffffffff) return 0;
    return m0 == 0xe6feddc8 && crc == m->crc && sum == m->sum;
}

/* slotInput returns exactly the requested bytes or fails. Caller supplies
 * a page of scratch space and the SDK's cold-boot slot/header snapshot. */
static int installSlot(unsigned active, const void *snapshot, uint32_t length,
                       uint8_t *buf, void *input)
{
    OplHeader old, next = {0};
    if (active > 1 || !slotRead(0,buf,132) || crcPart(0,buf,132) != 0xee7b3fe2)
        return OTA_LAYOUT;
    unsigned dest = 1-active;
    uint32_t header = headersAt[dest], base = slotsAt[dest];
    if (!slotInput(input,(uint8_t *)&next.meta,32)) return OTA_CANCEL;
    if (!metaOK(&next.meta) || length != next.meta.bytes + 32) return OTA_BAD_PACKAGE;
    if (!slotRead(headersAt[active],(uint8_t *)&old,sizeof(old)) ||
        memcmp(&old,snapshot,24) || !sdkValid(&old) || !compatible(&old,active))
        return OTA_LAYOUT;
    OplHeader previous;
    if (!slotRead(header,(uint8_t *)&previous,sizeof(previous))) return OTA_IO;
    if (sdkValid(&previous) && (!compatible(&previous,dest) ||
        nextSeq(previous.sequence) != old.sequence)) return OTA_LAYOUT;
    if (!imageOK(slotsAt[active],&old.meta,buf,1)) return OTA_LAYOUT;
    if (!slotErase(header) || !slotRead(header,buf,sizeof(next))) return OTA_IO;
    for (unsigned i=0; i<sizeof(next); ++i) if (buf[i] != 0xff) return OTA_IO;

    for (uint32_t pos=0; pos<next.meta.bytes; pos+=PAGE) {
        unsigned n = next.meta.bytes-pos > PAGE ? PAGE : next.meta.bytes-pos;
        if (!slotInput(input,buf,n)) return OTA_CANCEL;
        if (!(pos % SECTOR) && !slotErase(base+pos)) return OTA_IO;
        if (!slotProgram(base+pos,buf,n)) return OTA_IO;
        slotProgress(n);
    }
    if (!(next.meta.bytes % SECTOR) && !slotErase(base+next.meta.bytes)) return OTA_IO;
    if (!imageOK(base,&next.meta,buf,0)) return OTA_VERIFY;
    if (!slotReady() || !slotRead(headersAt[active],buf,sizeof(old)) ||
        memcmp(buf,&old,sizeof(old))) return OTA_BUSY;

    next.signature = SIGNATURE;
    next.project = 1000;
    next.chip = 2;
    next.firmware = (uint16_t)next.meta.identity;
    next.sequence = nextSeq(old.sequence);
    next.bytes = next.meta.bytes;
    next.sum = next.meta.sum;
    next.check = byteSum(&next,20);
    if (!slotProgram(header+4,(uint8_t *)&next+4,sizeof(next)-4) ||
        !slotRead(header,buf,sizeof(next)) || be32(buf) != 0xffffffff ||
        memcmp(buf+4,(uint8_t *)&next+4,sizeof(next)-4)) return OTA_IO;
    /* This is the only activation point. A lost final acknowledgement
     * can mean success. Never allow another update before a cold restart. */
    if (!slotProgram(header,(uint8_t *)&next,4) ||
        !slotRead(header,buf,sizeof(next)) || memcmp(buf,&next,sizeof(next)))
        return OTA_COMMIT_UNKNOWN;
    return OTA_OK;
}
