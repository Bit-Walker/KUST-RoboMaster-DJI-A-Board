#ifndef USER_HOST_PROTOCOL_H
#define USER_HOST_PROTOCOL_H
#include <stdint.h>
#include <string.h>

/* Dedicated UART protocol, independent of host GUI/UDP frames. All words LE.
 * A5 5A, version(1), type, length(u16), payload, CRC16/CCITT-FALSE(u16).
 * CRC covers version/type/length/payload, seed FFFF, polynomial 1021. */
#define HOST_WIRE_VERSION 1U
#define HOST_WIRE_TELEMETRY 1U
#define HOST_WIRE_COMMAND 2U
#define HOST_WIRE_TELEMETRY_PAYLOAD 71U
#define HOST_WIRE_COMMAND_PAYLOAD 22U
#define HOST_WIRE_TELEMETRY_SIZE (HOST_WIRE_TELEMETRY_PAYLOAD + 8U)
#define HOST_WIRE_COMMAND_SIZE (HOST_WIRE_COMMAND_PAYLOAD + 8U)
/* Telemetry flags: bit0 outputs enabled; bit1 any accepted command;
 * bit2 rolling angular-excursion fault. A fresh lease may still be faulted.
 * Capability bits are always present, including while outputs are disabled.
 * Earlier wire v1 firmware did not advertise them: absence means unknown. */
#define HOST_CAP_ROPE_CURRENT_LIMIT (1U << 3)
#define HOST_CAP_MOTION_WINDOW_GUARD (1U << 4)

static inline void HostWire_Put16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static inline void HostWire_Put32(uint8_t *p, uint32_t v) {
    for (unsigned i=0;i<4;i++) p[i]=(uint8_t)(v>>(8*i));
}
static inline uint16_t HostWire_Get16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8)); }
static inline uint32_t HostWire_Get32(const uint8_t *p) {
    return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static inline int32_t HostWire_GetI16(const uint8_t *p) {
    uint16_t v=HostWire_Get16(p); return v<=0x7fffU ? (int32_t)v : (int32_t)v-0x10000;
}
static inline uint16_t HostWire_Crc(const uint8_t *p, uint16_t length) {
    uint16_t crc=0xffffU;
    for (uint16_t i=0;i<length;i++) {
        crc^=(uint16_t)((uint16_t)p[i]<<8);
        for (unsigned b=0;b<8;b++) crc=(uint16_t)((crc<<1)^((crc&0x8000U)?0x1021U:0U));
    }
    return crc;
}
static inline void HostWire_Encode(uint8_t *out, uint8_t type, const uint8_t *payload, uint16_t length) {
    out[0]=0xa5;out[1]=0x5a;out[2]=HOST_WIRE_VERSION;out[3]=type;
    HostWire_Put16(out+4,length);memcpy(out+6,payload,length);
    HostWire_Put16(out+6+length,HostWire_Crc(out+2,(uint16_t)(length+4U)));
}

typedef struct { uint8_t bytes[HOST_WIRE_COMMAND_SIZE]; uint16_t count; } HostWire_Parser;

/* Bounded byte parser. Malformed/partial frames cannot refresh watchdog;
 * resynchronizes by shifting one byte after invalid length/version/CRC. */
static inline int HostWire_Feed(HostWire_Parser *parser, uint8_t byte, int32_t command[9],
                                uint32_t *sequence, uint32_t *host_time) {
    parser->bytes[parser->count++]=byte;
    for (;;) {
        uint8_t *p=parser->bytes;
        if (!parser->count) return 0;
        if (p[0]!=0xa5 || (parser->count>=2 && p[1]!=0x5a)) goto discard;
        if (parser->count<6) return 0;
        if (p[2]!=HOST_WIRE_VERSION || p[3]!=HOST_WIRE_COMMAND || HostWire_Get16(p+4)!=HOST_WIRE_COMMAND_PAYLOAD) goto discard;
        if (parser->count<HOST_WIRE_COMMAND_SIZE) return 0;
        if (HostWire_Get16(p+28)!=HostWire_Crc(p+2,26)) goto discard;
        for (unsigned i=0;i<4;i++) if (p[22+i]>100) goto discard;
        *sequence=HostWire_Get32(p+6);*host_time=HostWire_Get32(p+10);
        for (unsigned i=0;i<4;i++) { command[i]=HostWire_GetI16(p+14+2*i);command[4+i]=p[22+i]; }
        command[8]=HostWire_GetI16(p+26);
        parser->count=0;return 1;
    discard:
        --parser->count;memmove(p,p+1,parser->count);
    }
}
#endif
