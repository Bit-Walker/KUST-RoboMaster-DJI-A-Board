/* PC cross-language decoder harness; no STM32 runtime or hardware access. */
#include <stdio.h>
#include <stdlib.h>
#include "../../User_Application/user_host_protocol.h"
int main(int argc, char **argv) {
    if (argc != 2 || strlen(argv[1])%2) return 2;
    HostWire_Parser parser={0};int32_t command[9];uint32_t sequence,host_time;int count=0;
    for (size_t i=0;i<strlen(argv[1]);i+=2) {
        char hex[3]={argv[1][i],argv[1][i+1],0};
        if (HostWire_Feed(&parser,(uint8_t)strtoul(hex,NULL,16),command,&sequence,&host_time)) {
            printf("%u %u",(unsigned)sequence,(unsigned)host_time);
            for(unsigned j=0;j<9;j++)printf(" %d",(int)command[j]);
            puts("");count++;
        }
    }
    return count?0:1;
}
