/* Last H723 flash sector, excluded by the linker. Append only: no sector erase
 * or long erase stall in a live control loop. A full sector rejects updates. */
#include "drivers/lift/ydmt_speed_store.h"
#include "main.h"
#include <string.h>
#define START 0x080E0000U
#define END   0x08100000U
#define TAG   0x44535031U
typedef struct { uint32_t tag, pair, complement, reserved[5]; } Record;
_Static_assert(sizeof(Record)==32,"H723 flash word");
static uint32_t next;
void YdmtSpeed_Load(uint16_t speed[2])
{
    next=START;
    for (uint32_t addr=START;addr<END;addr+=sizeof(Record)) {
        Record r;
        memcpy(&r,(const void*)addr,sizeof r);
        uint32_t words[8];
        memcpy(words,&r,sizeof words);
        bool blank=true;
        for(unsigned i=0;i<8;i++) if(words[i]!=UINT32_MAX) blank=false;
        if(blank) continue;
        next=addr+sizeof r;
        uint16_t a=(uint16_t)r.pair,b=(uint16_t)(r.pair>>16);
        if(r.tag==TAG && r.complement==~r.pair && a>=10 && a<=3200 && b>=10 && b<=3200) {
            speed[0]=a; speed[1]=b;
        }
    }
}
bool YdmtSpeed_Save(const uint16_t speed[2])
{
    if(next<START || next>=END) return false;
    uint32_t pair=speed[0]|((uint32_t)speed[1]<<16);
    Record r __attribute__((aligned(32)))={TAG,pair,~pair,{0}};
    if(HAL_FLASH_Unlock()!=HAL_OK) return false;
    uint32_t addr=next;
    HAL_StatusTypeDef result=HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,addr,(uint32_t)&r);
    HAL_FLASH_Lock();
    next+=sizeof r;
    return result==HAL_OK && memcmp((const void*)addr,&r,sizeof r)==0;
}
