/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Meizu21Battmgr.h"

/* M2461 wire property IDs from a934734/meizu21-kernel qti_battery_charger.c
 * (fixed off-by-one vs houji for BATT_TEMP=12, CHG_COUNTER=14, CYCLE_COUNT=15, DESIGN=16, FULL=17). */
static const struct {uint32_t opcode, property;} fields[Meizu21BmFields] = {
    {0x30,4}, {0x30,2}, {0x30,0}, {0x32,0}, {0x30,7}, {0x30,12},
    {0x30,9}, {0x30,14}, {0x30,17}, {0x30,16}, {0x30,15}, {0x30,11}
};
static void put(uint8_t *p,uint32_t v){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(v>>(8*i));}
static uint32_t get(const uint8_t *p){return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;}
static void header(uint8_t *p,uint32_t op){put(p,MEIZU21_BM_OWNER);put(p+4,1);put(p+8,op);}

void meizu21_battmgr_init(Meizu21Battmgr *b){
    for(size_t i=0;i<sizeof(*b);i++)((uint8_t *)b)[i]=0;
}
void meizu21_battmgr_disconnect(Meizu21Battmgr *b){
    b->valid=b->pending_valid=0;b->sampled_ms=0;b->active=b->awaiting=0;
}
int meizu21_battmgr_begin(Meizu21Battmgr *b){
    if(b->active)return 0;
    b->pending_valid=0;b->pending_first_ms=0;b->cursor=0;b->active=1;b->awaiting=0;
    for(unsigned i=0;i<Meizu21BmFields;i++)b->pending[i]=0;
    return 1;
}
uint32_t meizu21_battmgr_request(Meizu21Battmgr *b,uint8_t out[24]){
    if(!b->active||b->awaiting||b->cursor>=Meizu21BmFields||!out)return 0;
    header(out,fields[b->cursor].opcode);put(out+12,0);put(out+16,fields[b->cursor].property);put(out+20,0);
    b->awaiting=1;return 24;
}
uint32_t meizu21_battmgr_subscribe(uint8_t out[28]){
    /* MiCode battery_chg_notify_enable uses MSG_TYPE_NOTIFY and a zeroed
     * payload. This differs from the older sheng request-type subscription. */
    header(out,4);put(out+4,2);put(out+12,0);put(out+16,0);put(out+20,0);put(out+24,0);return 28;
}
uint32_t meizu21_battmgr_set_charge_limit(uint8_t out[MEIZU21_BM_REQUEST_BYTES], uint32_t fcc_ua){
    if(!out)return 0;
    header(out,MEIZU21_BM_OP_SET);put(out+12,0);put(out+16,MEIZU21_BM_PROP_CHG_CTRL_LIM);put(out+20,fcc_ua);
    return MEIZU21_BM_REQUEST_BYTES;
}
uint32_t meizu21_battmgr_shutdown_notify(uint8_t out[MEIZU21_BM_SHUTDOWN_BYTES]){
    if(!out)return 0;
    header(out,MEIZU21_BM_OP_SHUTDOWN);put(out+4,2);
    return MEIZU21_BM_SHUTDOWN_BYTES;
}
uint32_t meizu21_battery_soc_mapping(uint32_t raw_soc){
    if(raw_soc>9799u)return 10000u;
    if(raw_soc>=8300u)return (((raw_soc-8300u)/150u)*100u+9000u)&0xfffcu;
    if(raw_soc>=5300u)return ((raw_soc-5300u)/100u)*100u+6000u;
    if(raw_soc>=4000u)return ((raw_soc-4000u)/65u)*100u+4000u;
    return (raw_soc/100u)*100u;
}
uint32_t meizu21_battmgr_thermal_fcc_ua(uint32_t prev_tier, int32_t batt_temp_centi_c, int32_t batt_temp_valid,
                                        int32_t soc_max_deci_c, uint32_t max_fcc_ua, uint32_t *next_tier_out){
    uint32_t cap = (max_fcc_ua >= 500000u && max_fcc_ua <= 12000000u) ? max_fcc_ua : 3000000u;
    uint32_t tier = prev_tier;
    if(batt_temp_valid && (batt_temp_centi_c >= 4500 || batt_temp_centi_c <= 0)) tier = 3u;
    else if(tier >= 3u) tier = (batt_temp_valid && batt_temp_centi_c <= 4300 && batt_temp_centi_c >= 200) ? 2u : 3u;
    if(tier < 3u) {
        if((batt_temp_valid && batt_temp_centi_c >= 4200) || soc_max_deci_c >= 850) tier = 2u;
        else if(tier == 2u) tier = ((!batt_temp_valid || batt_temp_centi_c <= 4000) && soc_max_deci_c <= 800) ? 1u : 2u;
    }
    if(tier < 2u) {
        if((batt_temp_valid && batt_temp_centi_c >= 3900) || soc_max_deci_c >= 750) tier = 1u;
        else if(tier == 1u) tier = ((!batt_temp_valid || batt_temp_centi_c <= 3700) && soc_max_deci_c <= 700) ? 0u : 1u;
    }
    if(next_tier_out) *next_tier_out = tier;
    uint32_t target = cap;
    if(tier >= 3u) target = 500000u;
    else if(tier == 2u) target = 1000000u;
    else if(tier == 1u) target = 2000000u;
    return target < cap ? target : cap;
}
static int advance(Meizu21Battmgr *b,uint64_t now){
    b->awaiting=0;
    if(++b->cursor<Meizu21BmFields)return Meizu21BmAnswer;
    b->active=0;b->cycles++;
    b->valid=b->pending_valid;
    for(unsigned i=0;i<Meizu21BmFields;i++)b->value[i]=b->pending[i];
    /* Optional properties may time out after the essential replies arrived.
     * Finishing that work must not make those older readings appear fresh. */
    b->sampled_ms=b->pending_first_ms;
    if(now<b->sampled_ms)b->valid=0;
    return Meizu21BmCycleDone;
}
static int valid(unsigned field,int32_t v){
    switch(field){
    case Meizu21BmCapacity:return v>=0&&v<=10000;
    case Meizu21BmPresent:case Meizu21BmUsbOnline:return v==0||v==1;
    case Meizu21BmStatus:return v>=1&&v<=4; /* UNKNOWN does not establish power state. */
    case Meizu21BmVoltage:return v>0&&v<=6000000;
    case Meizu21BmTemperature:return v>=-4000&&v<=12500;
    case Meizu21BmCurrent:return v>=-20000000&&v<=20000000;
    case Meizu21BmCharge:return v>=0&&v<=20000000;
    case Meizu21BmFull:case Meizu21BmDesign:return v>0&&v<=20000000;
    case Meizu21BmCycles:return v>=0&&v<=10000;
    case Meizu21BmChgLimMax:return v>=500000&&v<=12000000;
    default:return 0;
    }
}
int meizu21_battmgr_receive(Meizu21Battmgr *b,const uint8_t *p,uint32_t n,uint64_t now){
    if(!p||n<12||get(p)!=MEIZU21_BM_OWNER){b->ignored++;return 0;}
    uint32_t type=get(p+4),op=get(p+8);
    if(n==16&&type==2&&op==7){
        uint32_t event=get(p+12);
        if(event==0x30||event==0x32||event==0x80){b->notifications++;return Meizu21BmNotification;}
    }
    if(n!=24||type!=1||!b->active||!b->awaiting||b->cursor>=Meizu21BmFields||
       op!=fields[b->cursor].opcode||get(p+12)!=fields[b->cursor].property){b->ignored++;return 0;}
    b->responses++;
    /* Preserve Linux's signed raw current. The publisher must establish this
     * board's charge/discharge polarity before presenting an amperage value. */
    int32_t v=(int32_t)get(p+16);
    if(!get(p+20)&&valid(b->cursor,v)){
        if((MEIZU21_BM_REQUIRED&(1u<<b->cursor))&&!(b->pending_valid&MEIZU21_BM_REQUIRED))
            b->pending_first_ms=now;
        b->pending[b->cursor]=v;b->pending_valid|=1u<<b->cursor;
    }else{
        b->errors++;
        if(MEIZU21_BM_REQUIRED&(1u<<b->cursor))b->valid=0;
    }
    return advance(b,now);
}
int meizu21_battmgr_timeout(Meizu21Battmgr *b,uint64_t now){
    if(!b->active||!b->awaiting||b->cursor>=Meizu21BmFields)return 0;
    b->timeouts++;
    if(MEIZU21_BM_REQUIRED&(1u<<b->cursor))b->valid=0;
    return advance(b,now);
}
int meizu21_battmgr_skip_optional(Meizu21Battmgr *b,uint64_t now){
    if(!b->active || b->awaiting || b->cursor>=Meizu21BmFields ||
       (MEIZU21_BM_REQUIRED&(1u<<b->cursor)))return 0;
    return advance(b,now);
}
int meizu21_battmgr_fresh(const Meizu21Battmgr *b,uint64_t now){
    return (b->valid&MEIZU21_BM_REQUIRED)==MEIZU21_BM_REQUIRED&&now>=b->sampled_ms&&now-b->sampled_ms<=MEIZU21_BM_FRESH_MS;
}
