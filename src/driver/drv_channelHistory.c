/* ChannelHistory v0.2: bounded experimental voltage journal; read-only MCU hook. */
#include "../new_common.h"
#if PLATFORM_BK7231N || WINDOWS
#include "../new_pins.h"
#include "../cmnds/cmd_public.h"
#include "../logging/logging.h"
#include "../httpserver/new_http.h"
#include "../littlefs/our_lfs.h"
#include "drv_public.h"
#define CAP 96
#define SEG 80
#define WIDTH 3
#define STALE 30
typedef struct {
    uint32_t seq, session, tick;
    uint16_t interval, samples[3], stats[3][3], flags, reserved, crc;
} record_t;
typedef char record_size_check[sizeof(record_t)==44 ? 1 : -1];
static record_t records[CAP];
static unsigned used, elapsed, interval, session, seq;
static int channels[3];
static uint32_t sums[3];
static uint16_t lows[3], highs[3], samples[3], values[3];
static unsigned last[3], zeros[3];
static bool seen[3], configured, active, testing, persistent;
static uint16_t flags;
static int disk_slot, disk_count, disk_error;
static unsigned saved;
static uint16_t crc16(const record_t *r) {
    const unsigned char *p=(const unsigned char*)r;
    uint16_t c=0xffff; unsigned i,j;
    for(i=0;i<sizeof(*r)-2;i++){c^=(uint16_t)p[i]<<8;for(j=0;j<8;j++)c=(uint16_t)((c<<1)^((c&0x8000)?0x1021:0));}
    return c;
}
static void reset_window(void) {
    elapsed=0; flags=0;
    memset(sums,0,sizeof(sums)); memset(samples,0,sizeof(samples));
}
static void insert_record(const record_t *r) {
    unsigned i=0;
    while(i<used && records[i].seq<r->seq) ++i;
    if(i<used && records[i].seq==r->seq) return;
    if(used==CAP){if(i==0)return;memmove(records,records+1,(CAP-1)*sizeof(*r));--used;--i;}
    memmove(records+i+1,records+i,(used-i)*sizeof(*r));
    records[i]=*r; ++used;
}
#if ENABLE_LITTLEFS
static const char *path_for(int slot) {
    if(testing)return slot?"chht1.bin":"chht0.bin";
    return slot?"chh1.bin":"chh0.bin";
}
static int scan(int slot,uint32_t *maxseq,int *n) {
    lfs_file_t f; record_t rec; int e,got; uint32_t prev=0;
    *maxseq=0;*n=0; memset(&f,0,sizeof(f));
    e=lfs_file_open(&lfs,&f,path_for(slot),LFS_O_RDONLY);
    if(e==LFS_ERR_NOENT)return 0;
    if(e<0)return e;
    while(*n<SEG){
        got=lfs_file_read(&lfs,&f,&rec,sizeof(rec));
        if(got==0)break;
        if(got!=(int)sizeof(rec)||rec.crc!=crc16(&rec)||rec.seq<=prev||rec.reserved!=0x0201){
            lfs_file_close(&lfs,&f);return LFS_ERR_CORRUPT;
        }
        prev=rec.seq;*maxseq=prev; ++*n;insert_record(&rec);
    }
    return lfs_file_close(&lfs,&f);
}
static int load_disk(void) {
    uint32_t a,b;int na,nb,ea,eb;
    if(!lfs_present())return LFS_ERR_IO;
    used=0;ea=scan(0,&a,&na);eb=scan(1,&b,&nb);
    if(ea<0||eb<0)return ea<0?ea:eb; /* preserve files for inspection */
    seq=a>b?a:b;session=seq+1;
    disk_slot=b>a?1:0;disk_count=disk_slot?nb:na;saved=na+nb;
    return 0;
}
static int save_disk(const record_t *rec) {
    lfs_file_t f;int e,n,close_result,slot=disk_slot;
    bool rotate=disk_count>=SEG;
    if(!lfs_present())return LFS_ERR_IO;
    if(rotate)slot=1-slot;
    memset(&f,0,sizeof(f));
    e=lfs_file_open(&lfs,&f,path_for(slot),LFS_O_WRONLY|LFS_O_CREAT|(rotate?LFS_O_TRUNC:LFS_O_APPEND));
    if(e<0)return e;
    n=lfs_file_write(&lfs,&f,rec,sizeof(*rec));
    close_result=lfs_file_close(&lfs,&f);
    if(n!=(int)sizeof(*rec))return n<0?n:LFS_ERR_IO;
    if(close_result<0)return close_result;
    disk_slot=slot;disk_count=rotate?1:disk_count+1;++saved;
    return 0;
}
#endif
void DRV_ChannelHistory_VoltageReport(int channel,int value) {
    int i;
    if(!active||!configured||testing||value<0||value>65535)return;
    for(i=0;i<WIDTH;i++)if(channels[i]==channel){
        if(!seen[i] || (unsigned)g_secondsElapsed-last[i]>STALE)zeros[i]=0;
        seen[i]=true;last[i]=(unsigned)g_secondsElapsed;values[i]=(uint16_t)value;
        if(value==0){if(zeros[i]<2)++zeros[i];flags|=(uint16_t)(1u<<i);}
        else zeros[i]=0;
    }
}
static commandResult_t config_cmd(const void *ctx,const char *cmd,const char *args,int f) {
    int i,ch[3],s,t=0;
    (void)ctx;(void)f;
    if(!active)return CMD_RES_ERROR;
    Tokenizer_TokenizeString(args,0);
    if(Tokenizer_CheckArgsCountAndPrintWarning(cmd,4))return CMD_RES_NOT_ENOUGH_ARGUMENTS;
    for(i=0;i<4;i++)if(!Tokenizer_IsArgInteger(i))return CMD_RES_BAD_ARGUMENT;
    s=Tokenizer_GetArgInteger(0);if(s<10||s>3600)return CMD_RES_BAD_ARGUMENT;
    for(i=0;i<3;i++){ch[i]=Tokenizer_GetArgInteger(i+1);if(ch[i]<0||ch[i]>=CHANNEL_MAX)return CMD_RES_BAD_ARGUMENT;}
    if(Tokenizer_GetArgsCount()>4){if(!Tokenizer_IsArgInteger(4))return CMD_RES_BAD_ARGUMENT;t=Tokenizer_GetArgInteger(4);if(t!=0&&t!=1)return CMD_RES_BAD_ARGUMENT;}
    persistent=false;disk_error=0;saved=0;used=0;seq=0;session=1;testing=t!=0;
    memcpy(channels,ch,sizeof(ch));interval=(unsigned)s;
    memset(seen,0,sizeof(seen));memset(zeros,0,sizeof(zeros));reset_window();configured=true;
    return CMD_RES_OK;
}
static commandResult_t persist_cmd(const void *ctx,const char *cmd,const char *args,int f) {
    int v;(void)ctx;(void)cmd;(void)f;
    if(!active||!configured)return CMD_RES_ERROR;
    Tokenizer_TokenizeString(args,0);
    if(!Tokenizer_IsArgInteger(0))return CMD_RES_BAD_ARGUMENT;
    v=Tokenizer_GetArgInteger(0);
    if(v==0){persistent=false;return CMD_RES_OK;}
    if(v!=1||(!testing&&interval<60))return CMD_RES_BAD_ARGUMENT;
#if ENABLE_LITTLEFS
    if(persistent)return CMD_RES_OK;
    disk_error=load_disk();if(disk_error<0)return CMD_RES_ERROR;
    persistent=true;reset_window();return CMD_RES_OK;
#else
    return CMD_RES_ERROR;
#endif
}
void DRV_ChannelHistory_Init(void) {
    active=true;configured=false;persistent=false;used=0;reset_window();
    CMD_RegisterCommand("history_config",config_cmd,NULL);
    CMD_RegisterCommand("history_persist",persist_cmd,NULL);
}
void DRV_ChannelHistory_Stop(void){active=false;configured=false;persistent=false;}
void DRV_ChannelHistory_Tick(void) {
    int i;record_t rec;
    if(!configured)return;
    for(i=0;i<WIDTH;i++){
        unsigned v;
        if(testing){int x=CHANNEL_Get(channels[i]);if(x<0||x>65535)continue;v=(unsigned)x;}
        else {
            if(!seen[i]||(unsigned)g_secondsElapsed-last[i]>STALE)continue;
            v=values[i];if(v==0&&zeros[i]<2)continue;
        }
        if(!samples[i]||v<lows[i])lows[i]=(uint16_t)v;
        if(!samples[i]||v>highs[i])highs[i]=(uint16_t)v;
        sums[i]+=v;++samples[i];
    }
    if(++elapsed<interval)return;
    memset(&rec,0,sizeof(rec));rec.seq=++seq;rec.session=session;rec.tick=(uint32_t)g_secondsElapsed;
    rec.interval=(uint16_t)elapsed;rec.flags=flags;rec.reserved=0x0201;
    for(i=0;i<WIDTH;i++){
        rec.samples[i]=samples[i];
        if(samples[i]){rec.stats[i][0]=lows[i];rec.stats[i][1]=(uint16_t)((sums[i]+samples[i]/2)/samples[i]);rec.stats[i][2]=highs[i];}
    }
    rec.crc=crc16(&rec);insert_record(&rec);
#if ENABLE_LITTLEFS
    if(persistent){disk_error=save_disk(&rec);if(disk_error<0){persistent=false;addLogAdv(LOG_ERROR,LOG_FEATURE_CMD,"ChannelHistory disk error %d; persistence stopped",disk_error);}}
#endif
    reset_window();
}
void DRV_ChannelHistory_HTTP(http_request_t *request,int pre) {
    unsigned i,j;
    if(pre)return;
    poststr(request,"<h4>ChannelHistory v0.2</h4>");
    if(!configured){poststr(request,"<p>Not configured</p>");return;}
    hprintf255(request,"<p>%s; %s; %u/%u RAM records; interval %u s; disk writes/loaded %u; error %d</p>",
        testing?"TEST":"LIVE",persistent?"LittleFS":"RAM only",used,CAP,interval,saved,disk_error);
    poststr(request,"<details><summary>History (V min / avg / max; valid ticks)</summary><pre>");
    for(i=0;i<used;i++){
        const record_t *q=&records[i];
        hprintf255(request,"#%u boot%u +%us ",(unsigned)q->seq,(unsigned)q->session,(unsigned)q->tick);
        for(j=0;j<3;j++){
            if(!q->samples[j])poststr(request,"N/A ");
            else hprintf255(request,"%.1f/%.1f/%.1f (%u) ",q->stats[j][0]/10.0,q->stats[j][1]/10.0,q->stats[j][2]/10.0,(unsigned)q->samples[j]);
        }
        hprintf255(request,"zero-mask:%u\n",(unsigned)q->flags);
    }
    poststr(request,"</pre></details>");
}
#endif
