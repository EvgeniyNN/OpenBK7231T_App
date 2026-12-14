/* ChannelHistory v0.3: bounded voltage journal with offline UI; read-only MCU hook. */
#include "../new_common.h"
#if PLATFORM_BK7231N || WINDOWS
#include "../new_pins.h"
#include "../cmnds/cmd_public.h"
#include "../logging/logging.h"
#include "../httpserver/new_http.h"
#include "../littlefs/our_lfs.h"
#include "drv_public.h"
#define CAP 160
#define SEG 80
#define WIDTH 3
#define STALE 60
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
static unsigned last[3], zeros[3], last_query;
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
    if(rotate) {
        unsigned keep_from=rec->seq-SEG;
        unsigned drop=0;
        while(drop<used && records[drop].seq<keep_from)++drop;
        if(drop){memmove(records,records+drop,(used-drop)*sizeof(*rec));used-=drop;}
        saved=used;
    } else ++saved;
    disk_slot=slot;disk_count=rotate?1:disk_count+1;
    return 0;
}
#endif

#define AUX_CAP 96
#define AUX_SEG 48
enum { EV_SESSION=1, EV_PHASE=2, EV_RANGE=3, EV_TELEMETRY=4, EV_RELAY=5, EV_FAULT=6, EV_ENERGY_IN=7, EV_ENERGY_OUT=8, EV_COUNTER_RESET=9 };
typedef struct {
    uint32_t seq, session, tick, value, delta;
    uint16_t kind, source, tag, crc;
} aux_t;
typedef char aux_size_check[sizeof(aux_t)==28?1:-1];
static aux_t aux[AUX_CAP];
static unsigned aux_used,aux_seq,aux_session,aux_pending,aux_slot,aux_count,aux_lost;
static int aux_error, fs_used=-1, fs_total=-1;
static unsigned fs_checked, aux_retry;
static bool aux_retry_safe;
static bool aux_disk,aux_enabled;
static uint32_t dp_value[4],dp_stamp[4],energy_base[2];
static bool dp_seen[4],energy_seen[2];
static unsigned phase_state[3],range_state[3],telemetry_state,relay_state;
static uint32_t fault_state;
static bool fault_seen;
static unsigned query_period=10;
static uint16_t aux_crc(const aux_t *q) {
    const unsigned char *p=(const unsigned char*)q;
    uint16_t c=0xffff;unsigned i,j;
    for(i=0;i<sizeof(*q)-2;i++){c^=(uint16_t)p[i]<<8;for(j=0;j<8;j++)c=(uint16_t)((c<<1)^((c&0x8000)?0x1021:0));}
    return c;
}
static void aux_insert(const aux_t *q) {
    unsigned i=0;
    while(i<aux_used&&aux[i].seq<q->seq)++i;
    if(i<aux_used&&aux[i].seq==q->seq)return;
    if(aux_used==AUX_CAP){if(!i)return;memmove(aux,aux+1,(AUX_CAP-1)*sizeof(*q));--aux_used;--i;}
    memmove(aux+i+1,aux+i,(aux_used-i)*sizeof(*q));aux[i]=*q;++aux_used;
}
static void aux_add(unsigned kind,unsigned source,uint32_t value,uint32_t delta) {
    aux_t q;
    if(!aux_enabled||testing)return;
    memset(&q,0,sizeof(q));q.seq=++aux_seq;q.session=aux_session;q.tick=(uint32_t)g_secondsElapsed;
    q.kind=(uint16_t)kind;q.source=(uint16_t)source;q.value=value;q.delta=delta;q.tag=0x0501;q.crc=aux_crc(&q);
    if(aux_pending>=AUX_CAP){++aux_lost;--aux_pending;}
    aux_insert(&q);++aux_pending;
}
#if ENABLE_LITTLEFS
static const char *aux_path(unsigned slot){return slot?"chhe1.bin":"chhe0.bin";}
static int aux_scan(unsigned slot,unsigned *maxseq,unsigned *count) {
    lfs_file_t f;aux_t q;int n,e;
    *maxseq=0;*count=0;memset(&f,0,sizeof(f));
    e=lfs_file_open(&lfs,&f,aux_path(slot),LFS_O_RDONLY);
    if(e==LFS_ERR_NOENT)return 0;
    if(e<0)return e;
    while(*count<AUX_SEG){
        n=lfs_file_read(&lfs,&f,&q,sizeof(q));if(!n)break;
        if(n!=(int)sizeof(q)||q.tag!=0x0501||q.crc!=aux_crc(&q)||q.seq<=*maxseq){lfs_file_close(&lfs,&f);return LFS_ERR_CORRUPT;}
        *maxseq=q.seq;++*count;aux_insert(&q);
    }
    return lfs_file_close(&lfs,&f);
}
static int aux_load(void) {
    unsigned a,b,na,nb;int e;
    aux_used=0;aux_pending=0;
    e=aux_scan(0,&a,&na);if(e<0)return e;
    e=aux_scan(1,&b,&nb);if(e<0)return e;
    aux_seq=a>b?a:b;aux_session=aux_seq+1;aux_slot=b>a?1:0;aux_count=aux_slot?nb:na;
    return 0;
}
static void fs_refresh(void) {
    fs_used=fs_total=-1;
    if(lfs_present()){fs_total=(int)lfs.cfg->block_count;fs_used=(int)lfs_fs_size(&lfs);}
}
static int aux_write(const aux_t *q) {
    lfs_file_t f;int e,n,c;unsigned slot=aux_slot;bool rotate=aux_count>=AUX_SEG;
    aux_retry_safe=false;
    if(!lfs_present())return LFS_ERR_IO;
    fs_refresh();if(fs_used<0)return fs_used;
    /* Leave two blocks for existing journal and filesystem metadata/COW. */
    if(fs_used+2>=fs_total){aux_retry_safe=true;return LFS_ERR_NOSPC;}
    if(rotate)slot=1-slot;
    memset(&f,0,sizeof(f));e=lfs_file_open(&lfs,&f,aux_path(slot),LFS_O_WRONLY|LFS_O_CREAT|(rotate?LFS_O_TRUNC:LFS_O_APPEND));
    if(e<0)return e;
    n=lfs_file_write(&lfs,&f,q,sizeof(*q));c=lfs_file_close(&lfs,&f);
    if(n!=(int)sizeof(*q))return n<0?n:LFS_ERR_IO;
    if(c<0)return c;
    aux_slot=slot;aux_count=rotate?1:aux_count+1;return 0;
}
#endif
static void aux_reset(void) {
    aux_enabled=false;aux_disk=false;aux_used=aux_pending=aux_seq=aux_lost=0;aux_error=0;aux_session=1;aux_retry_safe=false;aux_retry=0;fs_used=fs_total=-1;fs_checked=0;
    memset(dp_seen,0,sizeof(dp_seen));memset(energy_seen,0,sizeof(energy_seen));
    memset(phase_state,0,sizeof(phase_state));memset(range_state,0,sizeof(range_state));
    telemetry_state=relay_state=0;fault_seen=false;
}
/* Only validated, incoming MCU reports, not locally commanded channel values. */
void DRV_ChannelHistory_DPReport(int id,unsigned value) {
    int k=id==16?0:id==9?1:id==1?2:id==110?3:-1;
    if(k<0||!active||!configured||testing||!aux_enabled)return;
    if(k==0&&value>1)return;
    if(k==0){
        unsigned state=value+1;
        if(relay_state!=state){aux_add(EV_RELAY,16,value,relay_state?relay_state-1:0xffffffffu);relay_state=state;}
    } else if(k==1){
        if(!fault_seen||fault_state!=value){aux_add(EV_FAULT,9,value,fault_seen?fault_state:0xffffffffu);fault_seen=true;fault_state=value;}
    }
    if(k>=2 && dp_seen[k] && (unsigned)g_secondsElapsed-dp_stamp[k]>STALE)energy_seen[k-2]=false;
    if(k>=2 && dp_seen[k] && value<dp_value[k]){aux_add(EV_COUNTER_RESET,id,value,dp_value[k]);energy_seen[k-2]=false;}
    dp_seen[k]=true;dp_value[k]=value;dp_stamp[k]=(unsigned)g_secondsElapsed;
}
static void aux_tick(void) {
    unsigned i,now=(unsigned)g_secondsElapsed,any=0;
    if(!aux_enabled||testing)return;
    for(i=0;i<3;i++){
        unsigned st,r;
        if(!seen[i]||now-last[i]>STALE)continue;
        any=1;
        if(values[i]==0&&zeros[i]<2)continue;
        st=values[i]?2:1;
        if(phase_state[i]!=st){aux_add(EV_PHASE,i+1,values[i],st);phase_state[i]=st;}
        r=values[i]<1200?1:values[i]>3000?3:2;
        if(range_state[i]!=r){aux_add(EV_RANGE,i+1,values[i],r);range_state[i]=r;}
    }
    if(!any && !telemetry_state && now-last_query<STALE) {
        /* Initial no-data state is not a communication loss. */
    }
    if(any&&telemetry_state!=2){aux_add(EV_TELEMETRY,0,1,0);telemetry_state=2;}
    else if(!any&&telemetry_state==2){aux_add(EV_TELEMETRY,0,0,0);telemetry_state=1;}
#if ENABLE_LITTLEFS
    /* One record per second; no flash writes in the UART parser. */
    if(now-fs_checked>=30){fs_checked=now;fs_refresh();}
    if(!aux_disk&&persistent&&aux_retry_safe&&now-aux_retry>=60){aux_retry=now;fs_refresh();if(fs_used>=0&&fs_used+2<fs_total)aux_disk=true;}
    if(aux_disk&&aux_pending){
        int e=aux_write(&aux[aux_used-aux_pending]);
        if(e<0){aux_error=e;aux_disk=false;aux_retry=now;}else {--aux_pending;aux_error=0;}
    }
#endif
}
static void aux_energy(void) {
    unsigned i,now=(unsigned)g_secondsElapsed;
    if(!aux_enabled||testing)return;
    for(i=0;i<2;i++){
        uint32_t v;
        if(!dp_seen[i+2]||now-dp_stamp[i+2]>STALE){energy_seen[i]=false;continue;}
        v=dp_value[i+2];
        if(!energy_seen[i]){energy_base[i]=v;energy_seen[i]=true;aux_add(i?EV_ENERGY_OUT:EV_ENERGY_IN,i?110:1,v,0xffffffffu);continue;}
        if(v<energy_base[i]){aux_add(EV_COUNTER_RESET,i?110:1,v,energy_base[i]);aux_add(i?EV_ENERGY_OUT:EV_ENERGY_IN,i?110:1,v,0xffffffffu);}
        else aux_add(i?EV_ENERGY_OUT:EV_ENERGY_IN,i?110:1,v,v-energy_base[i]);
        energy_base[i]=v;
    }
}

/* Called from the existing TuyaMCU second callback, not HTTP. */
bool DRV_ChannelHistory_ShouldQuery(void) {
    unsigned now=(unsigned)g_secondsElapsed;
    if(!active||!configured||testing)return false;
    if(now-last_query<query_period)return false;
    last_query=now;
    return true;
}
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
    persistent=false;aux_reset();disk_error=0;saved=0;used=0;seq=0;session=1;testing=t!=0;
    memcpy(channels,ch,sizeof(ch));interval=(unsigned)s;
    memset(seen,0,sizeof(seen));memset(zeros,0,sizeof(zeros));reset_window();last_query=(unsigned)g_secondsElapsed-10u;configured=true;
    return CMD_RES_OK;
}
static commandResult_t persist_cmd(const void *ctx,const char *cmd,const char *args,int f) {
    int v;(void)ctx;(void)cmd;(void)f;
    if(!active||!configured)return CMD_RES_ERROR;
    Tokenizer_TokenizeString(args,0);
    if(!Tokenizer_IsArgInteger(0))return CMD_RES_BAD_ARGUMENT;
    v=Tokenizer_GetArgInteger(0);
    if(v==0){persistent=false;aux_disk=false;aux_retry_safe=false;return CMD_RES_OK;}
    if(v!=1||(!testing&&interval<60))return CMD_RES_BAD_ARGUMENT;
#if ENABLE_LITTLEFS
    if(persistent)return CMD_RES_OK;
    disk_error=load_disk();if(disk_error<0)return CMD_RES_ERROR;
    persistent=true;reset_window();
    if(!testing){fs_refresh();aux_error=aux_load();aux_enabled=true;aux_disk=aux_error==0;aux_add(EV_SESSION,0,0,0);}
    return CMD_RES_OK;
#else
    return CMD_RES_ERROR;
#endif
}
void DRV_ChannelHistory_Init(void) {
    active=true;configured=false;persistent=false;used=0;aux_reset();reset_window();
    CMD_RegisterCommand("history_config",config_cmd,NULL);
    CMD_RegisterCommand("history_persist",persist_cmd,NULL);
}
void DRV_ChannelHistory_Stop(void){active=false;configured=false;persistent=false;aux_enabled=false;aux_disk=false;}
void DRV_ChannelHistory_Tick(void) {
    int i;record_t rec;
    if(!configured)return;
    aux_tick();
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
    aux_energy();
#if ENABLE_LITTLEFS
    if(persistent){disk_error=save_disk(&rec);if(disk_error<0){persistent=false;aux_disk=false;addLogAdv(LOG_ERROR,LOG_FEATURE_CMD,"ChannelHistory disk error %d; persistence stopped",disk_error);}}
#endif
    reset_window();
}

/* Copy under driver mutex, then release before potentially slow HTTP sends.
 * No disk access and no channel writes from these endpoints. */
extern bool DRV_Mutex_Take(int del);
extern void DRV_Mutex_Free(void);
typedef struct {
    unsigned n, interval, saved;
    int error;
    bool test, persist, ready;
    record_t data[CAP];
} history_snapshot_t;

static history_snapshot_t *snapshot(void) {
    history_snapshot_t *s = (history_snapshot_t *)os_malloc(sizeof(*s));
    if (!s) return NULL;
    if (!DRV_Mutex_Take(100)) { os_free(s); return NULL; }
    s->ready = active && configured;
    s->n = s->ready ? used : 0;
    s->interval = interval; s->saved = saved; s->error = disk_error;
    s->test = testing; s->persist = persistent;
    memcpy(s->data, records, s->n * sizeof(record_t));
    DRV_Mutex_Free();
    return s;
}
static void write_csv(http_request_t *request, const history_snapshot_t *s) {
    unsigned i,j;
    poststr(request,"seq,session,uptime_s,interval_s,L1_min_V,L1_avg_V,L1_max_V,L1_valid,L2_min_V,L2_avg_V,L2_max_V,L2_valid,L3_min_V,L3_avg_V,L3_max_V,L3_valid,zero_mask\r\n");
    for(i=0;i<s->n;i++) {
        const record_t *q=&s->data[i];
        hprintf255(request,"%u,%u,%u,%u",(unsigned)q->seq,(unsigned)q->session,(unsigned)q->tick,(unsigned)q->interval);
        for(j=0;j<3;j++) {
            if(q->samples[j]) hprintf255(request,",%.1f,%.1f,%.1f,%u",q->stats[j][0]/10.0,q->stats[j][1]/10.0,q->stats[j][2]/10.0,(unsigned)q->samples[j]);
            else poststr(request,",,,,0");
        }
        hprintf255(request,",%u\r\n",(unsigned)q->flags);
    }
}
int DRV_ChannelHistory_CSV(http_request_t *request) {
    history_snapshot_t *s=snapshot();
    if(!s) { request->responseCode=503;http_setup(request,httpMimeTypeText);poststr(request,"History busy or out of memory");return poststr(request,NULL); }
    http_setup(request,"text/csv; charset=utf-8");
    write_csv(request,s);
    os_free(s);return poststr(request,NULL);
}

static const char *event_name(unsigned k){
    switch(k){case EV_SESSION:return "SESSION_START";case EV_PHASE:return "PHASE_STATE";case EV_RANGE:return "SCALE_RANGE";case EV_TELEMETRY:return "VOLTAGE_TELEMETRY";case EV_RELAY:return "RELAY_REPORT";case EV_FAULT:return "FAULT_MASK";case EV_ENERGY_IN:return "ENERGY_IN";case EV_ENERGY_OUT:return "ENERGY_OUT";case EV_COUNTER_RESET:return "COUNTER_DECREASE";default:return "UNKNOWN";}
}
int DRV_ChannelHistory_EventsCSV(http_request_t *request){
    aux_t *copy;unsigned i,n;
    copy=(aux_t*)os_malloc(sizeof(aux));
    if(!copy){request->responseCode=503;http_setup(request,httpMimeTypeText);poststr(request,"Out of memory");return poststr(request,NULL);}
    if(!DRV_Mutex_Take(100)){os_free(copy);request->responseCode=503;http_setup(request,httpMimeTypeText);poststr(request,"Busy");return poststr(request,NULL);}
    n=aux_used;memcpy(copy,aux,n*sizeof(*copy));DRV_Mutex_Free();
    http_setup(request,"text/csv; charset=utf-8");
    poststr(request,"seq,session,uptime_s,event,source,value,detail\r\n");
    for(i=0;i<n;i++){
        aux_t *q=&copy[i];
        hprintf255(request,"%u,%u,%u,%s,%u,%u,%u\r\n",(unsigned)q->seq,(unsigned)q->session,(unsigned)q->tick,event_name(q->kind),(unsigned)q->source,(unsigned)q->value,(unsigned)q->delta);
    }
    os_free(copy);return poststr(request,NULL);
}
int DRV_ChannelHistory_EventsPage(http_request_t *request){
    http_setup(request,httpMimeTypeHTML);http_html_start(request,"Events and energy");
    poststr(request,
        "<h2 id='title'>Events / Energy</h2><p><a href='/api/history'>Voltage history</a> | <a href='/api/events'>Events</a> | <a href='/api/energy'>Energy</a> | <a href"
        "='/api/events.csv' download='events-energy.csv'>Download CSV</a> | <button id='refresh'>Refresh</button></p><p id='status'></p><p id='energy'></p><div id='plot'"
        " style='background:#182833'></div><p>Energy bars: blue consumed, green produced; kWh per known interval, sequence order, not calendar time. Unknown deltas are o"
        "mitted.</p><label>Filter <select id='filter'></select></label><table id='events'><thead><tr><th>#</th><th>Session / uptime</th><th>Event</th></tr></thead><tbody"
        "></tbody></table><details><summary>CSV legend</summary><p>seq: sequence; session: logging session; uptime_s: seconds since boot; event: type; source: phase or D"
        "P; value/detail: raw event data.</p><p>PHASE_STATE: 0.1 V, detail 1 absent / 2 present. SCALE_RANGE: 0.1 V, detail 1 below 120 V / 2 in range / 3 above 300 V (n"
        "ot protection limits). VOLTAGE_TELEMETRY: 0 lost / 1 present. RELAY_REPORT: 0/1 and previous state. FAULT_MASK: DP9 and previous mask, bit meanings unverified.<"
        "/p><p>ENERGY_IN/OUT: total and delta in 0.01 kWh. 4294967295: unknown delta or previous state. COUNTER_DECREASE: new and previous totals. SESSION_START: logging"
        " session, not necessarily boot.</p></details>");
    poststr(request,
        "<script>(function(){var rows=[],isEnergy=location.pathname.endsWith('/energy'),U=4294967295;function el(x){return document.getElementById(x)}function en(r){retu"
        "rn r[3]==='ENERGY_IN'||r[3]==='ENERGY_OUT'}function time(n){return [Math.floor(n/3600),Math.floor(n/60)%60,n%60].map(x=>String(x).padStart(2,'0')).join(':')}fun"
        "ction hex(n){return '0x'+(n>>>0).toString(16).toUpperCase().padStart(8,'0')}function kwh(n){return (n/100).toFixed(2)+' kWh'}function describe(r){var e=r[3],s=+"
        "r[4],v=+r[5],a=+r[6];switch(e){case 'SESSION_START':return 'Logging session started';case 'PHASE_STATE':return 'L'+s+(a===1?' absent':' present')+' ('+(v/10).to"
        "Fixed(1)+' V)';case 'SCALE_RANGE':return 'L'+s+' '+({1:'below scale',2:'within scale',3:'above scale'}[a]||'?')+' ('+(v/10).toFixed(1)+' V)';case 'VOLTAGE_TELEM"
        "ETRY':return v?'Voltage telemetry available':'Voltage telemetry lost';case 'RELAY_REPORT':return 'Relay '+(v?'ON':'OFF')+(a===U?' (initial report)':'');case 'FA"
        "ULT_MASK':return 'DP9 '+hex(v)+(a===U?' (initial report)':' / previous '+hex(a));case 'COUNTER_DECREASE':return 'DP'+s+' counter decreased: '+kwh(a)+' to '+kwh("
        "v);case 'ENERGY_IN':case 'ENERGY_OUT':return (e==='ENERGY_IN'?'Consumed':'Produced')+': '+kwh(v)+' total; '+(a===U?'delta unknown':'delta '+kwh(a));default:retu"
        "rn e+' '+v+' / '+a}}function svg(tag,attrs){var e=document.createElementNS('http://www.w3.org/2000/svg',tag);Object.keys(attrs).forEach(k=>e.setAttribute(k,attr"
        "s[k]));return e}function chart(){var host=el('plot');host.textContent='';var a=rows.filter(en),max=Math.max(0.01,...a.filter(r=>+r[6]!==U).map(r=>+r[6]/100));if"
        "(!a.length){host.textContent='No energy records';return}var w=800,h=220,g=svg('svg',{viewBox:'0 0 800 220',style:'width:100%;min-width:320px'});host.appendChild"
        "(g);for(var j=0;j<=4;j++){var y=190-j*42;g.appendChild(svg('line',{x1:55,x2:790,y1:y,y2:y,stroke:'#456'}));var t=svg('text',{x:50,y:y+4,'text-anchor':'end',fill"
        ":'#ddd','font-size':11});t.textContent=(max*j/4).toFixed(2);g.appendChild(t)}var step=730/a.length;a.forEach((r,i)=>{if(+r[6]===U)return;var val=+r[6]/100,bh=va"
        "l/max*168,b=svg('rect',{x:57+i*step,y:190-Math.max(1,bh),width:Math.max(1,step-1),height:Math.max(1,bh),fill:r[3]==='ENERGY_IN'?'#64b5f6':'#81c784'});var t=svg("
        "'title',{});t.textContent='#'+r[0]+' '+describe(r);b.appendChild(t);g.appendChild(b)})}function draw(){var b=el('events').tBodies[0],tot=[0,0],num=[0,0],filter="
        "el('filter').value;b.textContent='';rows.forEach(r=>{if(en(r)&&+r[6]!==U){var i=r[3]==='ENERGY_IN'?0:1;tot[i]+=+r[6];num[i]++}});el('energy').textContent='Known"
        " retained deltas: consumed '+(num[0]?kwh(tot[0]):'N/A')+'; produced '+(num[1]?kwh(tot[1]):'N/A');rows.slice().reverse().filter(r=>isEnergy?(en(r)||r[3]==='COUNT"
        "ER_DECREASE'):!en(r)).filter(r=>filter==='all'||r[3]===filter).forEach(r=>{var tr=b.insertRow();[r[0],r[1]+' / '+time(+r[2]),describe(r)].forEach(v=>tr.insertCe"
        "ll().textContent=v)});if(isEnergy)chart()}function load(){fetch('/api/events.csv',{cache:'no-store'}).then(r=>{if(!r.ok)throw Error(r.status);return r.text()})."
        "then(t=>{rows=t.trim().split(/\\r?\\n/).slice(1).map(s=>s.split(',')).filter(r=>r.length===7);el('status').textContent=rows.length+' retained records (RAM and dis"
        "k)';draw()}).catch(e=>el('status').textContent='Read failed: '+e)}el('title').textContent=isEnergy?'Energy history':'Event history';el('plot').style.display=isE"
        "nergy?'block':'none';el('filter').innerHTML=(isEnergy?['all','ENERGY_IN','ENERGY_OUT','COUNTER_DECREASE']:['all','SESSION_START','PHASE_STATE','SCALE_RANGE','VO"
        "LTAGE_TELEMETRY','RELAY_REPORT','FAULT_MASK','COUNTER_DECREASE']).map(s=>'<option>'+s+'</option>').join('');el('filter').onchange=draw;el('refresh').onclick=loa"
        "d;load()})();</script></body></html>");
    return poststr(request,NULL);
}

int DRV_ChannelHistory_Page(http_request_t *request) {
    http_setup(request,httpMimeTypeHTML);
    http_html_start(request,"Voltage history");
    poststr(request,"<h2>ChannelHistory v0.5.1</h2><p id='info'>Loading...</p>"
        "<p><button id='refresh'>Refresh</button> <a href='/api/history.csv' download='voltage-history.csv'>Download CSV</a> | <a href='/api/events'>Events</a> | <a href='/api/energy'>Energy</a></p>"
        "<details><summary>CSV format / Field legend</summary><p>seq: record number; session: logging session ID (not boot count); uptime_s: device uptime at record end, seconds; interval_s: aggregation interval in seconds.</p>"
        "<p>L1_min_V, L1_avg_V, L1_max_V: minimum, arithmetic mean, maximum voltage in V. L1_valid: number of valid one-second samples. L2 and L3 use the same four fields for their phases. Blank voltages mean no valid samples, not zero.</p>"
        "<p>zero_mask: bitmask of received zero reports, not a confirmed fault. 0 none; 1 L1; 2 L2; 3 L1+L2; 4 L3; 5 L1+L3; 6 L2+L3; 7 all. Valid counts can include repeated readings of a fresh report.</p></details>"
        "<p>Interval: configured in autoexec.bat (history_config). Time is uptime, not wall-clock time.</p>"
        "<p id='controls'><label><input type='checkbox' id='p0' checked>L1</label> "
        "<label><input type='checkbox' id='p1' checked>L2</label> "
        "<label><input type='checkbox' id='p2' checked>L3</label> | "
        "<label><input type='checkbox' id='s0' checked>MIN</label> "
        "<label><input type='checkbox' id='s1' checked>AVG</label> "
        "<label><input type='checkbox' id='s2' checked>MAX</label></p>"
        "<div id='plot' style='background:#182833;border:1px solid #567;overflow:auto'></div>"
        "<p id='point'>Select a point for details.</p><details id='raw'><summary>History table</summary>"
        "<div style='overflow:auto;max-height:420px'><pre id='table'></pre></div></details>");
    poststr(request,
        "<script>(function(){'use strict';var rows=[],ns='http://www.w3.org/2000/svg',"
        "colors=['#64b5f6','#ffb74d','#81c784'];"
        "function el(id){return document.getElementById(id)}"
        "function svg(tag,attrs,txt){var e=document.createElementNS(ns,tag);Object.keys(attrs).forEach(function(k){e.setAttribute(k,attrs[k])});if(txt!==undefined)e.textContent=txt;return e}"
        "function draw(){var host=el('plot');host.textContent='';if(!rows.length){host.textContent='No records';return}"
        "var w=900,h=330,left=55,right=20,top=20,bot=45,lo=Infinity,hi=-Infinity;"
        "rows.forEach(function(r){for(var p=0;p<3;p++)for(var k=0;k<3;k++){var v=r[4+p*4+k];if(el('p'+p).checked&&el('s'+k).checked&&v!==''&&isFinite(+v)){lo=Math.min(lo,+v);hi=Math.max(hi,+v)}}});"
        "if(!isFinite(lo)){host.textContent='No valid selected samples';return}lo=Math.max(0,Math.floor((lo-5)/10)*10);hi=Math.ceil((hi+5)/10)*10;if(hi<=lo)hi=lo+10;"
        "var g=svg('svg',{viewBox:'0 0 '+w+' '+h,style:'width:100%;min-width:500px;display:block'});host.appendChild(g);"
        "function x(i){return left+(w-left-right)*(rows.length===1?.5:i/(rows.length-1))}function y(v){return top+(h-top-bot)*(hi-v)/(hi-lo)}"
        "for(var t=0;t<=5;t++){var v=lo+(hi-lo)*t/5,yy=y(v);g.appendChild(svg('line',{x1:left,x2:w-right,y1:yy,y2:yy,stroke:'#456'}));g.appendChild(svg('text',{x:left-7,y:yy+4,'text-anchor':'end',fill:'#ddd','font-size':12},v.toFixed(1)))}"
        "for(var p=0;p<3;p++)for(var k=0;k<3;k++){if(!el('p'+p).checked||!el('s'+k).checked)continue;var d='',prev=null;"
        "rows.forEach(function(r,i){var v=r[4+p*4+k];if(v===''||!isFinite(+v)){prev=null;return}var cont=prev&&prev[1]===r[1]&&+prev[0]+1===+r[0];d+=(cont?'L':'M')+x(i)+' '+y(+v)+' ';prev=r;"
        "var c=svg('circle',{cx:x(i),cy:y(+v),r:2,fill:colors[p]});c.appendChild(svg('title',{},'L'+(p+1)+' '+['MIN','AVG','MAX'][k]+' '+v+' V; #'+r[0]));g.appendChild(c)});"
        "g.appendChild(svg('path',{d:d,fill:'none',stroke:colors[p],'stroke-width':k===1?2:1,'stroke-dasharray':k===0?'3 3':k===2?'8 4':'none','pointer-events':'none'}))}"
        "for(var i=0;i<rows.length;i+=Math.max(1,Math.ceil(rows.length/7)))g.appendChild(svg('text',{x:x(i),y:h-15,fill:'#ddd','font-size':12,'text-anchor':'middle'},'#'+rows[i][0]));"
        "g.addEventListener('click',function(e){var pt=g.createSVGPoint();pt.x=e.clientX;pt.y=e.clientY;pt=pt.matrixTransform(g.getScreenCTM().inverse());var i=Math.max(0,Math.min(rows.length-1,Math.round((pt.x-left)/(w-left-right)*(rows.length-1))));var r=rows[i];el('point').textContent='#'+r[0]+' session '+r[1]+' +'+r[2]+'s | '+[0,1,2].map(function(p){return 'L'+(p+1)+': '+r.slice(4+p*4,7+p*4).map(function(v){return v===''?'N/A':v}).join('/')+' V'}).join(' | ')})}"
        "function load(){el('info').textContent='Loading...';fetch('/api/history.csv',{cache:'no-store'}).then(function(r){if(!r.ok)throw Error(r.status);return r.text()}).then(function(t){var lines=t.trim().split(/\\r?\\n/);rows=lines.slice(1).map(function(s){return s.split(',')}).filter(function(r){return r.length===17});el('table').textContent=t;el('info').textContent=rows.length+' records. L1 blue, L2 orange, L3 green. MIN dotted, AVG solid, MAX dashed. Gaps: invalid data or new session.';draw()}).catch(function(e){el('info').textContent='Read failed: '+e})}"
        "el('controls').addEventListener('change',draw);el('refresh').addEventListener('click',load);load()})();</script>");
    poststr(request,"</body></html>");
    return poststr(request,NULL);
}


static void gauge(http_request_t *request,int phase) {
    unsigned v=0,age=0; bool received=false,valid=false,stale=false,alarm;
    int n,angle=-70;
    if(testing) {
        int raw=CHANNEL_Get(channels[phase]);
        if(raw>=0 && raw<=65535){v=(unsigned)raw;received=valid=true;}
    } else if(seen[phase]) {
        received=true;v=values[phase];age=(unsigned)g_secondsElapsed-last[phase];
        stale=age>STALE;valid=v!=0 || zeros[phase]>=2;
    }
    alarm=valid && !stale && (v<1200 || v>3000);
    if(valid)angle=v<1200?-70:v>3000?70:(int)((v-1200)*120/1800)-60;
    poststr(request,"<svg viewBox='0 0 180 140' style='flex:1 1 140px;min-width:105px;max-width:240px' role='img'>");
    hprintf255(request,"<rect x='1' y='1' width='178' height='138' rx='5' fill='#35383b' stroke='%s'/>",alarm?"#e76b65":"#888");
    hprintf255(request,"<rect x='6' y='6' width='168' height='107' rx='3' fill='%s'/>",stale?"#d5d5d5":alarm?"#edaaa0":"#eee7d1");
    poststr(request,"<path d='M34.57 79 A64 64 0 0 1 145.43 79' stroke='#333' fill='none'/>");
    for(n=0;n<=18;n++) {
        int a=-60+(n*120+9)/18;
        hprintf255(request,"<path d='M90 47v%d' transform='rotate(%d 90 111)' stroke='#333'/>",n%3==0?8:4,a);
    }
    poststr(request,"<g font-size='10' fill='#333' text-anchor='middle'>"
        "<text x='22' y='76'>120</text><text x='40' y='54'>150</text>"
        "<text x='63' y='39'>180</text><text x='90' y='33'>210</text>"
        "<text x='117' y='39'>240</text><text x='140' y='54'>270</text>"
        "<text x='158' y='76'>300</text><text x='90' y='80' font-size='17'>V</text></g>"
        "<circle cx='71' cy='104' r='2.8' fill='#444'/><circle cx='109' cy='104' r='2.8' fill='#444'/>");
    hprintf255(request,"<path d='M90 111V50' transform='rotate(%d 90 111)' stroke='%s' stroke-width='2'/>",angle,stale?"#555":"#ad3027");
    poststr(request,"<circle cx='90' cy='111' r='4' fill='#555'/>");
    hprintf255(request,"<text x='12' y='125' font-size='11' fill='#fff'>L%d</text>",phase+1);
    if(valid)hprintf255(request,"<text x='168' y='125' text-anchor='end' font-size='11' fill='%s'>%u.%u V</text>",alarm?"#ff9890":"#fff",v/10,v%10);
    else poststr(request,"<text x='168' y='125' text-anchor='end' font-size='11' fill='#fff'>N/A</text>");
    if(received&&!testing)hprintf255(request,"<text x='90' y='136' text-anchor='middle' font-size='9' fill='#ddd'>%s%u s</text>",stale?"STALE ":valid?"":"WAIT ",age);
    else poststr(request,"<text x='90' y='136' text-anchor='middle' font-size='9' fill='#ddd'>");
    if(!received||testing)poststr(request,testing?"TEST</text>":"WAIT</text>");
    poststr(request,"</svg>");
}
/* Compact layout is only enabled for the agreed EARU voltage channel mapping. */
bool DRV_ChannelHistory_Compact(void) {
    return active && configured && channels[0]==7 && channels[1]==12 && channels[2]==17;
}
static void cell(http_request_t *request,int ch) {
    int div=1;
    if(ch==2||ch==3)div=100;
    else if(ch>=7&&ch<=21){int k=(ch-7)%5;div=(k==0||k==2)?10:1000;}
    hprintf255(request,"<td>%.3f</td>",(double)CHANNEL_Get(ch)/div);
}
void DRV_ChannelHistory_CompactHTTP(http_request_t *request) {
    int j,k;
    static const char *names[]={"Voltage (V)","Current (A)","Power (W)","Power factor","Frequency (Hz)"};
    if(!DRV_ChannelHistory_Compact())return;
    poststr(request,"<div style='display:flex;flex-wrap:wrap;gap:8px;justify-content:center'>");
    gauge(request,0);gauge(request,1);gauge(request,2);
    poststr(request,"</div><table><tr><th>Measurement</th><th>L1</th><th>L2</th><th>L3</th></tr>");
    for(j=0;j<5;j++){hprintf255(request,"<tr><td>%s</td>",names[j]);for(k=0;k<3;k++)cell(request,7+k*5+j);poststr(request,"</tr>");}
    poststr(request,"</table><small>Table: last reported channel values; voltage freshness shown on gauges.</small>"
        "<table><tr><td>Energy consumed (kWh)</td>");
    cell(request,2);poststr(request,"<td>Energy produced (kWh)</td>");cell(request,3);
    poststr(request,"</tr><tr><td>Temperature (C)</td>");cell(request,23);poststr(request,"<td>Leakage (mA)</td>");cell(request,24);
    poststr(request,"</tr><tr><td>Fault code</td>");cell(request,25);poststr(request,"<td>Total power raw</td>");cell(request,26);
    poststr(request,"</tr></table><details id='chhDP'><summary>Additional MCU parameters</summary><table>");
    for(j=30;j<=38;j++){if((j-30)%3==0)poststr(request,"<tr>");hprintf255(request,"<td>DP%d: %d</td>",j<32?101+j-30:119+j-32,CHANNEL_Get(j));if((j-30)%3==2)poststr(request,"</tr>");}
    poststr(request,"</table></details>");
}
void DRV_ChannelHistory_HTTP(http_request_t *request,int pre) {
    if(pre)return;

    if(!configured){poststr(request,"<p>Not configured</p>");return;}
    if(!DRV_ChannelHistory_Compact()) {poststr(request,"<div style='display:flex;flex-wrap:wrap;gap:8px;justify-content:center'>");gauge(request,0);gauge(request,1);gauge(request,2);poststr(request,"</div>");}
    hprintf255(request,"<p>%s; %s; %u/%u RAM records; interval %u s; disk writes/loaded %u; error %d</p>",
        testing?"TEST":"LIVE",persistent?"LittleFS":"RAM only",used,CAP,interval,saved,disk_error);
    hprintf255(request,"<p>Events: %u records; %s; pending %u; lost %u; error %d</p>",aux_used,aux_disk?"LittleFS":"RAM only",aux_pending,aux_lost,aux_error);
    if(fs_used>=0&&fs_total>=fs_used)hprintf255(request,"<p>LittleFS blocks: %d/%d used; %d free (estimated)</p>",fs_used,fs_total,fs_total-fs_used);
    if(aux_retry_safe&&!aux_disk&&persistent)poststr(request,"<p>Waiting for free blocks; retry every 60 s.</p>");
    poststr(request,"<p><a href='/api/history'>Voltage history / CSV</a> | <a href='/api/events'>Events</a> | <a href='/api/energy'>Energy</a></p>");
}
#endif
