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
/* Called from the existing TuyaMCU second callback, not HTTP. */
bool DRV_ChannelHistory_ShouldQuery(void) {
    unsigned now=(unsigned)g_secondsElapsed;
    if(!active||!configured||testing)return false;
    if(now-last_query<10)return false;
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
    persistent=false;disk_error=0;saved=0;used=0;seq=0;session=1;testing=t!=0;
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
int DRV_ChannelHistory_Page(http_request_t *request) {
    http_setup(request,httpMimeTypeHTML);
    http_html_start(request,"Voltage history");
    poststr(request,"<h2>ChannelHistory v0.4</h2><p id='info'>Loading...</p>"
        "<p><button id='refresh'>Refresh</button> <a href='/api/history.csv' download='voltage-history.csv'>Download CSV</a></p>"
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
    poststr(request,"<p><a href='/api/history'>Voltage history / CSV</a></p>");
}
#endif
