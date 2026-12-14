/* Optional, read-only analog gauges. No TuyaMCU or LittleFS dependency. */
#include "../new_common.h"
#if PLATFORM_BK7231N || WINDOWS
#include "../new_pins.h"
#include "../cmnds/cmd_public.h"
#include "../httpserver/new_http.h"
#define GAUGE_MAX 3
typedef struct { int channel, lo, hi; } gauge_t;
static gauge_t gauges[GAUGE_MAX];
static int count;
static bool active;

static commandResult_t config(const void *ctx,const char *cmd,const char *args,int flags) {
    int i,ch,lo,hi;
    (void)ctx;(void)flags;
    if(!active)return CMD_RES_ERROR;
    Tokenizer_TokenizeString(args,0);
    if(Tokenizer_CheckArgsCountAndPrintWarning(cmd,3))return CMD_RES_NOT_ENOUGH_ARGUMENTS;
    for(i=0;i<3;i++)if(!Tokenizer_IsArgInteger(i))return CMD_RES_BAD_ARGUMENT;
    ch=Tokenizer_GetArgInteger(0);lo=Tokenizer_GetArgInteger(1);hi=Tokenizer_GetArgInteger(2);
    if(ch<0||ch>=CHANNEL_MAX||lo< -100000||hi>100000||hi<=lo)return CMD_RES_BAD_ARGUMENT;
    for(i=0;i<count;i++)if(gauges[i].channel==ch)break;
    if(i==GAUGE_MAX)return CMD_RES_ERROR;
    if(i==count)++count;
    gauges[i].channel=ch;gauges[i].lo=lo;gauges[i].hi=hi;
    return CMD_RES_OK;
}
void DRV_AnalogGauge_Init(void){
    active=true;count=0;
    CMD_RegisterCommand("gauge_config",config,NULL);
}
void DRV_AnalogGauge_Stop(void){active=false;count=0;}
static void draw(http_request_t *r,const gauge_t *g){
    int i,div=ChannelType_GetDivider(CHANNEL_GetType(g->channel));
    float v=CHANNEL_GetFloat(g->channel),f;bool alarm;
    if(div>0)v/=div;
    /* NaN check avoids an undefined float-to-int conversion. */
    if(v!=v){poststr(r,"<p>Gauge: N/A</p>");return;}
    alarm=v<g->lo||v>g->hi;
    f=(v-g->lo)/(g->hi-g->lo);
    poststr(r,"<svg viewBox='0 0 180 140' style='flex:1 1 140px;min-width:120px;max-width:240px' role='img'>");
    hprintf255(r,"<rect x='1' y='1' width='178' height='138' rx='5' fill='#35383b' stroke='%s'/>",alarm?"#e76b65":"#888");
    hprintf255(r,"<rect x='6' y='6' width='168' height='107' rx='3' fill='%s'/>",alarm?"#edaaa0":"#eee7d1");
    poststr(r,"<path d='M34.57 79 A64 64 0 0 1 145.43 79' stroke='#333' fill='none'/>");
    for(i=0;i<=18;i++)hprintf255(r,"<path d='M90 47v%d' transform='rotate(%d 90 111)' stroke='#333'/>",i%3==0?8:4,-60+(i*120+9)/18);
    { static const int x[]={22,40,63,90,117,140,158},y[]={76,54,39,33,39,54,76};
      for(i=0;i<7;i++)hprintf255(r,"<text x='%d' y='%d' font-size='9' fill='#333' text-anchor='middle'>%.1f</text>",x[i],y[i],(double)g->lo+(g->hi-g->lo)*i/6.0);
    }
    poststr(r,"<circle cx='71' cy='104' r='2.8' fill='#444'/><circle cx='109' cy='104' r='2.8' fill='#444'/>");
    hprintf255(r,"<path d='M90 111V50' transform='rotate(%d 90 111)' stroke='#ad3027' stroke-width='2'/>",f<0?-70:f>1?70:(int)(f*120)-60);
    poststr(r,"<circle cx='90' cy='111' r='4' fill='#555'/>");
    hprintf255(r,"<text x='90' y='125' font-size='11' fill='#fff' text-anchor='middle'>%.2f</text>",(double)v);
    poststr(r,"<text x='90' y='136' font-size='9' fill='#ddd' text-anchor='middle'>");
    /* Escape arbitrary user labels before emitting HTML/SVG. */
    poststr_escaped(r,(char*)CHANNEL_GetLabel(g->channel));
    poststr(r,"</text></svg>");
}
void DRV_AnalogGauge_HTTP(http_request_t *r,int pre){
    int i;
    if(pre||!active||!count)return;
    poststr(r,"<div style='display:flex;flex-wrap:wrap;gap:8px;justify-content:center'>");
    for(i=0;i<count;i++)draw(r,&gauges[i]);
    poststr(r,"</div><small>AnalogGauge: last channel values; freshness is not tracked.</small>");
}
#endif
