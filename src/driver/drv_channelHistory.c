/* ChannelHistory v0.1: bounded RAM-only prototype, no channel writes. */
#include "../new_common.h"
#if PLATFORM_BK7231N || WINDOWS
#include "../new_pins.h"
#include "../cmnds/cmd_public.h"
#include "../logging/logging.h"
#include "../httpserver/new_http.h"
#include "drv_public.h"

#define CHH_CAPACITY 96
#define CHH_WIDTH 3

typedef struct {
    unsigned int tick;
    unsigned int samples;
    float min[CHH_WIDTH], max[CHH_WIDTH], avg[CHH_WIDTH];
} chh_record_t;

static chh_record_t records[CHH_CAPACITY];
static unsigned int head, used, tick, count, interval;
static int channels[CHH_WIDTH];
static float low[CHH_WIDTH], high[CHH_WIDTH], sum[CHH_WIDTH];
static bool configured, active;

static void CHH_Reset(void) {
    head = used = tick = count = 0;
    memset(sum, 0, sizeof(sum));
}

static commandResult_t CHH_Config(const void *context, const char *cmd,
                                  const char *args, int flags) {
    int i, ch[CHH_WIDTH], seconds;
    (void)context; (void)flags;
    if (!active) return CMD_RES_ERROR;
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 4))
        return CMD_RES_NOT_ENOUGH_ARGUMENTS;
    for (i = 0; i < 4; ++i)
        if (!Tokenizer_IsArgInteger(i)) return CMD_RES_BAD_ARGUMENT;
    seconds = Tokenizer_GetArgInteger(0);
    if (seconds < 10 || seconds > 3600) return CMD_RES_BAD_ARGUMENT;
    for (i = 0; i < CHH_WIDTH; ++i) {
        ch[i] = Tokenizer_GetArgInteger(i + 1);
        if (ch[i] < 0 || ch[i] >= CHANNEL_MAX) return CMD_RES_BAD_ARGUMENT;
    }
    configured = false;
    memcpy(channels, ch, sizeof(channels));
    interval = (unsigned int)seconds;
    CHH_Reset();
    configured = true;
    return CMD_RES_OK;
}

void DRV_ChannelHistory_Init(void) {
    configured = false;
    active = true;
    CHH_Reset();
    CMD_RegisterCommand("history_config", CHH_Config, NULL);
}

void DRV_ChannelHistory_Stop(void) {
    configured = false;
    active = false;
}

void DRV_ChannelHistory_Tick(void) {
    int i;
    chh_record_t *r;
    if (!configured) return;
    ++tick;
    for (i = 0; i < CHH_WIDTH; ++i) {
        float v = CHANNEL_GetFloat(channels[i]);
        if (count == 0 || v < low[i]) low[i] = v;
        if (count == 0 || v > high[i]) high[i] = v;
        sum[i] += v;
    }
    if (++count < interval) return;
    r = &records[head];
    r->tick = tick;
    r->samples = count;
    for (i = 0; i < CHH_WIDTH; ++i) {
        r->min[i] = low[i];
        r->max[i] = high[i];
        r->avg[i] = sum[i] / count;
    }
    head = (head + 1) % CHH_CAPACITY;
    if (used < CHH_CAPACITY) ++used;
    count = 0;
    memset(sum, 0, sizeof(sum));
}

void DRV_ChannelHistory_HTTP(http_request_t *request, int pre) {
    unsigned int i, j;
    if (pre) return;
    poststr(request, "<h4>ChannelHistory v0.1 (RAM only)</h4>");
    if (!configured) {
        poststr(request, "<p>Not configured</p>");
        return;
    }
    hprintf255(request, "<p>Raw channels %d,%d,%d; %u/%u records; interval %u ticks. No freshness check.</p>",
        channels[0], channels[1], channels[2], used, CHH_CAPACITY, interval);
    poststr(request, "<details><summary>History (raw min / avg / max)</summary><pre>");
    for (i = 0; i < used; ++i) {
        const chh_record_t *r = &records[(head + CHH_CAPACITY - used + i) % CHH_CAPACITY];
        hprintf255(request, "%u: ", r->tick);
        for (j = 0; j < CHH_WIDTH; ++j)
            hprintf255(request, "%.1f/%.1f/%.1f ", (double)r->min[j], (double)r->avg[j], (double)r->max[j]);
        poststr(request, "\n");
    }
    poststr(request, "</pre></details>");
}
#endif
