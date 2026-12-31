/* avlink -- Pi 5 side of the RNS-E A/V-over-SD link (link/SPEC.md sections 3 and 5).
 *
 *   rnv2enc -i - --fmt bgr0 -o - | avlink --video - [--audio pcm.fifo] --dev /dev/ttyACM0
 *
 * Pipeline (each stage is its own function so a stage can move, e.g. audio into the Teensy later):
 *   video source (.rnv: 4-byte BE length + RNV2 frame)  -> fragmenter (frames > maxvid sectors -> TLV 0x11)
 *   audio stage (48 kHz s16/f32 PCM -> float, 800 frames per tick at 60 Hz; audio.c) -> ASRC to the unit's sink rate (asrc.c, steered by its
 *   status reports) -> gain + TPDF dither + saturate -> s16 BE (audio_quantize)
 *   superframe builder (sf.c: header + down-channel TLVs + audio + video sectors, CRC-32s)
 *   wire images (wire.c: 528 B per sector, per-line CRC16)  -> TLNK SF_BEGIN / WIRE (32-sector chunks) / SF_END
 *   USB writer with STATUS credits (link.c)
 * Modes: live (default, one superframe per tick at --fps, REPEAT when no new video) or batch (--k N: exactly N
 * superframes as fast as credits allow, header values identical to rnse_proto/sdgen.py for the same input). */
#define _GNU_SOURCE
#include <errno.h>
#include <stddef.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "asrc.h"
#include "audio.h"
#include "crc.h"
#include "link.h"
#include "rnse_ver.h"
#include "sf.h"
#include "wire.h"

#define AV_DELAY 2400            /* video_pts - audio_pts (D = 50 ms), SPEC 3.6 */

/* Live latency limits. Video is delta-coded and the tick takes one fragment, so a backlog above the Teensy never drains while the source runs at the tick rate.
 * Three things bound it. Slow reader: the encoder blocks early (RD_WINDOW, VSRC_MAX_FRAMES, small pipe) and wlcap's newest-wins buffer drops before encoding.
 * Reader gone (RD_STALL_US): every frame is discarded on arrival. Backlog left standing (BACKLOG_*): discarded in one go.
 * After a discard no delta goes out until a key arrives (the decoder holds its picture), and a key is requested. Audio shares the superframes, so it stays with the picture. */
#define RD_STALL_US      400000u   /* no new superframe served for this long: no reader. Longer than a stuck read + retry (122 ms measured) */
#define RD_POLLING_US    100000u   /* the reader touched the window this recently (holds, NOTREADY...): it needs the next superframe now */
#define RD_WINDOW        8         /* superframes the sender may be ahead of the reader: 133 ms, covers a stuck read without using the slots */
#define AWAY_PERIOD_US   200000u   /* reader gone: one audio-only superframe this often, so a returning reader finds something recent */
#define BACKLOG_TICKS    7         /* frames waiting above the USB queue: 117 ms */
#define BACKLOG_HOLD_US  300000u   /* ... without a break for this long. Must outlast the frames that queue behind a multi-superframe key */
#define DISCARD_GAP_US   1000000u  /* at most this often, under sustained overload a key costs more than the wait */
#define VSRC_PIPE_BYTES  16384     /* encoder pipe, rounded up to the page size */
#define VSRC_MAX_FRAMES  2
#define STALE_LIVE_MS    400       /* unread superframe older than this is useless live, the reader is told to jump. Longer than RD_WINDOW at 30 superframes/s */
#define STALE_BATCH_MS   1500      /* batch files, and a queued RNS-E bootstrap image: wait for a slow reader instead of evicting */
#define IMG_HOLD_US      3000000u
/* Reader overload, car log 2026-11-07: under heavy decode the reader tops out near 4.3 MB/s, so a busy screen at the full cap holds it back for as long as the screen stays busy.
 * Each late tick leaves 16.7 ms of audio on the Pi while the unit's FIFO runs down by the same amount, and the tick clock alone drains only 0.72%.
 * Two answers: the encoder is told to send less as soon as the reader lags, and audio left behind goes out in early ticks once the reader has room. */
#define BACKOFF_LAG      4         /* superframes built and not yet read: 67 ms */
#define BACKOFF_CALM_LAG 2         /* at or under this the reader is keeping up */
#define BACKOFF_STEP_US  100000u   /* at most one step down this often: the encoder's next frames need time to arrive */
#define BACKOFF_FACTOR   0.85
#define BACKOFF_FLOOR    0.55      /* of the configured cap */
#define BACKOFF_CALM_US  1000000u  /* calm for this long before the cap rises */
#define BACKOFF_UP_US    500000u   /* one step up this often */
#define BACKOFF_UP       0.03      /* of the configured cap */
#define CATCHUP_MAX_LAG  3         /* an early tick only while the reader has room */
/* Audio first. The unit holds 80 ms of audio in its FIFO + 300 ms in the sink ring (mkmodule target 3840, sink 15; FIFO 162.5 ms / sink 60 ms before 2026-11-12) and each superframe carries one tick of it, so a reader that falls that far behind on big
 * superframes (a full-screen change) runs the FIFO dry: a fade, silence, a refill, heard as a dip (car 2026-11-10). While the reader lags, no new frame starts: the
 * superframes go out audio-only (REPEAT, a few sectors, no decode), the reader catches up in a few ticks and the picture holds instead of the sound. */
#define VHOLD_LAG        4         /* superframes built and not yet read (67 ms, STATUS up to 50 ms old): hold new frames */
#define VHOLD_CALM_LAG   2         /* release at or under this */
#define VHOLD_LATE_US    100000u   /* a late tick (Teensy queue full) this recently counts as lag too: its audio is still on the Pi */
#define CATCHUP_OVER     3648      /* frames over the prime level before an early tick: over the steady level (400) + a PipeWire burst (2048) + a margin of two ticks, so a burst alone never triggers one */

/* ------------------------------------------------------------------ options */
static struct {
    const char *dev, *video, *audio, *yuvcrc, *dump_sf, *dump_wire, *keyctl, *rnse_file;
    int fmt_min, fmt_max;     /* stream formats this chain sends (rnse_ver.h AVL_FMT_*; --fmts for tests) */
    double gain_db;
    int audio_f32, no_asrc, gain_set;
    int audio_be, no_audio, maxvid, k, eos, wire, chunk, console, stats_s, nocredits, maxq, quiet;
    double fps, linkcap;
    uint32_t seq0;
} O = {.maxvid = 248, .wire = 4, .chunk = 32, .fps = 60.0, .maxq = 3, .fmt_min = AVL_FMT_MIN, .fmt_max = AVL_FMT_MAX};

static uint64_t now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

static volatile sig_atomic_t g_stop;
static void on_sig(int s) { (void)s; g_stop = 1; }

/* ------------------------------------------------------------------ video source */
typedef struct {
    int fd, eof, nonblock;
    uint8_t *buf; size_t have, cap;
    uint32_t frames;
} vsrc;

static int vsrc_open(vsrc *v, const char *path, int live)
{
    memset(v, 0, sizeof *v);
    v->fd = -1;
    if (!path) { v->eof = 1; return 0; }
    v->fd = strcmp(path, "-") ? open(path, O_RDONLY) : 0;
    if (v->fd < 0) return -1;
    struct stat st;
    if (live && fstat(v->fd, &st) == 0 && !S_ISREG(st.st_mode)) {
        fcntl(v->fd, F_SETFL, fcntl(v->fd, F_GETFL) | O_NONBLOCK);
        v->nonblock = 1;
        if (S_ISFIFO(st.st_mode)) (void)fcntl(v->fd, F_SETPIPE_SZ, VSRC_PIPE_BYTES);   /* the default 64 KB holds 21 frames of 3 KB, and a still-screen frame is 28 B */
    }
    v->cap = 1 << 20; v->buf = malloc(v->cap);
    return v->buf ? 0 : -1;
}

static void vsrc_read(vsrc *v, size_t want)
{
    if (v->fd < 0 || v->eof) return;
    if (v->have + want > v->cap) { while (v->have + want > v->cap) v->cap *= 2; v->buf = realloc(v->buf, v->cap); }
    ssize_t r = read(v->fd, v->buf + v->have, want);
    if (r > 0) v->have += (size_t)r;
    else if (r == 0 || (errno != EAGAIN && errno != EINTR)) v->eof = 1;
}

/* complete frames buffered, counting stops at limit */
static int vsrc_count(const vsrc *v, int limit)
{
    size_t off = 0;
    int n = 0;
    while (n < limit && off + 4 <= v->have) {
        size_t L = get_be32(v->buf + off) & 0x7FFFFFFFu;
        if (off + 4 + L > v->have) break;
        off += 4 + L;
        n++;
    }
    return n;
}

/* live: how much encoded video may wait here before the pipe is left full. Superframes go out at the link's pace and video is delta-coded, so nothing can be
 * dropped after the encoder without a key: without a limit a slow reader grows this buffer without end, and every frame stays that late until a still screen drains it.
 * With it the encoder blocks on the pipe, then wlcap's newest-wins buffer does the dropping, before encoding. The byte limit alone let 3 KB frames queue for 1.8 s. */
#define VSRC_HIGH (256u << 10)
static int vsrc_wants_input(const vsrc *v)
{
    if (v->fd < 0 || v->eof) return 0;
    if (vsrc_count(v, VSRC_MAX_FRAMES) >= VSRC_MAX_FRAMES) return 0;
    if (v->have < VSRC_HIGH) return 1;
    return v->have < 4 + (size_t)(get_be32(v->buf) & 0x7FFFFFFFu);   /* a single frame larger than the limit must still complete */
}
int avlink_test_wants(int fd, int eof, uint8_t *buf, size_t have);   /* test/test_stall.c */
int avlink_test_wants(int fd, int eof, uint8_t *buf, size_t have) { vsrc v; memset(&v, 0, sizeof v); v.fd = fd; v.eof = eof; v.buf = buf; v.have = have; return vsrc_wants_input(&v); }

/* next complete frame -> malloc'd copy; 1 = got one, 0 = not yet (live) or end of stream (v->eof) */
static uint32_t g_vkey;
static int vsrc_frame(vsrc *v, int blocking, uint8_t **fr, uint32_t *len)
{
    for (;;) {
        if (v->have >= 4) {
            uint32_t L = get_be32(v->buf) & 0x7FFFFFFFu;   /* top bit: rnv2enc key frame */
            g_vkey = get_be32(v->buf) >> 31;
            if (L > 64u << 20) { fprintf(stderr, "avlink: bad .rnv frame length %u, stopping video\n", L); v->eof = 1; v->have = 0; return 0; }
            if (v->have >= 4 + (size_t)L) {
                *fr = malloc(L ? L : 1);
                memcpy(*fr, v->buf + 4, L);
                *len = L;
                memmove(v->buf, v->buf + 4 + L, v->have - 4 - L);
                v->have -= 4 + L;
                v->frames++;
                return 1;
            }
            if (v->eof) { v->have = 0; return 0; }
            vsrc_read(v, 4 + (size_t)L - v->have);
        } else {
            if (v->eof) return 0;
            vsrc_read(v, 65536);
        }
        if (!blocking && v->nonblock) {          /* one read per call in live mode */
            if (v->have >= 4 && v->have >= 4 + (size_t)(get_be32(v->buf) & 0x7FFFFFFFu)) continue;
            return 0;
        }
    }
}

/* ------------------------------------------------------------------ yuy2 CRC file (TLV 0x10, test streams) */
static FILE *g_crcf;
static int crc_for_frame(uint32_t *crc)
{
    char line[128];
    if (!g_crcf || !fgets(line, sizeof line, g_crcf)) return 0;
    unsigned long fi, c;
    if (sscanf(line, "%lu %lu", &fi, &c) != 2) return 0;
    *crc = (uint32_t)c;
    return 1;
}

/* ------------------------------------------------------------------ fragmenter: frames -> fragment FIFO */
typedef struct { uint8_t *data; uint32_t len, crc, yuy2_crc; int refs, has_yuy2, key; uint32_t index; } frame_t;
typedef struct { frame_t *f; uint32_t off, len; uint16_t nch; } frag_t;
#define FQ_N 4096
static frag_t fq[FQ_N];
static int fq_head, fq_n;
static uint32_t g_frames_in, g_frames_dropped;

static void frame_unref(frame_t *f) { if (--f->refs == 0) { free(f->data); free(f); } }

static int fragment_frame(uint8_t *data, uint32_t len)
{
    uint32_t cap = (uint32_t)O.maxvid * 512;
    uint16_t nch = (uint16_t)((len + cap - 1) / cap);
    frame_t *f = calloc(1, sizeof *f);
    f->data = data; f->len = len; f->index = g_frames_in++; f->key = (int)g_vkey;
    f->crc = crc32z(0, data, len);
    f->has_yuy2 = crc_for_frame(&f->yuy2_crc);
    if (!nch) { free(data); free(f); return 0; }          /* empty frame: no superframe (as sdgen.py) */
    if (fq_n + nch > FQ_N) { g_frames_dropped++; free(data); free(f); return -1; }
    f->refs = nch;
    for (uint16_t c = 0; c < nch; c++) {
        frag_t *q = &fq[(fq_head + fq_n++) % FQ_N];
        q->f = f; q->off = c * cap; q->len = (len - q->off) < cap ? (len - q->off) : cap; q->nch = nch;
    }
    return nch;
}

/* ------------------------------------------------------------------ superframe queue (built, not yet sent) */
typedef struct {
    uint32_t seq; uint16_t total, next_idx; int state;   /* 0 begin, 1 wire, 2 end */
    uint8_t *body;
} txsf;
#define TQ_N 8
static txsf tq[TQ_N];
static int tq_head, tq_n;

static audio_stage g_aud;
static vsrc g_vid;
static link_t g_link;
static int g_have_link;
/* reader tracking, live only. stalled starts true: there is no reader until one has been seen. */
static struct { int have, stalled, returned; uint64_t n_served; uint32_t served, activity; uint64_t t_served, t_act; } g_rd = {.stalled = 1};
static int g_can_discard;           /* live, with a link, credits, a pipe and a way to ask for a key */
static int g_wait_key;              /* a delta was discarded: nothing but a key may follow */
static uint64_t g_vavg;             /* mean encoded frame, bytes */
static uint32_t g_discards, g_vdiscarded, g_stalls, g_window_waits, g_away_ticks;
static int g_whole_sf, g_cfg_dirty;  /* CONFIG whole_sf: 0 = not set by us, every CONFIG byte as before */
static FILE *g_dump_sf, *g_dump_wire;
static uint32_t g_seq, g_built, g_planned, g_first_total, g_last_fid, g_audio_pts;
static int g_video_done;
static uint64_t g_t0;
static uint32_t g_late_ticks, g_repeat_sf, g_credit_waits, g_sent_sf;
static int g_vhold;                 /* audio first: no new frame starts while set */
static uint32_t g_vholds, g_vhold_sf;
static uint16_t audio_frames_per_sf(void) { return (uint16_t)(48000.0 / O.fps + 0.5); }

static uint16_t total_for(const frag_t *fr)
{
    uint32_t ab = O.no_audio ? 0 : (uint32_t)audio_frames_per_sf() * 4;
    return sf_total_sec(ab, fr ? fr->len : 0);
}

/* batch: read frames until two fragments are queued (sdgen.py plan: a frame is taken only if all its fragments
 * fit in the K superframes; the first one that does not fit ends the video, REPEAT pads the rest) */
static void plan_fill(int blocking)
{
    while (!g_video_done && fq_n < 2) {
        uint8_t *fr; uint32_t len;
        if (O.k && g_frames_in >= (uint32_t)O.k) { g_video_done = 1; break; }
        if (!vsrc_frame(&g_vid, blocking, &fr, &len)) { if (g_vid.eof) g_video_done = 1; break; }
        g_vavg = g_vavg ? (uint64_t)((int64_t)g_vavg + ((int64_t)len - (int64_t)g_vavg) / 8) : len;
        if (g_wait_key) {
            if (!g_vkey) { uint32_t c; crc_for_frame(&c); free(fr); g_vdiscarded++; continue; }
            g_wait_key = 0;
        }
        if (O.k) {
            uint32_t cap = (uint32_t)O.maxvid * 512, nch = (len + cap - 1) / cap;
            if (g_planned + nch > (uint32_t)O.k) { free(fr); g_video_done = 1; break; }
            g_planned += nch;
        }
        fragment_frame(fr, len);
    }
}

#include "sdctl.h"

/* ------------------------------------------------------------------ rate matching (docs/PROTOCOL.md 4.6)
 * The unit reports its fill error and consumed-frame counter (sdstream st_poll -> Teensy TL_RNSE_STAT). While reports arrive the converter runs at
 * the step the controller wants and every superframe carries SFF_RATEMATCH, so the unit copies the samples unchanged. Without reports (older module or
 * Teensy, no session, --no-asrc) the step is exactly 1 on a whole-sample position: the samples pass unchanged, the unit resamples as before. */
#define RM_FRESH_US 1500000u        /* reports come every ~133 ms: this long without one, rate matching is off */
static asrc_t g_asrc;
static ratectl_t g_rc;
static int g_rm, g_asrc_ok;
static uint64_t g_stat_seen, g_stat_t, g_rm_on, g_rm_off;
static uint32_t g_stat_lost, g_stat_cnt_last;
static void stat_update(uint64_t t)
{
    if (!g_have_link) return;
    if (g_link.n_stat - g_stat_seen > 64) { g_stat_lost += (uint32_t)(g_link.n_stat - g_stat_seen - 64); g_stat_seen = g_link.n_stat - 64; }
    for (; g_stat_seen < g_link.n_stat; g_stat_seen++) {
        const tl_rnse_stat *r = &g_link.stat[g_stat_seen % 64].s;
        uint64_t tp = g_link.stat[g_stat_seen % 64].t_pi_us;
        if (g_stat_cnt_last && r->count - g_stat_cnt_last > 1 && r->count - g_stat_cnt_last < 1000) g_stat_lost += r->count - g_stat_cnt_last - 1;
        g_stat_cnt_last = r->count;
        if (r->kind == TL_ST_FILL) ratectl_fill(&g_rc, (int)r->value - 0x8000, tp, g_rd.stalled);
        else ratectl_count(&g_rc, r->value, tp, g_asrc.in_total);
        g_stat_t = tp;
    }
    int rm = g_asrc_ok && !O.no_asrc && g_stat_t && t - g_stat_t < RM_FRESH_US;
    if (rm && !g_rm) g_rm_on++;
    if (!rm && g_rm) { g_rm_off++; ratectl_reset(&g_rc); }
    g_rm = rm;
}
/* one tick of audio through the converter: n input frames -> the frames to send */
static int asrc_tick(const float *in, int n, float *out, int cap)
{
    if (!g_asrc_ok) { memcpy(out, in, sizeof(float) * 2 * (size_t)n); return n; }
    if (g_rm) asrc_set_step(&g_asrc, ratectl_step(&g_rc));
    else {
        g_rc.out = g_rc.integ;                          /* next time the slew starts from the clock ratio the integrator keeps */
        if (g_asrc.step != 1.0) { asrc_set_step(&g_asrc, 1.0); asrc_snap(&g_asrc); }
    }
    return asrc_process(&g_asrc, in, n, out, cap);
}

/* build superframe g_seq from the head fragment (or REPEAT) + one tick of audio */
static void build_sf(int blocking)
{
    static uint8_t abuf[48000 * 4];
    static float ain[2 * 4096], aout[2 * 4096];
    sf_hdr h;
    memset(&h, 0, sizeof h);
    frag_t fr = {0}, *frp = NULL;
    if (fq_n && !(g_vhold && fq[fq_head].off == 0)) { fr = fq[fq_head]; fq_head = (fq_head + 1) % FQ_N; fq_n--; frp = &fr; }
    uint16_t af = audio_frames_per_sf();
    uint32_t ab = 0;
    uint16_t aout_n = af;
    if (!O.no_audio) {
        audio_take(&g_aud, af, ain, blocking);
        aout_n = (uint16_t)asrc_tick(ain, af, aout, 4096);
        audio_quantize(&g_aud, aout, aout_n, abuf);
        ab = (uint32_t)aout_n * 4;
    }
    int batch = O.k > 0;
    if (g_stop_tlv > 0) { sf_tlv(&h, TLV_STOP, "STOP", 4); g_stop_tlv--; }
    h.seq = g_seq;
    h.audio_pts = g_audio_pts;
    h.video_pts = g_audio_pts + AV_DELAY;
    h.audio_frames = O.no_audio ? 0 : aout_n;
    if (!O.no_audio && g_rm) h.flags |= SFF_RATEMATCH;
    h.audio_fmt = O.no_audio ? AUDIO_FMT_NONE : AUDIO_FMT_S16;
    h.video_fmt = VIDEO_FMT_RNV2;
    h.pi_time_us = batch ? g_built * 16667u : (uint32_t)(now_us() - g_t0);
    if (frp) {
        frame_t *f = fr.f;
        if (fr.nch > 1) {
            uint8_t t[12];
            put_be32(t, f->len); put_be32(t + 4, fr.off); put_be32(t + 8, f->crc);
            sf_tlv(&h, TLV_FRAG, t, 12);
        }
        if (fr.off + fr.len == f->len && f->has_yuy2) {
            uint8_t t[8];
            put_be32(t, f->index); put_be32(t + 4, f->yuy2_crc);
            sf_tlv(&h, TLV_YUY2_CRC, t, 8);
        }
        if ((f->index == 0 || f->key) && fr.off == 0) h.flags |= SFF_KEY | SFF_DISCONT;   /* stream start: decoder from black */
        h.frame_id = (uint16_t)f->index;
        g_last_fid = f->index;
    } else {
        h.flags |= SFF_REPEAT;
        h.frame_id = batch ? 0 : (uint16_t)g_last_fid;   /* sdgen.py writes 0 on REPEAT */
        g_repeat_sf++;
        if (g_vhold && fq_n) g_vhold_sf++;
    }
    if (batch && O.eos && g_built + 1 == (uint32_t)O.k) h.flags |= SFF_EOS;
    /* next_total_hint: total_sec of seq+1 if it is already known */
    if (batch) {
        if (g_built == 0) g_first_total = total_for(frp);
        if (g_built + 1 == (uint32_t)O.k) h.next_total_hint = g_first_total;   /* slot window wraps (sdgen) */
        else h.next_total_hint = total_for(fq_n ? &fq[fq_head] : NULL);         /* plan_fill made it certain */
    } else {
        h.next_total_hint = g_vhold ? total_for(NULL) : fq_n ? total_for(&fq[fq_head]) : 0;   /* held: audio-only (short is a second read, long a wasted one) */
    }
    uint32_t vb = frp ? fr.len : 0;
    uint16_t total = sf_total_sec(ab, vb);
    uint8_t *body = malloc((size_t)total * 512);
    sf_build(&h, ab ? abuf : NULL, ab, frp ? fr.f->data + fr.off : NULL, vb, body);
    if (frp) frame_unref(fr.f);
    if (g_dump_sf) fwrite(body, 512, total, g_dump_sf);
    if (g_dump_wire) {
        uint32_t w[WIRE4_WORDS];
        for (int s = 0; s < total; s++) {
            if (O.wire == 4) wire4_sector(body + 512 * s, w); else wire1_sector(body + 512 * s, w);
            fwrite(w, 4, O.wire == 4 ? WIRE4_WORDS : WIRE1_WORDS, g_dump_wire);
        }
    }
    if (g_have_link) {
        txsf *t = &tq[(tq_head + tq_n++) % TQ_N];
        t->seq = g_seq; t->total = total; t->next_idx = 0; t->state = 0; t->body = body;
    } else free(body);
    g_seq++; g_built++;
    g_audio_pts += aout_n;
}

/* Tick clock. Each tick sends a fixed 800 frames, so the tick must run at the audio source's rate: in the car a DAC clocks the PipeWire sink, not the Pi clock.
 * The period follows the fill of the input buffer (filtered: PipeWire delivers in bursts up to 30 ms), so there are no periodic drops or pads and the ticks stay even for video.
 * The slope is TICK_SPAN_US per 300 frames, the limit TICK_MAX_US. With no audio arriving for 250 ms (nothing to follow), the Pi clock rules, unchanged.
 * The limit was 30 us (0.18%, 47912 frames/s): with the chain running the source measured 47905 in the car, so the buffer ran dry and re-primed, a 35 ms gap, about once a minute (log 2026-11-06). */
#define TICK_SPAN_US 30                   /* slope */
#define TICK_MAX_US 120                   /* +-0.72% */
static int64_t g_lvl_q8; static int g_lvl_have; static uint64_t g_last_audio_us; static int32_t g_tick_adj;
static uint64_t tick_period(uint64_t period, uint64_t t)
{
    if (O.no_audio || g_aud.fd < 0) return period;
    if (g_aud.last_arrival) { g_aud.last_arrival = 0; g_last_audio_us = t; }
    if (!g_aud.primed || !g_last_audio_us || t - g_last_audio_us > 250000u) { g_lvl_have = 0; g_tick_adj = 0; return period; }
    int64_t lvl = (int64_t)(audio_have_frames(&g_aud)) << 8;
    if (!g_lvl_have) { g_lvl_q8 = lvl; g_lvl_have = 1; }
    g_lvl_q8 += (lvl - g_lvl_q8) >> 5;            /* ~0.5 s */
    int64_t err = (g_lvl_q8 >> 8) - (48 * AUDIO_PRIME_MS + 400);   /* frames over the level we want after a tick, mean of the burst sawtooth */
    int64_t adj = err * TICK_SPAN_US / 300;
    if (adj > TICK_MAX_US) adj = TICK_MAX_US;
    if (adj < -TICK_MAX_US) adj = -TICK_MAX_US;
    g_tick_adj = (int32_t)adj;
    return (uint64_t)((int64_t)period - adj);
}

/* ------------------------------------------------------------------ USB writer */
static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }   /* LE host */
static void put16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }

static void tx_pump(void)
{
    /* Even the no-credit USB diagnostic needs a receiver-counter origin before SF traffic.
     * CONFIG is sent separately, so waiting here does not block the initial STATUS handshake. */
    if (!g_link.have_status || g_link.credit_error) { if (tq_n) g_credit_waits++; return; }
    int wbytes = O.wire == 4 ? WIRE4_BYTES : WIRE1_BYTES;
    while (tq_n && link_pending(&g_link) < (256u << 10)) {
        txsf *t = &tq[tq_head];
        if (t->state == 0) {
            if (!O.nocredits && link_slots(&g_link) <= 0) { g_credit_waits++; return; }
            /* Keep the queue on the Teensy short while a reader is working: what it cannot take waits above the encoder, where it can be dropped. Not while it makes no progress: it may be polling for this very superframe. */
            if (!O.k && !O.nocredits && !g_rd.stalled && g_link.n_served && (int32_t)(t->seq - g_link.last_served_seq) > RD_WINDOW) { g_window_waits++; return; }
            uint8_t *p = link_msg(&g_link, TL_SF_BEGIN, 8);
            put32(p, t->seq); put16(p + 4, t->total); put16(p + 6, 0);
            g_link.sent_begins++;
            t->state = 1;
        }
        if (t->state == 1) {
            while (t->next_idx < t->total) {
                int n = t->total - t->next_idx;
                if (n > O.chunk) n = O.chunk;
                if (!O.nocredits) {
                    int c = link_credits(&g_link);
                    if (c < n) { g_credit_waits++; return; }
                }
                uint8_t *p = link_msg(&g_link, TL_WIRE, 12 + (uint32_t)n * (uint32_t)wbytes);
                put32(p, t->seq); put16(p + 4, t->next_idx); put16(p + 6, (uint16_t)n); put32(p + 8, (uint32_t)O.wire);
                for (int s = 0; s < n; s++) {
                    const uint8_t *sec = t->body + 512 * (t->next_idx + s);
                    uint32_t w[WIRE4_WORDS];        /* the output buffer may be unaligned after a partial write */
                    if (O.wire == 4) wire4_sector(sec, w); else wire1_sector(sec, w);
                    memcpy(p + 12 + (size_t)s * wbytes, w, (size_t)wbytes);
                }
                g_link.sent_sectors += (uint32_t)n;
                t->next_idx = (uint16_t)(t->next_idx + n);
                if (link_pending(&g_link) >= (256u << 10)) return;
            }
            t->state = 2;
        }
        uint8_t *p = link_msg(&g_link, TL_SF_END, 4);
        put32(p, t->seq);
        free(t->body);
        tq_head = (tq_head + 1) % TQ_N; tq_n--;
        g_sent_sf++;
    }
}

static int g_img_stale;
static void send_config(void)
{
    tl_config c;
    memset(&c, 0, sizeof c);
    c.status_hz = 20;
    c.stale_ms = (O.k || g_img_stale) ? STALE_BATCH_MS : STALE_LIVE_MS;
    c.whole_sf = (uint8_t)g_whole_sf;
    memcpy(link_msg(&g_link, TL_CONFIG, sizeof c), &c, sizeof c);
}

/* video was lost on the way to the RNS-E (the decoder now waits for a key): ask the encoder for one at once, not at the next keyint */
static int g_keyfd = -1;
static uint32_t g_key_reqs, g_unit_keyreqs;
static uint64_t g_key_t;
static int g_unit_kreq;                            /* the unit re-announced: its decoder waits for a key (rnse_update) */
static void key_feedback(uint64_t t)
{
    static uint32_t last; static int have;
    const tl_status *s = &g_link.st;
    uint32_t lost = s->expired + s->evicted + s->notready;
    if (!have) { last = lost; have = g_link.n_status != 0; return; }
    if (g_rd.stalled) { last = lost; g_unit_kreq = 0; return; }     /* no reader right now: a key would be lost too */
    /* video lost, or the reader is back (its decoder needs a key), or frames were discarded and the key has not arrived,
     * or the unit asks (it dropped video itself): ask again */
    if ((lost == last && !g_rd.returned && !g_wait_key && !g_unit_kreq) || t - g_key_t < 500000u) return;
    last = lost; g_key_t = t; g_rd.returned = 0; g_unit_kreq = 0;
    if (g_keyfd >= 0 && write(g_keyfd, "key\n", 4) == 4) g_key_reqs++;
}

/* Superframes built and not yet read. Only meaningful once the reader has served one. */
static int reader_lag(void) { return (int)((int32_t)(g_seq - 1 - g_link.last_served_seq)); }

/* Reader falling behind: lower the encoder's rate at once (--linkcap, over the key FIFO), raise it again slowly once the reader keeps up. Finds what this screen can take. */
static double g_cap_now;
static uint32_t g_backoffs, g_catchups;
static void cap_send(double cap)
{
    char b[32];
    int n = snprintf(b, sizeof b, "cap %.0f\n", cap);
    if (write(g_keyfd, b, (size_t)n) == n) g_cap_now = cap;   /* FIFO full: the next step tries again */
}
static void backoff_update(uint64_t t)
{
    static uint64_t last_down, last_up, calm_since;
    if (O.linkcap <= 0 || g_keyfd < 0 || O.k) return;
    if (!g_cap_now) g_cap_now = O.linkcap;
    if (g_rd.stalled || !g_link.n_served) { calm_since = 0; return; }      /* no reader to measure */
    int lag = reader_lag();
    if (lag >= BACKOFF_LAG) {
        calm_since = 0;
        if (t - last_down < BACKOFF_STEP_US) return;
        last_down = t;
        double c = g_cap_now * BACKOFF_FACTOR, floor_ = O.linkcap * BACKOFF_FLOOR;
        if (c < floor_) c = floor_;
        if (c < g_cap_now) { cap_send(c); g_backoffs++; }
    } else if (lag > BACKOFF_CALM_LAG) {
        calm_since = 0;
    } else if (g_cap_now < O.linkcap) {
        if (!calm_since) calm_since = t;
        if (t - calm_since >= BACKOFF_CALM_US && t - last_up >= BACKOFF_UP_US) {
            double c = g_cap_now + O.linkcap * BACKOFF_UP;
            cap_send(c > O.linkcap ? O.linkcap : c);
            last_up = t;
        }
    }
}

static uint64_t g_late_t;
static void vhold_update(uint64_t t)
{
    if (O.k || O.nocredits || !g_have_link || g_rd.stalled || !g_link.n_served) { g_vhold = 0; return; }
    int lag = reader_lag(), late = g_late_t && t - g_late_t < VHOLD_LATE_US;
    if (!g_vhold && (lag >= VHOLD_LAG || late)) { g_vhold = 1; g_vholds++; }
    else if (g_vhold && lag <= VHOLD_CALM_LAG && !late) g_vhold = 0;
}

/* Audio left on the Pi by late ticks, and a reader with room again: send an early tick. It is an ordinary superframe (a queued frame if there is one, else REPEAT), so seq, pts and next_total_hint
 * stay exact. Audio in flight is conserved, so draining the Pi back to its level returns the unit's FIFO to its target and no further: the unit cuts a backlog only 75 ms over that. */
static int catchup_due(uint64_t t, uint64_t period)
{
    static uint64_t last;
    if (!g_can_discard || O.no_audio || g_aud.fd < 0 || !g_aud.primed || g_rd.stalled || !g_link.n_served || g_stop_tlv) return 0;
    if (tq_n >= O.maxq - 1 || reader_lag() > CATCHUP_MAX_LAG || t - last < period / 2) return 0;
    if (audio_have_frames(&g_aud) < (size_t)(48 * AUDIO_PRIME_MS + CATCHUP_OVER)) return 0;
    last = t;
    return 1;
}

/* Drop every complete frame in the pipe and in vsrc, keep a partial one for its end. Called while nothing may wait. */
static void video_drop_input(void)
{
    if (g_vid.fd < 0 || g_vid.eof) return;
    for (int i = 0; i < 64; i++) { size_t h = g_vid.have; vsrc_read(&g_vid, 65536); if (g_vid.have == h) break; }
    size_t off = 0;
    while (off + 4 <= g_vid.have) {
        size_t L = get_be32(g_vid.buf + off) & 0x7FFFFFFFu;
        if (L > 64u << 20 || off + 4 + L > g_vid.have) break;     /* a bad length stays for vsrc_frame, which stops the video */
        off += 4 + L;
        uint32_t c; crc_for_frame(&c);
        g_vdiscarded++;
    }
    if (off) { memmove(g_vid.buf, g_vid.buf + off, g_vid.have - off); g_vid.have -= off; }
}

/* Everything not yet built into a superframe goes. Built superframes stay in order: they are older deltas, the chain up to here is intact. */
static void video_discard(void)
{
    while (fq_n) { frag_t *f = &fq[fq_head]; fq_head = (fq_head + 1) % FQ_N; fq_n--; g_vdiscarded += f->off + f->len == f->f->len; frame_unref(f->f); }
    video_drop_input();
    g_wait_key = 1;
    g_discards++;
}

/* The RNS-E module's version announcement (rnse_ver.h, docs/PROTOCOL.md 4.5): log it, answer the verdict, write --rnse-file.
 * No common stream format: no superframes from here on (the unit stays stock), until an announcement with one arrives. */
static rnse_ver_t g_ver;
static uint64_t g_rnse_seen;
static int g_ver_none_logged, g_hs_reject;
static uint32_t g_hs_blocked;
static int g_sent_fmt = AVL_FMT_DEFAULT;
static void send_fmt(int fmt)
{
    char b[32];
    int n;
    if (g_keyfd < 0 || !fmt || fmt == g_sent_fmt) return;
    n = snprintf(b, sizeof b, "fmt %d\nkey\n", fmt);
    if (write(g_keyfd, b, (size_t)n) == n) g_sent_fmt = fmt;
}
static void rnse_report(void)
{
    char line[256];
    rnse_ver_line(&g_ver, O.fmt_min, O.fmt_max, line, sizeof line);
    fprintf(stderr, "avlink: %s\n", line);
    if (O.rnse_file && rnse_ver_write(O.rnse_file, &g_ver, g_link.teensy_ver)) fprintf(stderr, "avlink: %s: %s\n", O.rnse_file, strerror(errno));
}
/* The Teensy's firmware version (its 'ver' console command, answered on the same port) for --rnse-file, so an updater can compare
 * it with the bundled one. Asked once STATUS flows (a byte before the DTR debounce would drop the link), again every 2 s, 5 times. */
static uint64_t g_teensy_seen, g_teensy_ask_t;
static int g_teensy_asks;
static void teensy_version(uint64_t t)
{
    if (g_link.n_teensy_ver != g_teensy_seen) {
        g_teensy_seen = g_link.n_teensy_ver;
        fprintf(stderr, "avlink: Teensy firmware %s\n", g_link.teensy_ver);
        if (O.rnse_file && rnse_ver_write(O.rnse_file, &g_ver, g_link.teensy_ver)) fprintf(stderr, "avlink: %s: %s\n", O.rnse_file, strerror(errno));
    }
    if (g_link.teensy_ver[0] || !g_link.n_status || g_teensy_asks >= 5 || t - g_teensy_ask_t < 2000000u) return;
    link_raw(&g_link, "\nver\n", 5);
    g_teensy_asks++; g_teensy_ask_t = t;
}
static void rnse_update(void)
{
    if (g_link.n_rnse == g_rnse_seen) {
        if (!g_ver.announced && !g_ver_none_logged && g_link.n_served) { g_ver_none_logged = 1; rnse_report(); }   /* the unit reads, unannounced */
        return;
    }
    g_rnse_seen = g_link.n_rnse;
    /* a new announcement (Teensy count moved) after the first: the unit's reader repeats it while its decoder waits for a key
     * (sdstream kreq_poll). A resend of the same one to a new sender keeps its count. */
    if (g_ver.announced && g_link.rnse.count != g_ver.info.count && g_ver.fmt && !g_rd.stalled) { g_unit_kreq = 1; g_unit_keyreqs++; }
    rnse_ver_t nv;
    rnse_ver_set(&nv, &g_link.rnse, O.fmt_min, O.fmt_max);
    int changed = !g_ver.announced || nv.fmt != g_ver.fmt || memcmp(&nv.info, &g_ver.info, offsetof(tl_rnse_info, count));
    g_ver = nv;
    tl_hs_verdict vd;
    rnse_ver_verdict(&g_ver, &vd);
    memcpy(link_msg(&g_link, TL_HS_VERDICT, sizeof vd), &vd, sizeof vd);   /* every time: the Teensy may have lost it (new sender) */
    if (changed) rnse_report();
    if (g_ver.fmt) send_fmt(g_ver.fmt);
    if (!g_ver.fmt && !g_hs_reject) { g_hs_reject = 1; if (g_can_discard) video_discard(); }
    else if (g_ver.fmt) g_hs_reject = 0;
}

/* Who is reading: SERVED (new superframe read) and every counter a read of the window moves. Lifetime counters, so the first STATUS is only a baseline. */
static void reader_update(uint64_t t)
{
    const tl_status *s = &g_link.st;
    if (!g_link.n_status) return;
    uint32_t act = s->sectors_served + s->holds + s->hold_timeouts + s->notready + s->expired + s->idle;
    if (!g_rd.have) { g_rd.have = 1; g_rd.served = s->served_seq; g_rd.activity = act; g_rd.n_served = g_link.n_served; }
    if (g_link.n_served != g_rd.n_served || s->served_seq != g_rd.served) {
        g_rd.n_served = g_link.n_served; g_rd.served = s->served_seq;
        g_rd.t_served = t; g_rd.t_act = t;
    }
    if (act != g_rd.activity) { g_rd.activity = act; g_rd.t_act = t; }
    int stalled = !g_rd.t_served || t - g_rd.t_served > RD_STALL_US;
    if (stalled && !g_rd.stalled) {
        g_stalls++;
        if (g_can_discard) video_discard();
    } else if (!stalled && g_rd.stalled) {
        g_rd.returned = 1; g_key_t = 0;            /* the key goes at once */
    }
    g_rd.stalled = stalled;
    if (stalled && g_can_discard) video_drop_input();
}

/* A backlog that outlives a return, or a stall shorter than RD_STALL_US: the tick takes one frame and the source brings one, so it would stay. Frames, not bytes. */
static int backlog_ticks(void)
{
    int n = fq_n + vsrc_count(&g_vid, 64), inpipe = 0;
    if (g_vid.fd >= 0 && g_vid.nonblock && ioctl(g_vid.fd, FIONREAD, &inpipe) == 0 && inpipe > 0)
        n += g_vavg ? (int)((uint64_t)inpipe / (g_vavg + 4)) : 1;
    return n;
}

static void backlog_check(uint64_t t)
{
    static uint64_t since, last;
    if (!g_can_discard || g_rd.stalled || g_wait_key || backlog_ticks() <= BACKLOG_TICKS) { since = 0; return; }
    if (!since) since = t;
    if (t - since >= BACKLOG_HOLD_US && t - last >= DISCARD_GAP_US) { video_discard(); last = t; since = 0; }
}

static void print_stats(const char *tag)
{
    if (O.quiet) return;
    const tl_status *s = &g_link.st;
    fprintf(stderr, "%s sf built=%u sent=%u repeat=%u late=%u frames=%u drop=%u audio_in=%llu silence=%llu adrop=%llu raw=%llu adj=%d "
            "credit_waits=%u keyreq=%u unit_keyreq=%u | teensy status=%llu free=%u/%u slots=%u newest=%u served=%u srv_sect=%u holds=%u "
            "timeouts=%u notready=%u expired=%u idle=%u evicted=%u conv=%u rxerr=%u bus=%u junk=%llu "
            "| rd_stalled=%d stalls=%u discards=%u vdiscarded=%u waitkey=%d window_waits=%u away_ticks=%u cap_kb=%u backoffs=%u catchups=%u vholds=%u vhold_sf=%u "
            "| rnse_build=%08X rnse_fmt=%d stream_fmt=%d hs_blocked=%u "
            "| rm=%d rm_on=%llu rm_off=%llu stat=%llu stat_lost=%u fill_err=%.0f fill_ef=%.0f step_ppm=%.2f integ_ppm=%.2f ff_ppm=%.2f seeded=%d frozen=%u clip=%llu\n",
            tag, g_built, g_sent_sf, g_repeat_sf, g_late_ticks, g_frames_in, g_frames_dropped,
            (unsigned long long)g_aud.frames_in, (unsigned long long)g_aud.frames_silence, (unsigned long long)g_aud.frames_dropped, (unsigned long long)g_aud.raw_bytes / 4, (int)g_tick_adj, g_credit_waits, g_key_reqs, g_unit_keyreqs,
            (unsigned long long)g_link.n_status, s->free_sectors, s->pool_sectors, s->free_slots, s->newest_seq,
            s->served_seq, s->sectors_served, s->holds, s->hold_timeouts, s->notready, s->expired, s->idle, s->evicted,
            s->converted, s->rx_errors, s->bus_width, (unsigned long long)g_link.rx_junk,
            g_rd.stalled, g_stalls, g_discards, g_vdiscarded, g_wait_key, g_window_waits, g_away_ticks, (unsigned)(g_cap_now / 1000), g_backoffs, g_catchups, g_vholds, g_vhold_sf,
            (unsigned)g_ver.info.build_id, g_ver.announced ? g_ver.info.fmt : 0, g_ver.fmt, g_hs_blocked,
            g_rm, (unsigned long long)g_rm_on, (unsigned long long)g_rm_off, (unsigned long long)g_link.n_stat, g_stat_lost, g_rc.e_last, g_rc.e_f,
            g_rm ? g_rc.out * 1e6 : 0.0, g_rc.integ * 1e6, g_rc.ff_ratio * 1e6, g_rc.seeded, g_rc.n_frozen, (unsigned long long)g_aud.clipped);
}

/* ------------------------------------------------------------------ --wire-test: wire images of a raw file */
static int wire_test(const char *in, const char *out)
{
    FILE *fi = fopen(in, "rb"), *fo = fopen(out, "wb");
    if (!fi || !fo) { perror("wire-test"); return 1; }
    uint8_t sec[512]; uint32_t w[WIRE4_WORDS]; long n = 0;
    while (fread(sec, 1, 512, fi) == 512) {
        if (O.wire == 4) { wire4_sector(sec, w); fwrite(w, 4, WIRE4_WORDS, fo); }
        else { wire1_sector(sec, w); fwrite(w, 4, WIRE1_WORDS, fo); }
        n++;
    }
    fclose(fi); fclose(fo);
    fprintf(stderr, "wire-test: %ld sectors, %d-bit\n", n, O.wire);
    return 0;
}

static void usage(void)
{
    fprintf(stderr,
        "avlink [options]\n"
        "  --dev PATH         Teensy CDC (/dev/ttyACM0) or any byte stream; omit = build/dump only\n"
        "  --video FILE|-     .rnv stream (4-byte BE length + RNV2 frame), e.g. rnv2enc ... -o -\n"
        "  --audio FILE|-     48 kHz s16 stereo PCM, little-endian (--audio-be: big-endian, --audio-f32: float32 LE); none = silence\n"
        "  --gain-db G        audio gain, at most -3; none = unity (applied in float, TPDF-dithered once to s16, saturating)\n"
        "  --no-asrc          never rate-match: the unit resamples (as before 2026-11-14)\n"
        "  --no-audio         audio_fmt 0, no audio sectors\n"
        "  --yuvcrc FILE      'frame crc' lines (rnv2enc --crc, video/out/*_c.txt) -> down-channel TLV 0x10\n"
        "  --maxvid N         video sectors per superframe (248); larger frames go out as TLV 0x11 fragments\n"
        "  --k N              batch: exactly N superframes, no pacing (sdgen.py-identical headers); --eos marks the last\n"
        "  --fps F            live tick rate (60)\n"
        "  --wire 4|1         wire image width (4)          --chunk N  sectors per WIRE message (32, max 64)\n"
        "  --nocredits        ignore STATUS credits (USB throughput tests only)\n"
        "  --dump-sf FILE     write the superframes (= sdgen.py .rsav)   --dump-wire FILE  write the wire images\n"
        "  --wire-test IN OUT wire images of every 512-B sector of IN (unit test vs sd_wire.py), then exit\n"
        "  --keyctl FIFO      rnv2enc --linkctl FIFO: write key when the Teensy reports lost superframes. Live, also enables the backlog\n"
        "                     discard: no reader, or a standing queue, drops frames until a key (without it: back-pressure only)\n"
        "  --linkcap B/s      the encoder's --linkcap: with --keyctl, lower it live while the reader lags, raise it back after. 0 (default): never touch it\n"
        "  --whole-sf 1|0    Teensy holds only before sector 0, until the superframe is complete; default: leave the Teensy's setting (off after boot).\n"
        "                     Live also: printf WSF1 > /tmp/avlink_sdctl, WSF0 to turn it off\n"
        "  --rnse-file F      write the RNS-E module's version announcement and the chosen stream format to F (NAME=value lines)\n"
        "  --fmts MIN:MAX     stream formats this chain sends (%d:%d); a module that plays none of them gets no stream\n"
        "  --console          copy Teensy console text to stderr      --stats N  stats line every N s   -q\n", AVL_FMT_MIN, AVL_FMT_MAX);
}

int main(int argc, char **argv)
{
    crc_init();
    wire_init();
    const char *wt_in = NULL, *wt_out = NULL;
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
#define ARG (i + 1 < argc ? argv[++i] : (usage(), exit(2), ""))
        if (!strcmp(a, "--dev")) O.dev = ARG;
        else if (!strcmp(a, "--video")) O.video = ARG;
        else if (!strcmp(a, "--audio")) O.audio = ARG;
        else if (!strcmp(a, "--audio-be")) O.audio_be = 1;
        else if (!strcmp(a, "--audio-f32")) O.audio_f32 = 1;
        else if (!strcmp(a, "--no-asrc")) O.no_asrc = 1;
        else if (!strcmp(a, "--gain-db")) { O.gain_db = atof(ARG); O.gain_set = 1; }
        else if (!strcmp(a, "--no-audio")) O.no_audio = 1;
        else if (!strcmp(a, "--yuvcrc")) O.yuvcrc = ARG;
        else if (!strcmp(a, "--maxvid")) O.maxvid = atoi(ARG);
        else if (!strcmp(a, "--k")) O.k = atoi(ARG);
        else if (!strcmp(a, "--eos")) O.eos = 1;
        else if (!strcmp(a, "--fps")) O.fps = atof(ARG);
        else if (!strcmp(a, "--wire")) O.wire = atoi(ARG);
        else if (!strcmp(a, "--chunk")) O.chunk = atoi(ARG);
        else if (!strcmp(a, "--nocredits")) O.nocredits = 1;
        else if (!strcmp(a, "--dump-sf")) O.dump_sf = ARG;
        else if (!strcmp(a, "--dump-wire")) O.dump_wire = ARG;
        else if (!strcmp(a, "--wire-test")) { wt_in = ARG; wt_out = ARG; }
        else if (!strcmp(a, "--keyctl")) O.keyctl = ARG;
        else if (!strcmp(a, "--linkcap")) O.linkcap = atof(ARG);
        else if (!strcmp(a, "--whole-sf")) g_whole_sf = atoi(ARG) ? 2 : 1;
        else if (!strcmp(a, "--console")) O.console = 1;
        else if (!strcmp(a, "--rnse-file")) O.rnse_file = ARG;
        else if (!strcmp(a, "--fmts")) { const char *f = ARG; if (sscanf(f, "%d:%d", &O.fmt_min, &O.fmt_max) != 2) { usage(); return 2; } }
        else if (!strcmp(a, "--stats")) O.stats_s = atoi(ARG);
        else if (!strcmp(a, "-q")) O.quiet = 1;
        else { usage(); return 2; }
    }
    if (O.wire != 4 && O.wire != 1) { usage(); return 2; }
    if (O.fmt_min < 1 || O.fmt_max < O.fmt_min || O.fmt_max > 255) { usage(); return 2; }
    if (wt_in) return wire_test(wt_in, wt_out);
    if (O.chunk < 1 || O.chunk > 64 || O.maxvid < 1 || O.fps < 1) { usage(); return 2; }
    uint32_t ab = O.no_audio ? 0 : (uint32_t)audio_frames_per_sf() * 4;
    if (sf_total_sec(ab, (uint32_t)O.maxvid * 512) > SF_MAX_SECT) {
        fprintf(stderr, "avlink: --maxvid %d + audio exceeds the 256-sector slot\n", O.maxvid);
        return 2;
    }
    int live = O.k == 0;
    if (vsrc_open(&g_vid, O.video, live) || audio_open(&g_aud, O.no_audio ? NULL : O.audio, O.audio_be, O.audio_f32, live)) {
        perror("avlink: input");
        return 1;
    }
    if (O.gain_set && O.gain_db > AUDIO_GAIN_MAX_DB) {   /* no --gain-db: unity, samples pass unchanged (tests, bit-exact sources) */
        fprintf(stderr, "avlink: --gain-db %.1f is over the %.0f dB ceiling (DSP input headroom): using %.0f\n", O.gain_db, AUDIO_GAIN_MAX_DB, AUDIO_GAIN_MAX_DB);
        O.gain_db = AUDIO_GAIN_MAX_DB;
    }
    audio_set_gain_db(&g_aud, O.gain_db);
    g_asrc_ok = live && !asrc_init(&g_asrc, 48000, 48000, 96, 2048, 14.5, 1.0);   /* batch (--k card images): no converter, sdgen.py-identical audio */
    if (live && !g_asrc_ok) fprintf(stderr, "avlink: no memory for the rate converter: the unit resamples\n");
    ratectl_init(&g_rc, 1.0);
    if (O.yuvcrc && !(g_crcf = fopen(O.yuvcrc, "r"))) { perror(O.yuvcrc); return 1; }
    if (O.dump_sf && !(g_dump_sf = fopen(O.dump_sf, "wb"))) { perror(O.dump_sf); return 1; }
    if (O.dump_wire && !(g_dump_wire = fopen(O.dump_wire, "wb"))) { perror(O.dump_wire); return 1; }
    if (O.dev) {
        if (link_open(&g_link, O.dev)) { perror(O.dev); return 1; }
        g_link.console = O.console;
        g_have_link = 1;
        send_config();
        rnse_ver_none(&g_ver);                     /* until the unit announces itself: today's format */
        if (O.rnse_file && rnse_ver_write(O.rnse_file, &g_ver, NULL)) fprintf(stderr, "avlink: %s: %s\n", O.rnse_file, strerror(errno));
    }
    if (O.keyctl && (g_keyfd = open(O.keyctl, O_RDWR | O_NONBLOCK)) < 0) { perror(O.keyctl); return 1; }
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig); signal(SIGPIPE, SIG_IGN);
    g_seq = O.seq0;
    if (g_have_link && live) sdctl_open();
    /* A discard needs a key to end it, and only a pipe can be left full or drained. Otherwise: back-pressure only, as batch and --nocredits. */
    g_can_discard = g_have_link && live && !O.nocredits && g_keyfd >= 0 && g_vid.nonblock;
    g_wait_key = g_can_discard;
    g_t0 = now_us();
    uint64_t period = (uint64_t)(1e6 / O.fps), next_tick = g_t0, next_stats = g_t0 + (uint64_t)O.stats_s * 1000000u;
    int rc = 0;
    uint64_t last_status_t = g_t0, last_cfg_t = g_t0;
    uint64_t last_nstatus = 0, away_t = 0, img_t = 0;
    while (!g_stop) {
        uint64_t t = now_us();
        /* 1. build */
        if (!live) {
            while (g_built < (uint32_t)O.k && (!g_have_link || tq_n < O.maxq)) { plan_fill(1); build_sf(1); }
            if (g_built >= (uint32_t)O.k && (!g_have_link || (!tq_n && !link_pending(&g_link)))) break;
        } else if (t >= next_tick) {
            plan_fill(0);
            backlog_check(t);
            int ended = g_video_done && !fq_n && (O.no_audio || g_aud.fd < 0 || g_aud.eof) &&
                        (g_vid.fd >= 0 || g_aud.fd >= 0);
            if (ended) {
                if (!g_have_link || (!tq_n && !link_pending(&g_link))) break;
            } else if (g_hs_reject) {
                g_hs_blocked++;                    /* the RNS-E module plays no format we send: nothing goes out, the input is dropped */
                if (g_can_discard) video_drop_input();
            } else if (g_have_link && tq_n >= O.maxq) {
                g_late_ticks++; g_late_t = t;      /* USB/credits behind: don't consume a seq, encoder backs up */
            } else if (g_can_discard && g_rd.stalled && !g_stop_tlv && t - g_rd.t_act > RD_POLLING_US && t - away_t < AWAY_PERIOD_US) {
                g_away_ticks++;                    /* nobody reading: no point filling the Teensy, audio stays current in the audio stage */
            } else { build_sf(0); away_t = t; }
            next_tick += tick_period(period, t);
            if (t > next_tick + 4 * period) next_tick = t + period;   /* fell far behind: resync the clock */
        } else if (g_have_link && catchup_due(t, period)) {
            plan_fill(0);
            build_sf(0);
            g_catchups++;
        }
        /* 2. USB */
        if (g_have_link) {
            /* The Teensy sends STATUS only after a message, and drops the link if a message beats its DTR debounce (~15 ms after
             * open). Keep asking until STATUS flows. A later counter reset fails closed; seamless reboot recovery needs an epoch handshake. */
            if (g_link.n_status != last_nstatus) { last_nstatus = g_link.n_status; last_status_t = t; }
            else if (t - last_status_t > 300000u && t - last_cfg_t > 200000u) { send_config(); last_cfg_t = t; }
            if (live) { reader_update(t); backoff_update(t); vhold_update(t); }
            key_feedback(t);
            rnse_update();
            stat_update(t);
            teensy_version(t);
            sdctl_poll();
            if (g_img_wait) img_t = t;             /* a bootstrap image is read once, later: it must outlast the stream around it */
            if (live && !!g_img_wait != g_img_stale && (g_img_wait || t - img_t > IMG_HOLD_US)) { g_img_stale = !!g_img_wait; send_config(); }
            if (g_cfg_dirty) { g_cfg_dirty = 0; send_config(); }
            tx_pump();
            if (link_write(&g_link) < 0) { fprintf(stderr, "avlink: write error: %s\n", strerror(errno)); rc = 1; break; }
        }
        /* 3. wait for input / output / tick */
        struct pollfd p[3]; int np = 0;
        if (g_have_link) { p[np].fd = g_link.fd; p[np].events = POLLIN | (link_pending(&g_link) ? POLLOUT : 0); np++; }
        if (live && g_vid.nonblock && (vsrc_wants_input(&g_vid) || (g_vid.fd >= 0 && !g_vid.eof && g_can_discard && (g_wait_key || g_rd.stalled || g_hs_reject)))) { p[np].fd = g_vid.fd; p[np].events = POLLIN; np++; }
        if (live && audio_poll_fd(&g_aud) >= 0) { p[np].fd = g_aud.fd; p[np].events = POLLIN; np++; }
        int64_t wait_us = 5000;                 /* to the microsecond: rounding down to whole ms made poll(0) spin through the last ms of every tick */
        if (live) { wait_us = (int64_t)(next_tick - now_us()); if (wait_us < 0) wait_us = 0; if (wait_us > 5000) wait_us = 5000; }
        struct timespec wait_ts = {0, (long)wait_us * 1000};
        ppoll(p, (nfds_t)np, &wait_ts, NULL);
        for (int i = 0; i < np; i++) {
            if (g_have_link && p[i].fd == g_link.fd && (p[i].revents & (POLLIN | POLLHUP | POLLERR))) {
                if (link_read(&g_link) < 0 && g_link.hup) {
                    fprintf(stderr, "avlink: %s\n", g_link.credit_error
                            ? "credit accounting lost synchronization; restart the sender"
                            : "device hung up");
                    rc = 1; g_stop = 1;
                }
            } else if (p[i].fd == g_vid.fd && (p[i].revents & (POLLIN | POLLHUP))) {
                vsrc_read(&g_vid, 65536);
            } else if (p[i].fd == g_aud.fd && (p[i].revents & (POLLIN | POLLHUP))) {
                audio_read_avail(&g_aud);
            }
        }
        if (O.stats_s && now_us() >= next_stats) { print_stats("STAT"); next_stats += (uint64_t)O.stats_s * 1000000u; }
    }
    if (g_have_link) { link_drain(&g_link, 2000); link_read(&g_link); }
    sdctl_close();
    print_stats("END");
    if (g_dump_sf) fclose(g_dump_sf);
    if (g_dump_wire) fclose(g_dump_wire);
    if (g_have_link) link_close(&g_link);
    audio_close(&g_aud);
    return rc;
}
