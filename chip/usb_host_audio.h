/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 w0ts */
/* USB host: a hosted device's audio in (FELUCCA_USB_HOST_AUDIO; usb_host.c includes this after its state). The first device
 * with an isochronous IN data endpoint (uh_parse_audio_in: a Digitone II's 0x83 at full speed, 48 kHz, 2 x 32 bit) streams
 * into host EP4: one packet a frame, asked by the 2 kHz poll (uha_service, TIMER5) while that device has the bus alone;
 * its samples as 16-bit pairs into uha_ring; the audio interrupt plays them (usb_host_audio_play), resampled from the
 * device's rate to the I2S clock (~44,117.6 Hz) and steered by the ring's fill, as uac_play does the computer's.
 *   one address  USB0 has one FADDR: FADDR may change only with no audio request outstanding (UHA_BUSY, uh_poll and
 *                uh_hold wait for it); the audio runs only with its device alone on the bus: found beside another,
 *                its alternate is not set; another found beside it, it goes back to alternate 0 (uh_multi_task)
 *   the hub      scanned for a second device once a second while the audio streams (each scan holds the bus a few ms)
 * Not measured on an FM-1 yet: whether USB0's full-speed SIE does isochronous IN as a host at all, and RXMAXP 0xFF with
 * packets over 255 bytes (as the device side's own isochronous OUT takes them). */
#pragma once

#define UHA_MAXP 400u                                   /* a packet's bytes at most (the Digitone II: 392) */
#define UHA_N 2048u                                     /* the ring's frames (a power of two): 43 ms at 48 kHz */
#define UHA_TGT 640u                                    /* the fill the player steers to: 13 ms (a hub port's status read,
                                                         * once a second, stops the stream a few ms; at 8 ms the cue ran dry
                                                         * twice a second beside a Launchpad, cue23 2026-12-04, with no
                                                         * packet lost) */
#define UHA_RATE 48000u                                 /* the device's rate (the Digitone II's only one) */

#define UHA_BUF_W 512u                                  /* the buffer, 2 KB: on the FM-1 (cue8, 2026-12-04) RXCOUNT read a
                                                         * position running by 384 a packet in a 1 KB window, not the packet's
                                                         * length; if the DMA writes there too, a 400 B buffer is overrun. Past
                                                         * UHA_MAXP it is filled with UHA_FILL and checked after each packet */
#define UHA_FILL 0xA5A55A5Au
static uint32_t uha_buf[UHA_BUF_W] __attribute__((aligned(4)));
#define UHA_BACK 6u                                     /* two devices (8 lost 4.7 packets/s = clicks, 6/4/2/0 none: cue-debug sweep 2026-12-05): the call of the frame the audio's device has the bus
                                                         * back (uha_shared_turns) */
static uint8_t uha_back = UHA_BACK;
#define UHA_MARK 0x5AA5C33Cu                            /* the buffer's first 8 bytes before each request: a packet that
                                                         * leaves them is counted (wrote_none; cue12 2026-12-04: every packet
                                                         * at the receive address, none at EP4_TADR, which the OUT now uses) */
static void uha_fill(void)
{
    uint32_t k;
    for (k = (UHA_MAXP + 3u) / 4u; k < UHA_BUF_W; k++)
        uha_buf[k] = UHA_FILL;
}
static uint32_t uha_ring[UHA_N];                        /* L (16 bit) | R << 16 */
static volatile uint32_t uha_w, uha_r;
#define UHA_LOG 64u
static uint32_t uha_log[UHA_LOG];                       /* the stream's first packets as they came, a diagnostic
                                                         * (usb_host_audio_log): frames from the request to the take (3 bits)
                                                         * << 26 | the frame it was taken in (10 bits) << 16 | RXCOUNT2 raw
                                                         * << 8 | RXCOUNT1 raw. Bits 29..31 stay 0: an entry is never
                                                         * negative (cue7's log put the frame in bit 31: read as the end) */
static volatile uint32_t uha_log_n;
static struct {
    uh_audio_t pend;                                    /* the probe's find, started with its device (uh_start_ep) */
    uint8_t pend_addr, pend_mps;                        /* its address and control endpoint size */
    volatile uint8_t on, req;                           /* streaming from device `i`; a request outstanding */
    uint8_t i, go;
    uint8_t sub, ch;
    uint32_t pos, req_ms;
    uint16_t frame;                                     /* the USB frame the last request went out in */
    uint16_t hz_frame;                                  /* the frame rate: frames counted over each 1000 ms of fm1_ms */
    uint32_t hz_ms, hz_n, frame_hz;
    float err, integ;                                   /* the fill's error (filtered); its integral: the rate gap held */
    volatile uint32_t pkts, frames, empty, errs, overruns, shared, underruns, plays, stale, frame_stuck, shorts, longs;
    uint32_t quiet_sent, quiet_ok;                      /* alternate 0 asked at a stream's end; answered */
    uint32_t spills, spill_words, spill_last;           /* packets that wrote past UHA_MAXP, words, the last one's offset */
    uint32_t pkt_ms, gap_max, fill_min;                 /* the last packet's time, the longest gap between two (ms), the
                                                         * lowest fill a block found; both since the last read */
    uint32_t nested;                                    /* services run inside the render (usb_host_audio_nested) */
    uint32_t peak, peak_ms, peak_last;                  /* the stream's largest |sample| (16 bit) this second, last second's */
    uint32_t wrote_rx, wrote_tx, wrote_none;            /* packets found at EP4_RADR, at EP4_TADR, at neither (marks intact) */
    uint32_t late, late_tx, tx_waits, tx_wait_ms;       /* packets taken 2+ frames after their request; of those, within
                                                         * 2 ms of a MIDI OUT's start; OUTs held back (none now) */
    uint32_t raw0, raw1;                                /* the latest packet's first 8 bytes as they came (a diagnostic) */
    uint32_t last_n;                                    /* the last packet's frames: the OUT sends as many (usb_host_audio_out.h) */
    uint16_t handed;                                    /* the frame whose rest went to the other device */
    /* the frame's hand-over, measured (cue17 2026-12-04: the Launchpad never had a turn again beside the Digitone's
     * audio): what held it; at which of TIMER5's calls in the frame (~0.1 ms each) the audio IN came, the OUT was seen
     * gone (9 = 9 or later) */
    uint8_t tick, out_wait;
    uint16_t tick_f;
    uint32_t ho_ok, ho_tx, ho_out, ho_cut, in_at[10], out_at[10];
} uha;
#define UHA_BUSY() (uha.req != 0 || uho_busy())      /* (uho_busy: INDEX 4 after it) */
#include "usb_host_audio_out.h"                         /* the FM-1's own sound to the same device, on EP4's TX half */

/* main loop, the device just started on slot i (uh_start_ep): its audio on EP4 if the probe found one */
/* words past UHA_MAXP the DMA wrote since the last fill (counted, the last one's byte offset kept), and filled again */
static void uha_spill_check(void)
{
    uint32_t k, n = 0, last = 0;
    for (k = (UHA_MAXP + 3u) / 4u; k < UHA_BUF_W; k++)
        if (uha_buf[k] != UHA_FILL)
            n++, last = k * 4u, uha_buf[k] = UHA_FILL;
    if (n) {
        uha.spills++;
        uha.spill_words += n;
        uha.spill_last = last;
    }
}
static void uha_start(uint32_t i, uint8_t addr)
{
    if (!uha.pend.found || uha.pend_addr != addr)
        return;
    uha.i = (uint8_t)i;
    uha.sub = uha.pend.sub, uha.ch = uha.pend.ch;
    uha.req = 0, uha.go = 0;
    uha.gap_max = 0, uha.fill_min = 0xFFFFFFFFu;
    uha.integ = 0.0f;
    uha_r = uha_w;
    RING_PUBLISH();
    uha_fill();
    uha_buf[0] = uha_buf[1] = UHA_MARK;
    uha.last_n = 48u;
    fm1_usb_ep4_rxbuf(uha_buf);
    sie_wr(S_INDEX, 4);
    sie_wr(S_RXMAXP, 0xFF);                             /* (as the device side's EP4 OUT: no byte limit there) */
    sie_wr(S_RXCSR1, 0x90);                             /* clear data toggle, flush */
    sie_wr(S_RXCSR2, 0);
    sie_wr(S_RXTYPE, (uint32_t)(1u << 4 | uha.pend.ep));   /* isochronous, its endpoint */
    sie_wr(S_RXINTERVAL, 1);                            /* every frame */
    fm1_usb_ep_enable(1u << 4);
    uha.on = 1;
    uho_start();                                        /* (its OUT too, if the probe set its alternate) */
}
static void uha_stop(void)
{
    uha.on = 0, uha.req = 0;
    uha.pend.found = 0;
    uho_stop();
}

/* a packet's samples into the ring (TIMER5): 16-bit pairs, the top 16 bits of each; mono doubled */
static void uha_take(const uint8_t *p, uint32_t n)
{
    uint32_t fb = (uint32_t)uha.sub * uha.ch, k, w = uha_w;
    n /= fb;
    if (!n) {
        uha.empty++;
        return;
    }
    if (n < 47u)
        uha.shorts++;                                   /* (the Digitone sends 48 or 49 frames a packet, never fewer) */
    else if (n > 49u)
        uha.longs++;
    if (UHA_N - (w - uha_r) < n) {
        uha.overruns++;                                 /* nobody plays it (or the rates part): dropped */
        return;
    }
    uha.raw0 = (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
    uha.raw1 = (uint32_t)p[4] | (uint32_t)p[5] << 8 | (uint32_t)p[6] << 16 | (uint32_t)p[7] << 24;
    for (k = 0; k < n; k++, p += fb) {
        uint32_t l = (uint32_t)(p[uha.sub - 1u] << 8 | p[uha.sub - 2u]);
        uint32_t r = uha.ch == 2u ? (uint32_t)(p[2u * uha.sub - 1u] << 8 | p[2u * uha.sub - 2u]) : l;
        int32_t a = (int16_t)l, b = (int16_t)r;
        a = a < 0 ? -a : a, b = b < 0 ? -b : b;
        if ((uint32_t)a > uha.peak) uha.peak = (uint32_t)a;
        if ((uint32_t)b > uha.peak) uha.peak = (uint32_t)b;
        uha_ring[(w + k) & (UHA_N - 1u)] = l | r << 16;
    }
    if (fm1_ms - uha.peak_ms >= 1000u) {
        uha.peak_last = uha.peak;
        uha.peak = 0;
        uha.peak_ms = fm1_ms;
    }
    RING_PUBLISH();
    uha_w = w + n;
    if (uha.pkts && fm1_ms - uha.pkt_ms > uha.gap_max)
        uha.gap_max = fm1_ms - uha.pkt_ms;
    uha.pkt_ms = fm1_ms;
    uha.pkts++;
    uha.frames += n;
    uha.last_n = n;
}

/* TIMER5, in uh_poll: the packet in, the next asked. Only while the audio's device has the bus alone and the main loop
 * does not want it (uh.hold): then nothing new is asked, and the one outstanding ends within its frame */
#if UH_DEVS > 1
/* Two devices, as measured (cue18, 2026-12-04): the audio asked in frame N goes on the bus at frame N+1's start, IN and OUT
 * together; asked again at once, the audio's device held the bus all the time and the other device had no turn at all.
 * So once the frame's audio is in and out, the other device has its turn (its MIDI) until TIMER5's call uha_back of the
 * frame (~0.1 ms each: ~0.8 ms in); then the audio's device again, and the next frame's audio asked before that frame
 * starts. FADDR changes only between turns. uha_back 0: asked as soon as the audio came in (never handed over).
 * 1 = ask the audio now */
static int uha_shared_turns(uint16_t f)
{
    const uint32_t o = uha.i ^ 1u;
    if (!uh_d[o].run)
        return uh.cur == uha.i;
    if (uh.cur == uha.i) {
        if (!uha_back || uha.tick >= uha_back || uha.handed == f)
            return 1;
        if (uh_d[uha.i].tx_count) {                     /* its MIDI OUT not ACKed yet */
            uha.ho_tx++;
            return 0;
        }
        if (uho_busy()) {                               /* the audio OUT still in the endpoint */
            uha.ho_out++;
            return 0;
        }
        if (!uh_cut(uha.i)) {
            uha.ho_cut++;
            return 0;
        }
        uha.handed = f;
        uha.ho_ok++;
        uh_turn(o);
        return 0;
    }
    if (uha.tick < uha_back)
        return 0;                                       /* the other device's part of the frame */
    if (uh_d[o].tx_count) {                             /* its OUT as the bus has it: an ACK taken now (only its own
                                                         * service took it, and the 2 kHz poll started the next OUT first:
                                                         * no audio at all during a Launchpad's LED burst, in the model) */
        sie_wr(S_INDEX, o + 1u);
        uh_tx_poll(&uh_d[o], o);                        /* (no new OUT: too late in its part, uh_tx_poll) */
    }
    if (uh_d[o].tx_count) {
        uha.shared++;                                   /* its OUT not ACKed yet: the audio waits */
        return 0;
    }
    (void)uh_cut(o);                                    /* (an answer with no room stays in its endpoint) */
    uh_turn(uha.i);
    return 1;
}
#endif

static void uha_service(void)
{
    uint32_t csr, n;
    if (!uha.on)
        return;
    {                                                   /* the bus's frame rate, as the SIE counts frames (a host's should
                                                         * be 1000 a second) */
        uint16_t f = (uint16_t)(sie_rd(S_FRAME1) | (sie_rd(S_FRAME2) & 7u) << 8);
        uha.hz_n += (uint32_t)((f - uha.hz_frame) & 0x7FFu);
        uha.hz_frame = f;
        if (fm1_ms - uha.hz_ms >= 1000u) {
            uha.frame_hz = uha.hz_n * 1000u / (fm1_ms - uha.hz_ms);
            uha.hz_n = 0;
            uha.hz_ms = fm1_ms;
        }
    }
    if (uha.hz_frame != uha.tick_f) {                   /* TIMER5's calls in the frame (the shared turns' clock) */
        uha.tick_f = uha.hz_frame, uha.tick = 0;
    } else if (uha.tick < 255u) {
        uha.tick++;
    }
    if (uha.out_wait && !uho_busy()) {
        uha.out_wait = 0;
        uha.out_at[uha.tick < 9u ? uha.tick : 9u]++;
    }
    sie_wr(S_INDEX, 4);
    csr = sie_rd(S_RXCSR1);
    if (csr & 0x01u) {                                  /* RxPktRdy */
        const uint32_t c1 = sie_rd(S_RXCOUNT1) & 0xFFu, c2 = sie_rd(S_RXCOUNT2) & 0xFFu;
        n = c1 | c2 << 8;
        if (uha_log_n < UHA_LOG)
            uha_log[uha_log_n++] = ((uint32_t)(uha.hz_frame - uha.frame) & 7u) << 26 | (uha.hz_frame & 0x3FFu) << 16 |
                                   c2 << 8 | c1;
        fm1_usb_rx_sync();
        uha.in_at[uha.tick < 9u ? uha.tick : 9u]++;
        {
            const int rx = uha_buf[0] != UHA_MARK || uha_buf[1] != UHA_MARK;
            uha.wrote_rx += (uint32_t)rx, uha.wrote_none += (uint32_t)!rx;
            uha_take((const uint8_t *)uha_buf, n > UHA_MAXP ? UHA_MAXP : n);
            if (((uint32_t)(uha.hz_frame - uha.frame) & 7u) >= 2u) {   /* a frame's packet lost (cue12: 6 %, every ~20
                                                         * frames, the MIDI clock's pace at 120 BPM: a guess) */
                uha.late++;
                if (fm1_ms - uh_d[uha.i].tx_ms <= 2u)
                    uha.late_tx++;
            }
            uha_buf[0] = uha_buf[1] = UHA_MARK;
        }
        uha_spill_check();
        sie_wr(S_RXCSR1, 0x10u);                        /* FlushFIFO, as the device side's EP4 OUT clears a packet (its
                                                         * RXCOUNT is right there); RxPktRdy cleared with it */
        sie_wr(S_RXCSR1, 0);
        fm1_usb_ep4_rxbuf(uha_buf);                     /* (the DMA address set again for each packet) */
        uha.req = 0;
    } else if (csr & 0x0Cu) {                           /* Error / DataError (an isochronous packet lost) */
        uha.errs++;
        sie_wr(S_RXCSR1, 0);
        uha.req = 0;
    } else if (uha.req && fm1_ms - uha.req_ms >= 3u) {
        uha.stale++;                                    /* no answer, no error in 2+ frames: cut (it must not hold FADDR) */
        sie_wr(S_RXCSR1, 0);
        uha.req = 0;
    }
#if UH_DEVS > 1
    if (uh.hold)
        return;
#endif
    if (!uha.req) {
        /* one request a USB frame: the poll runs at 2 kHz, and a second IN in the same frame came back empty (11 % of
         * the packets on the Digitone II, 2026-12-04: the ring ran dry). The frame number as the SIE counts it; if it
         * does not move for 2 ms, asked all the same (counted) */
        uint16_t f = (uint16_t)(sie_rd(S_FRAME1) | (sie_rd(S_FRAME2) & 7u) << 8);
#if UH_DEVS > 1
        if (!uha_shared_turns(f))
            return;
#endif
        if (f == uha.frame) {
            if (fm1_ms - uha.req_ms < 2u)
                return;
            uha.frame_stuck++;
        }
        uha.frame = f;
        sie_wr(S_INDEX, 4);
        sie_wr(S_RXCSR1, 0x20u);                        /* ReqPkt */
        uha.req_ms = fm1_ms;
        uha.req = 1;
        uho_send(f, uha.last_n);                        /* the frame's OUT, as many frames as the last IN brought */
        uha.out_wait = (uint8_t)uho.on;
    }
}


/* TIMER5, every tick but usb_poll's, and while the render runs (usb_poll waits for the render's end: a render every 5.8 ms took 1-2 frames' requests
 * with it, 790 packets a second of 1000 on the Digitone II, 42 % of the blocks dry, 2026-12-04). As uac_service on the
 * device side: only EP4 (INDEX set on every access) and the ring's producer side; usb_poll never runs nested. Never
 * while the main loop holds the bus (a control transfer of its own on INDEX 0) */
static void usb_host_audio_nested(void)
{
    if (!uha.on || uh.hold || !uh.on || uh.fresh)
        return;                                         /* (uh.fresh: a turn to come, FADDR may still be the hub's) */
    uha_service();
    uha.nested++;
}

/* The audio interrupt, after the render: the device's audio mixed into the block, the FM-1's own sound with it (the User,
 * 2026-12-04: "fm1 + dn2 cue play on fm1 output"), at gain_q12 (4096 = as sent; the 16-bit samples to the output's 24
 * bit), the sum held to the 16-bit range. Priming or dry: the block as it was. 1 = streaming, 0 = not */
#define UHA_MAX (32767 << 8)
#define UHA_KI 0.01f                                    /* the integral's gain a block (~172 a second) */
#define UHA_ADJ_MAX 1500.0f                             /* the steering's reach, Q16 of ~71,300: +-2.1 % */
static int32_t uha_mix(int32_t a, float b)
{
    const float s = (float)a + b;
    return s > (float)UHA_MAX ? UHA_MAX : s < -(float)UHA_MAX ? -UHA_MAX : (int32_t)s;
}
static int usb_host_audio_play(int32_t *out, uint32_t n, uint32_t gain_q12)
{
    uint32_t r = uha_r, fill = uha_w - r, i, pos = uha.pos, step;
    float g = (float)gain_q12 * (1.0f / 16.0f), adj;
    if (!uha.on) {
        uha.go = 0;
        return 0;
    }
    if (!uha.go) {
        if (fill < UHA_TGT)
            return 1;                                   /* priming: the FM-1's own sound alone */
        r = uha_w - UHA_TGT;
        pos = 0;
        uha.err = 0.0f;
        uha.go = 1;
        fill = UHA_TGT;
    }
    if (fill < uha.fill_min)
        uha.fill_min = fill;
    uha.err += ((float)fill - (float)UHA_TGT - uha.err) * 0.05f;
    /* proportional and integral: the integral holds the rate gap (the Digitone's packets short of 48 kHz on the I2S
     * clock: 47,647 frames/s, cue-debug 2026-12-05), so the fill goes back to UHA_TGT. Proportional alone, the fill sat
     * ~260 frames under it and a block (~281 frames) ran it dry every ~4 s. Kept across a dry (the gap stays) */
    uha.integ += uha.err * UHA_KI;
    uha.integ = uha.integ > UHA_ADJ_MAX ? UHA_ADJ_MAX : uha.integ < -UHA_ADJ_MAX ? -UHA_ADJ_MAX : uha.integ;
    adj = uha.err * 2.0f + uha.integ;
    adj = adj > UHA_ADJ_MAX ? UHA_ADJ_MAX : adj < -UHA_ADJ_MAX ? -UHA_ADJ_MAX : adj;
    step = (uint32_t)(65536.0f * (float)UHA_RATE / 44117.647f + adj);   /* the device's frames per I2S frame, Q16 */
    if (fill < (uint32_t)(((uint64_t)n * step) >> 16) + 2u) {
        uha.underruns++;                                /* ran dry: silence, prime again */
        uha.go = 0;
        RING_PUBLISH();
        uha_r = uha_w;
        return 1;
    }
    RING_PUBLISH();
    for (i = 0; i < n; i++) {
        uint32_t k = pos >> 16, a = uha_ring[(r + k) & (UHA_N - 1u)], b = uha_ring[(r + k + 1u) & (UHA_N - 1u)];
        float fr = (float)(pos & 0xFFFFu) * (1.0f / 65536.0f);
        float l = (float)(int16_t)a + ((float)(int16_t)b - (float)(int16_t)a) * fr;
        float rr = (float)(int16_t)(a >> 16) + ((float)(int16_t)(b >> 16) - (float)(int16_t)(a >> 16)) * fr;
        out[2u * i] = uha_mix(out[2u * i], l * g);
        out[2u * i + 1u] = uha_mix(out[2u * i + 1u], rr * g);
        pos += step;
    }
    RING_PUBLISH();
    uha_r = r + (pos >> 16);
    uha.pos = pos & 0xFFFFu;
    uha.plays++;
    return 1;
}

/* main loop: the shared turns, measured: c[0] uha_back, c[1] handed, c[2..4] held by the MIDI OUT / the audio OUT / the
 * cut, c[5..14] the audio IN came at TIMER5's call 0..9+ of its frame, c[15..24] the OUT seen gone at 0..9+. back >= 0
 * sets uha_back first (0..9) */
static void usb_host_audio_share(int back, uint32_t c[25])
{
    uint32_t k;
    if (back >= 0)
        uha_back = (uint8_t)(back > 9 ? 9 : back);
    c[0] = uha_back, c[1] = uha.ho_ok, c[2] = uha.ho_tx, c[3] = uha.ho_out, c[4] = uha.ho_cut;
    for (k = 0; k < 10u; k++)
        c[5u + k] = uha.in_at[k], c[15u + k] = uha.out_at[k];
}

/* main loop: the counters (a probe's read-out) */
/* the log's entry k (0 when not there), and its length; usb_host_audio_log_clear starts it again */
static uint32_t usb_host_audio_log(uint32_t k) { return k < uha_log_n ? uha_log[k] : 0u; }
static uint32_t usb_host_audio_log_n(void) { return uha_log_n; }
static void usb_host_audio_log_clear(void) { uha_log_n = 0; }
static void usb_host_audio_counts(uint32_t c[31])   /* (c[29] c[30] reset by the read) */
{
    c[29] = uha.gap_max, c[30] = uha.fill_min;
    uha.gap_max = 0, uha.fill_min = 0xFFFFFFFFu;
    c[10] = uha.frame_stuck, c[11] = uha.frame_hz, c[12] = uha.shorts, c[13] = uha.longs;
    c[14] = uha.quiet_sent, c[15] = uha.quiet_ok;
    c[16] = uha.spills, c[17] = uha.spill_words, c[18] = uha.spill_last, c[19] = uha.nested;
    c[20] = uha.peak_last, c[21] = uha.raw0, c[22] = uha.raw1;
    c[23] = uha.wrote_rx, c[24] = uha.wrote_tx, c[25] = uha.wrote_none;
    c[26] = uha.late, c[27] = uha.late_tx, c[28] = uha.tx_waits;
    c[0] = uha.on, c[1] = uha.pkts, c[2] = uha.frames, c[3] = uha.errs, c[4] = uha.empty;
    c[5] = uha.overruns, c[6] = uha.underruns, c[7] = uha.shared, c[8] = uha.stale, c[9] = uha.plays;
}
