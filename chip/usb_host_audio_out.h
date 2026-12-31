/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 w0ts */
/* USB host: the FM-1's own sound to a hosted device (FELUCCA_USB_HOST_AUDIO; usb_host_audio.h includes this). The device
 * whose audio comes in (uha) and that has an isochronous OUT data endpoint too (uh_parse_audio_out: a Digitone II's 0x03,
 * IF1 alt 1, 48 kHz, 2 x 32 bit) gets one packet a frame on EP4's transmit half, sent by uha_service right after the IN
 * request.
 *   the source   the render's mix as it is before the device's audio replaces it (usb_host_audio_out_put, the audio
 *                interrupt): the FM-1's sound only, never what came in, so nothing goes round (the User, 2026-12-04: "no
 *                feedback loop")
 *   the rate     resampled from the I2S clock (~44,117.6 Hz) to 48 kHz; each packet carries as many frames as the
 *                device's last IN packet (its own clock, implicit feedback: its feedback endpoint is not read); the
 *                ring's fill steers the resampler
 *   the format   16-bit samples, left-justified in the device's subslot (a Digitone II: 24 bit in 4 bytes)
 * Not measured on an FM-1 yet: whether USB0 sends isochronous OUT as a host, and with an IN on the same endpoint
 * number's other half. */
#pragma once

#define UHO_ON 0                                        /* the OUT off (the User, 2026-12-04: "disable the usb audio fm1->dn2
                                                         * ... it was lagging anyway": the Launchpad's turns get its half of
                                                         * the frame) */
#define UHO_N 1024u                                     /* the ring's frames at the I2S rate (a power of two): 23 ms */
#define UHO_TGT 512u                                    /* the fill the sender steers to: two render blocks and a half */
#define UHO_MAXF 49u                                    /* a packet's frames at most (the IN's: 48 or 49) */
#define UHO_I2S_HZ 44117.647f

static uint32_t uho_ring[UHO_N];                        /* L (16 bit) | R << 16, the FM-1's own sound */
static volatile uint32_t uho_w, uho_r;
static uint32_t uho_buf[(UHO_MAXF * 8u + 3u) / 4u] __attribute__((aligned(4)));   /* the packet in flight (EP4 TADR) */
static struct {
    uh_audio_t pend;                                    /* the probe's find (its OUT alternate set) */
    volatile uint8_t on, go;
    uint8_t sub, ch;
    uint16_t frame;                                     /* the USB frame the last packet went out in */
    uint32_t pos;                                       /* Q16 position between ring frames */
    float err;
    volatile uint32_t pkts, frames, dry, overruns, busy, puts, peak, peak_ms, peak_last;
} uho;

static void uho_start(void)
{
    if (!uho.pend.found)
        return;
    uho.sub = uho.pend.sub, uho.ch = uho.pend.ch;
    uho.go = 0, uho.pos = 0, uho.err = 0.0f;
    uho_r = uho_w;
    RING_PUBLISH();
    sie_wr(S_INDEX, 4);
    sie_wr(S_TXMAXP, 0xFF);                             /* (AC79 USB0's DMA maximum, as the device side's EP4 IN) */
    sie_wr(S_TXCSR1, 0x48);                             /* ClrDataTog | FlushFIFO */
    sie_wr(S_TXCSR2, 0x20);                             /* MODE: the TX half (as the host's bulk OUT) */
    sie_wr(S_TXTYPE, (uint32_t)(1u << 4 | uho.pend.ep));   /* isochronous, its endpoint */
    sie_wr(S_TXINTERVAL, 1);
    uho.on = 1;
}
static void uho_stop(void)
{
    uho.on = 0;
    uho.pend.found = 0;
}

/* The audio interrupt, the render's block before the device's audio replaces it: into the ring (16 bit). n frames of
 * L, R int32 (16 bit << 8, as the output's 24 bit) */
static void usb_host_audio_out_put(const int32_t *o, uint32_t n)
{
    uint32_t w = uho_w, k;
    if (!uho.on)
        return;
    if (UHO_N - (w - uho_r) < n) {
        uho.overruns++;                                 /* nobody sends it (the device stopped asking): dropped */
        return;
    }
    for (k = 0; k < n; k++) {
        int32_t l = o[2u * k] >> 8, r = o[2u * k + 1u] >> 8;
        l = l > 32767 ? 32767 : l < -32768 ? -32768 : l;
        r = r > 32767 ? 32767 : r < -32768 ? -32768 : r;
        if ((uint32_t)(l < 0 ? -l : l) > uho.peak) uho.peak = (uint32_t)(l < 0 ? -l : l);
        uho_ring[(w + k) & (UHO_N - 1u)] = (uint32_t)(uint16_t)l | (uint32_t)(uint16_t)r << 16;
    }
    RING_PUBLISH();
    uho_w = w + n;
    uho.puts++;
}

static int uho_busy(void)                               /* the frame's OUT still in the endpoint (INDEX 4 after) */
{
    if (!uho.on)
        return 0;
    sie_wr(S_INDEX, 4);
    return (sie_rd(S_TXCSR1) & 0x03u) != 0u;
}

/* one subslot: the 16-bit sample left-justified, little-endian */
static uint8_t *uho_put_sub(uint8_t *p, int32_t v, uint32_t sub)
{
    uint32_t k;
    for (k = 0; k + 2u < sub; k++)
        *p++ = 0;
    *p++ = (uint8_t)v;
    *p++ = (uint8_t)(v >> 8);
    return p;
}

/* TIMER5, in uha_service after the frame's IN request (INDEX 4): this frame's packet, nf frames (the last IN's count) */
static void uho_send(uint16_t f, uint32_t nf)
{
    uint32_t r = uho_r, fill = uho_w - r, pos = uho.pos, step, k;
    uint8_t *p = (uint8_t *)uho_buf;
    float adj;
    if (!uho.on || f == uho.frame)
        return;
    if (sie_rd(S_TXCSR1) & 0x03u) {                     /* (the last one not gone yet: this frame skipped, counted) */
        uho.busy++;
        return;
    }
    uho.frame = f;
    nf = nf < 1u ? 48u : nf > UHO_MAXF ? UHO_MAXF : nf;
    if (!uho.go && fill >= UHO_TGT) {
        uho.go = 1;
        r = uho_w - UHO_TGT;
        pos = 0;
        uho.err = 0.0f;
        fill = UHO_TGT;
    }
    uho.err += ((float)fill - (float)UHO_TGT - uho.err) * 0.02f;
    adj = uho.err * 2.0f;
    adj = adj > 600.0f ? 600.0f : adj < -600.0f ? -600.0f : adj;
    step = (uint32_t)(65536.0f * UHO_I2S_HZ / (float)UHA_RATE + adj);   /* ring frames per device frame, Q16 */
    if (uho.go && fill < (uint32_t)(((uint64_t)nf * step) >> 16) + 2u) {
        uho.dry++;                                      /* the render fell behind: silence, prime again */
        uho.go = 0;
    }
    for (k = 0; k < nf; k++) {
        int32_t l = 0, rr = 0;
        if (uho.go) {
            uint32_t i = pos >> 16, a = uho_ring[(r + i) & (UHO_N - 1u)], b = uho_ring[(r + i + 1u) & (UHO_N - 1u)];
            int32_t fr = (int32_t)(pos & 0xFFFFu);
            l = (int16_t)a + ((((int32_t)(int16_t)b - (int16_t)a) * fr) >> 16);
            rr = (int16_t)(a >> 16) + ((((int32_t)(int16_t)(b >> 16) - (int16_t)(a >> 16)) * fr) >> 16);
            pos += step;
        }
        p = uho_put_sub(p, l, uho.sub);
        if (uho.ch == 2u)
            p = uho_put_sub(p, rr, uho.sub);
    }
    if (uho.go) {
        RING_PUBLISH();
        uho_r = r + (pos >> 16);
        uho.pos = pos & 0xFFFFu;
    }
    fm1_usb_ep4_send(uho_buf, (uint32_t)(p - (uint8_t *)uho_buf));
    sie_wr(S_TXCSR1, 0x01u);                            /* TxPktRdy: out in this frame */
    uho.pkts++;
    uho.frames += nf;
    if (fm1_ms - uho.peak_ms >= 1000u) {
        uho.peak_last = uho.peak;
        uho.peak = 0;
        uho.peak_ms = fm1_ms;
    }
}

/* main loop: on, packets, frames, dry (silence sent), overruns (the render's blocks dropped), busy (a frame skipped: the
 * last packet not gone), blocks put, last second's peak |sample| (16 bit) */
static void usb_host_audio_out_counts(uint32_t c[8])
{
    c[0] = uho.on, c[1] = uho.pkts, c[2] = uho.frames, c[3] = uho.dry;
    c[4] = uho.overruns, c[5] = uho.busy, c[6] = uho.puts, c[7] = uho.peak_last;
}
