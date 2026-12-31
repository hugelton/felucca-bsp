/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 Kerem Kilic (Ellic Studio)
 * Copyright (C) 2026 Adrien Tibi (Recursive Field Instruments)
 * Ported from Melodee; source revisions and MPL permission: see NOTICE. */
/* USB MIDI host (chip/usb_host.c, usb_host_desc.h): the production code against a model of the SIE and of
 * what hangs on the cable. The model answers EP0 requests the way a keyboard, a hub and a mass-storage stick do,
 * so this tests the enumeration order, the hub handling, the packet filter and the fault paths. With
 * FELUCCA_USB_HOST_MSC the stick speaks bulk-only transport too (a CBW on bulk OUT, its data and CSW on bulk IN, over a
 * small disk image), with stalls, a slow device and a cable pulled. It does not test the controller: the register
 * sequences come from the AC79 SDK's USB0 host code and need a bench. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../chip/fm1_usb.h"

/* ------------------------------------------------------- the devices --- */
enum { KBD, HUB, STICK, HID, SYN, NDEV };   /* SYN: a second MIDI device (the two-device tests) */
/* a device the host does not run: the stick, unless the host takes sticks (FELUCCA_USB_HOST_MSC), then a HID keyboard */
#if FELUCCA_USB_HOST_MSC
#define UNSUP HID
#else
#define UNSUP STICK
#endif
typedef struct {
    uint8_t addr, cfg, alt, present, in_default;
    uint8_t out_alt;                    /* the synth: its playback interface's (1) alternate; alt is its capture's (2) */
    uint8_t cls, mps0;
    const uint8_t *cfgd;
    uint16_t cfglen;
    uint8_t ports;                      /* hub: downstream devices by port (1-based), 0 = empty */
    uint8_t port_dev[8], port_pow[8], port_en[8], port_chg[8];
    uint32_t seen_set_cfg, seen_set_if, seen_probe;
} dev_t_;
static dev_t_ dev[NDEV];
static uint8_t kbd_cfg[128], stick_cfg[64], hub_cfg[32], syn_cfg[328];
static uint16_t kbd_cfg_len;
static int root;                        /* the device on the root port, -1 none */
static uint8_t str_on;                  /* the devices answer string requests (the keyboard has a product string) */
static const char *str_product = "Test Keys 25";
static uint32_t str_reads;              /* the keyboard's product string read */
static dev_t_ *dflt;                    /* the device answering at address 0 */

static uint16_t build_kbd_cfg(uint8_t *d, int with_out)
{
    static const uint8_t body[] = {
        9, 4, 0, 0, 0, 1, 1, 0, 0,                      /* IF0 audio control */
        9, 0x24, 1, 0, 1, 9, 0, 1, 1,
        9, 4, 1, 0, 2, 1, 3, 0, 0,                      /* IF1 MIDI streaming, two endpoints */
        7, 0x24, 1, 0, 1, 0x41, 0,
        6, 0x24, 2, 1, 1, 0,
        9, 0x24, 3, 1, 3, 1, 2, 1, 0,
        9, 5, 0x02, 2, 64, 0, 0, 0, 0,                  /* OUT first, as many devices list it */
        5, 0x25, 1, 1, 1,
        9, 5, 0x81, 2, 64, 0, 0, 0, 0,                  /* EP1 IN bulk */
        5, 0x25, 1, 1, 3,
    };
    uint16_t n = 9u + sizeof body;
    static const uint8_t head[9] = {9, 2, 0, 0, 2, 1, 0, 0x80, 50};
    memcpy(d, head, 9);
    memcpy(d + 9, body, sizeof body);
    if (!with_out) {
        memmove(d + 58, d + 72, n - 72u);              /* remove OUT and its class-specific descriptor */
        n -= 14;
        d[31] = 1;
    }
    d[2] = (uint8_t)n;
    d[3] = (uint8_t)(n >> 8);
    return n;
}

/* the synth's configuration as long as the Digitone II's full-speed audio one (dn2-wishes usb-fs-audio.md: 0x148 B, UAC2
 * first, its MIDI interface last): an audio control interface, an audio streaming one with 233 bytes of class
 * descriptors, then the keyboard's MIDI interface; the MIDI endpoints end past byte 320 */
static void build_syn_cfg(void)
{
    static const uint8_t ac[] = {9, 4, 0, 0, 0, 1, 1, 0x20, 0, 9, 0x24, 1, 0, 2, 9, 0, 1, 0, 9, 4, 2, 0, 0, 1, 2, 0x20, 0};
    uint32_t n = 9u;
    memcpy(syn_cfg, kbd_cfg, 9);
    memcpy(syn_cfg + n, ac, sizeof ac), n += sizeof ac;
    /* the Digitone II's full-speed audio streaming interfaces (dn2-wishes usb-fs-audio.md section 4): IF1 alt 1, its
     * playback (OUT 0x03 and its feedback IN 0x82, both to be passed over), IF2 alt 1, its capture (IN 0x83) */
    static const uint8_t as[] = {
        9, 4, 1, 1, 2, 1, 2, 0x20, 0,  0x10, 0x24, 1, 3, 0, 1, 1, 0, 0, 0, 2, 0, 0, 0, 0, 0,  6, 0x24, 2, 1, 4, 0x20,
        7, 5, 0x03, 5, 0x88, 1, 1,  8, 0x25, 1, 0, 0, 0, 0, 0,  7, 5, 0x82, 0x11, 3, 0, 1,
        9, 4, 2, 1, 1, 1, 2, 0x20, 0,  0x10, 0x24, 1, 6, 0, 1, 1, 0, 0, 0, 2, 0, 0, 0, 0, 0,  6, 0x24, 2, 1, 4, 0x20,
        7, 5, 0x83, 0x25, 0x88, 1, 1,  8, 0x25, 1, 0, 0, 0, 0, 0};
    memset(syn_cfg + n, 0, 233 - sizeof as), syn_cfg[n] = (uint8_t)(233 - sizeof as), syn_cfg[n + 1] = 0x24;
    n += 233 - sizeof as;
    memcpy(syn_cfg + n, as, sizeof as), n += sizeof as;
    memcpy(syn_cfg + n, kbd_cfg + 27, (size_t)kbd_cfg_len - 27u), n += kbd_cfg_len - 27u;   /* (the keyboard's IF1 on) */
    assert(n == sizeof syn_cfg);
    syn_cfg[2] = (uint8_t)n, syn_cfg[3] = (uint8_t)(n >> 8), syn_cfg[4] = 3;
}

static void devices_init(void)
{
    static const uint8_t stick[] = {9, 2, 32, 0, 1, 1, 0, 0x80, 50, 9, 4, 0, 0, 2, 8, 6, 0x50, 0,
                                    7, 5, 0x81, 2, 64, 0, 0, 7, 5, 0x02, 2, 64, 0, 0};
    static const uint8_t hub[] = {9, 2, 25, 0, 1, 1, 0, 0xE0, 50, 9, 4, 0, 0, 1, 9, 0, 0, 0,
                                  7, 5, 0x81, 3, 1, 0, 12};
    static const uint8_t hid[] = {9, 2, 25, 0, 1, 1, 0, 0x80, 50, 9, 4, 0, 0, 1, 3, 1, 1, 0,
                                  7, 5, 0x81, 3, 8, 0, 10};
    memset(dev, 0, sizeof dev);
    kbd_cfg_len = build_kbd_cfg(kbd_cfg, 1);
    memcpy(stick_cfg, stick, sizeof stick);
    memcpy(hub_cfg, hub, sizeof hub);
    dev[KBD] = (dev_t_){.present = 1, .cls = 0, .mps0 = 64, .cfgd = kbd_cfg, .cfglen = kbd_cfg_len};
    dev[HUB] = (dev_t_){.present = 1, .cls = 9, .mps0 = 64, .cfgd = hub_cfg, .cfglen = 25, .ports = 4};
    dev[STICK] = (dev_t_){.present = 1, .cls = 0, .mps0 = 8, .cfgd = stick_cfg, .cfglen = 32};
    dev[HID] = (dev_t_){.present = 1, .cls = 0, .mps0 = 8, .cfgd = hid, .cfglen = 25};
    build_syn_cfg();
    dev[SYN] = (dev_t_){.present = 1, .cls = 0, .mps0 = 64, .cfgd = syn_cfg, .cfglen = sizeof syn_cfg};
    root = -1;
    dflt = 0;
}

/* --------------------------------------------------- the SIE and bus --- */
static uint8_t regs[8][32], common[16], index_reg, rsp[512];
static uint32_t rsp_len, rsp_pos, ep_cnt[5];
static void *ep_radr[5];
static void *ep_tadr[5];
/* the device's cache RAM, modelled: aligned, but out of the USB DMA's reach (uh_dma_ok); EP1 must never be given it */
static uint8_t cram[1024] __attribute__((aligned(4)));
static uint32_t cram_dma;
#define IN_CRAM(p) ((uintptr_t)(p) >= (uintptr_t)cram && (uintptr_t)(p) < (uintptr_t)cram + sizeof cram)
#define UH_DMA_RAM(a) (!IN_CRAM(a))
static uint32_t USB_CON0, line_state;
static uint8_t bus_dead;                /* nothing answers (cable pulled) */
static uint8_t ep0_timeout;             /* SETUP stays busy until the driver's deadline */
static uint32_t slow_until;              /* nothing answers before this many root resets (a device slow after a reset) */
static uint32_t addr_until;              /* SET_ADDRESS unanswered before this many root resets (an OXI ONE) */
static uint32_t frames_after;            /* no frames go out until root resets pass this (the FM-1's first reset) */
static uint32_t slow_port, slow_port_until;   /* the device on hub port slow_port answers nothing before this many port resets */
static uint8_t devctl_ls;               /* the device is low speed */
static uint32_t ctl_requests, setup_requests, rx_toggle_clears;
static uint32_t tx_toggle_clears, off_count;
static uint32_t root_resets, host_attaches, port_resets[8];
static uint32_t wire[512], wire_n;
static dev_t_ *pend_dev;
static uint8_t pend_addr;
static uint8_t rx_q[8][64];
static uint8_t rx_n[8];
static uint32_t rx_head, rx_tail;
static uint8_t syn_q[8][64], syn_n[8];  /* the synth's IN packets (two devices) */
static uint32_t syn_head, syn_tail;
static uint8_t check_faddr;             /* two devices: FADDR never changes with a transaction outstanding */
static uint8_t tx_faddr[3];             /* the address an OUT went to (EP1, EP2) */
static uint32_t nak_timeouts;           /* the model's bulk NAK limits reached */
static uint32_t iso_pkts, iso_ramp;     /* the synth's isochronous IN packets on EP4: 48 frames each, a ramp */
static uint32_t iso_out_pkts, iso_out_bad, iso_out_frames;   /* the synth's isochronous OUT packets (EP4 TX), wrong ones */
static int32_t iso_out_last;            /* the last frame's L sample (16 bit) as it came */
static uint32_t iso_out_steps, iso_out_back;   /* frames with L moving up, frames with L going down (the ramp's wrap) */

static dev_t_ *by_addr(uint8_t a)
{
    int i;
    if (a == 0)
        return dflt;
    for (i = 0; i < NDEV; i++)
        if (dev[i].present && dev[i].addr == a && !dev[i].in_default)
            return &dev[i];
    return 0;
}

static void bus_reset(void)
{
    int i;
    root_resets++;
    for (i = 0; i < NDEV; i++) {
        dev[i].addr = 0;
        dev[i].cfg = 0;
        memset(dev[i].port_pow, 0, sizeof dev[i].port_pow);
        memset(dev[i].port_en, 0, sizeof dev[i].port_en);
        memset(dev[i].port_chg, 0, sizeof dev[i].port_chg);
    }
    dflt = root >= 0 ? &dev[root] : 0;
}

static int hub_port_dev(dev_t_ *h, uint32_t port)
{
    return port >= 1 && port <= h->ports ? (int)h->port_dev[port] - 1 : -1;
}

#if FELUCCA_USB_HOST_MSC
/* ------------------------------------------------ the stick's transport --- */
/* Bulk-only transport over a disk of BOT_BLOCKS blocks: a CBW arrives on bulk OUT; READ(10), READ CAPACITY(10) and
 * INQUIRY answer on bulk IN, WRITE(10) takes its blocks on bulk OUT, TEST UNIT READY has no data; each ends with a CSW.
 * An unknown command with data in stalls bulk IN (the host clears the halt, then reads a failed CSW). bot_delay: IN
 * requests NAKed before the data comes (a stick fetching from its flash). bot_stall_in: the next IN stalls. */
#define BOT_BLOCKS 64u
static uint8_t bot_img[BOT_BLOCKS * 512u];
static uint8_t bot_data[512 * 4];                       /* a command's IN data (READ(10) reads from bot_img instead) */
static const uint8_t *bot_src;
static uint8_t *bot_dst;                                /* WRITE(10): where its OUT data goes */
static uint32_t bot_len, bot_pos, bot_out_left, bot_tag, bot_status, bot_residue;
static uint8_t bot_phase;                               /* 0 waiting for a CBW, 1 IN data, 2 OUT data, 3 the CSW */
static uint8_t bot_csw[13];
static uint32_t bot_cmds, bot_resets, bot_clears, bot_delay, bot_delay_set, bot_in_pkts;
static uint8_t bot_stall_in, bot_halted_in, bot_halted_out, bot_bad_tag;

static int bot_live(void) { return by_addr(common[0]) == &dev[STICK] && dev[STICK].cfg == 1; }
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

static void bot_csw_make(void)
{
    uint32_t t = bot_bad_tag ? bot_tag + 1u : bot_tag;
    bot_bad_tag = 0;
    memcpy(bot_csw, "USBS", 4);
    bot_csw[4] = (uint8_t)t, bot_csw[5] = (uint8_t)(t >> 8), bot_csw[6] = (uint8_t)(t >> 16), bot_csw[7] = (uint8_t)(t >> 24);
    bot_csw[8] = (uint8_t)bot_residue, bot_csw[9] = (uint8_t)(bot_residue >> 8);
    bot_csw[10] = bot_csw[11] = 0;
    bot_csw[12] = (uint8_t)bot_status;
    bot_phase = 3;
    bot_src = bot_csw;
    bot_len = 13;
    bot_pos = 0;
}

static void bot_cbw(const uint8_t *b, uint32_t n)
{
    uint32_t want, lba, k;
    const uint8_t *cb = b + 15;
    assert(n == 31 && !memcmp(b, "USBC", 4));
    bot_cmds++;
    bot_tag = (uint32_t)b[4] | (uint32_t)b[5] << 8 | (uint32_t)b[6] << 16 | (uint32_t)b[7] << 24;
    want = (uint32_t)b[8] | (uint32_t)b[9] << 8 | (uint32_t)b[10] << 16 | (uint32_t)b[11] << 24;
    bot_status = bot_residue = 0;
    bot_pos = 0;
    bot_delay = bot_delay_set;
    switch (cb[0]) {
    case 0x28:                                          /* READ(10) */
    case 0x2A:                                          /* WRITE(10) */
        lba = be32(cb + 2);
        k = (uint32_t)cb[7] << 8 | cb[8];
        assert(want == k * 512u && (cb[0] == 0x28) == !!(b[12] & 0x80u));
        if (lba + k > BOT_BLOCKS) {
            bot_status = 1;
            bot_residue = want;
            if (cb[0] == 0x28) {                        /* none of the data: bulk IN halted, then a failed CSW */
                bot_halted_in = 1;
                bot_csw_make();
                return;
            }
        }
        if (cb[0] == 0x28) {
            bot_src = bot_img + lba * 512u;
            bot_len = want;
            bot_phase = want ? 1 : 3;
        } else {
            bot_dst = bot_status ? 0 : bot_img + lba * 512u;
            bot_out_left = want;
            bot_phase = 2;
        }
        if (!want)
            bot_csw_make();
        return;
    case 0x25:                                          /* READ CAPACITY(10) */
        memset(bot_data, 0, 8);
        bot_data[3] = BOT_BLOCKS - 1u;
        bot_data[6] = 2;                                /* 512-byte blocks */
        bot_src = bot_data;
        bot_len = want < 8u ? want : 8u;
        bot_residue = want - bot_len;
        bot_phase = 1;
        return;
    case 0x12:                                          /* INQUIRY */
        memset(bot_data, 0, 36);
        bot_data[4] = 31;
        memcpy(bot_data + 8, "TEST    STICK           1.00", 28);
        bot_src = bot_data;
        bot_len = want < 36u ? want : 36u;
        bot_residue = want - bot_len;
        bot_phase = 1;
        return;
    case 0x00:                                          /* TEST UNIT READY */
        bot_csw_make();
        return;
    }
    bot_status = 1;                                     /* not a command this stick knows */
    bot_residue = want;
    if (want && (b[12] & 0x80u))
        bot_halted_in = 1;                              /* the data the host wants: none, the endpoint halted */
    bot_csw_make();
}

static void bot_out(const uint8_t *b, uint32_t n)       /* a bulk OUT packet, ACKed */
{
    if (bot_phase == 2) {
        assert(n <= bot_out_left);
        if (bot_dst)
            memcpy(bot_dst, b, n), bot_dst += n;
        bot_out_left -= n;
        if (!bot_out_left)
            bot_csw_make();
        return;
    }
    bot_cbw(b, n);
}

static void bot_in(void)                                /* an IN request pending on EP1: the next packet, if any */
{
    uint32_t n;
    if (regs[1][20] & 1u || !(regs[1][20] & 0x20u))
        return;
    if (bus_dead) {
        regs[1][20] = 0x04;
        return;
    }
    if (bot_halted_in || bot_stall_in) {
        bot_stall_in = 0;
        bot_halted_in = 1;
        regs[1][20] = 0x40;                             /* RxStall */
        return;
    }
    if (bot_phase != 1 && bot_phase != 3)
        return;                                         /* nothing owed: NAK */
    if (bot_delay) {
        bot_delay--;
        return;
    }
    n = bot_len - bot_pos > 64u ? 64u : bot_len - bot_pos;
    assert(ep_radr[1]);
    memcpy(ep_radr[1], bot_src + bot_pos, n);
    if (n == 64u)
        memset((uint8_t *)ep_radr[1] + n, 0xDB, 4);     /* (the controller's DMA writes 4 bytes past a full packet) */
    bot_pos += n;
    bot_in_pkts++;
    regs[1][22] = (uint8_t)n;
    regs[1][23] = 0;
    regs[1][20] = 1;
    if (bot_pos >= bot_len) {
        if (bot_phase == 1)
            bot_csw_make();
        else
            bot_phase = 0;
    }
}

static void bot_reset_req(void) { bot_resets++; bot_phase = 0; }
static void bot_clear(uint16_t ep)
{
    bot_clears++;
    if (ep & 0x80u)
        bot_halted_in = 0;
    else
        bot_halted_out = 0;
}
#endif

/* a SETUP packet to `d`: fill rsp, return 1 if answered, 0 if stalled */
/* 0: d is the slow device behind its hub port and that port has not been reset often enough yet */
static int answer_slow_port(const dev_t_ *d)
{
    return !slow_port || dev[HUB].port_dev[slow_port] != (uint8_t)(d - dev + 1) || port_resets[slow_port] >= slow_port_until;
}

static int answer(dev_t_ *d, const uint8_t *s)
{
    uint8_t rt = s[0], rq = s[1];
    uint16_t val = (uint16_t)(s[2] | s[3] << 8), idx = (uint16_t)(s[4] | s[5] << 8), len = (uint16_t)(s[6] | s[7] << 8);
    uint32_t n = 0;
    rsp_len = rsp_pos = 0;
    ctl_requests++;
    if (rt == 0x80 && rq == 6 && (val >> 8) == 1) {
        d->seen_probe++;
        uint8_t dd[18] = {18, 1, 0x00, 0x02, d->cls, 0, 0, d->mps0, 0x09, 0x12, 1, 0, 0, 1, 1, 2, 0, 1};
        memcpy(rsp, dd, 18);
        n = 18;
    } else if (rt == 0x80 && rq == 6 && (val >> 8) == 2) {
        memcpy(rsp, d->cfgd, d->cfglen);
        n = d->cfglen;
    } else if (rt == 0x80 && rq == 6 && (val >> 8) == 3 && str_on) {   /* strings: languages, then iProduct (2) */
        uint32_t i;
        if ((val & 0xFFu) == 0) {
            static const uint8_t langs[4] = {4, 3, 0x09, 0x04};
            memcpy(rsp, langs, 4);
            n = 4;
        } else if ((val & 0xFFu) == 2 && idx == 0x0409 && (d == &dev[KBD] || d == &dev[SYN])) {
            const char *str = d == &dev[SYN] ? "Test Synth" : str_product;
            for (i = 0; str[i]; i++) {
                rsp[2 + 2 * i] = (uint8_t)str[i];
                rsp[3 + 2 * i] = str[i] == '\x01' ? 0x20 : 0;   /* (\x01: a non-ASCII character, U+2001) */
            }
            rsp[0] = (uint8_t)(2 + 2 * i);
            rsp[1] = 3;
            n = rsp[0];
            str_reads++;
        } else {
            return 0;
        }
#if FELUCCA_USB_HOST_MSC
    } else if (rt == 0x21 && rq == 0xFF && d == &dev[STICK]) {   /* BULK-ONLY MASS STORAGE RESET */
        bot_reset_req();
    } else if (rt == 0x02 && rq == 1 && val == 0 && d == &dev[STICK]) {   /* CLEAR_FEATURE(ENDPOINT_HALT) */
        bot_clear(idx);
#endif
    } else if (rt == 0xA0 && rq == 6 && val == 0x2900 && d->ports) {
        uint8_t hd[9] = {9, 0x29, d->ports, 0, 0, 10, 0, 0, 0xFF};
        memcpy(rsp, hd, 9);
        n = 9;
    } else if (rt == 0x00 && rq == 5) {
        pend_dev = d;                                   /* takes effect after the status stage */
        pend_addr = (uint8_t)val;
    } else if (rt == 0x00 && rq == 9) {
        d->cfg = (uint8_t)val;
        d->seen_set_cfg++;
    } else if (rt == 0x01 && rq == 11) {
        if (d == &dev[SYN] && idx == 1u)
            d->out_alt = (uint8_t)val;
        else
            d->alt = (uint8_t)val;
        d->seen_set_if++;
    } else if (rt == 0x23 && rq == 3 && d->ports) {
        int c = hub_port_dev(d, idx);
        if (val == 8) {
            if (!d->port_pow[idx] && c >= 0)
                d->port_chg[idx] |= 1u;                 /* powered with a device on it: C_PORT_CONNECTION */
            d->port_pow[idx] = 1;
        }
        if (val == 4 && d->port_pow[idx]) {
            port_resets[idx]++;
            d->port_en[idx] = 1;
            d->port_chg[idx] |= 0x10;
            if (c >= 0) {
                dev[c].addr = 0;
                dev[c].in_default = 1;
                dflt = &dev[c];
            }
        }
    } else if (rt == 0x23 && rq == 1 && d->ports) {
        if (val == 16)
            d->port_chg[idx] &= (uint8_t)~1u;
        if (val == 20)
            d->port_chg[idx] &= (uint8_t)~0x10u;
    } else if (rt == 0xA3 && rq == 0 && d->ports) {
        int c = hub_port_dev(d, idx);
        uint32_t st = (c >= 0 && d->port_pow[idx] ? 1u : 0u) | (d->port_en[idx] ? 2u : 0u) | 0x100u;
        rsp[0] = (uint8_t)st;
        rsp[1] = (uint8_t)(st >> 8);
        rsp[2] = d->port_chg[idx];
        rsp[3] = 0;
        n = 4;
    } else {
        return 0;
    }
    rsp_len = n < len ? n : len;
    return 1;
}

static void deliver_rx_ep(uint32_t ep)   /* an IN request is pending on EP1 / EP2 and the addressed device has something */
{
    dev_t_ *d;
    uint8_t (*q)[64], *qn;
    uint32_t *head, *tail;
    if (regs[ep][20] & 1u || !(regs[ep][20] & 0x20u))
        return;
    if (bus_dead) {
        regs[ep][20] = 0x04;
        return;
    }
    d = by_addr(common[0]);
#if FELUCCA_USB_HOST_MSC
    if (ep == 1 && bot_live()) {
        bot_in();
        return;
    }
#endif
    if (d == &dev[KBD]) {
        q = rx_q; qn = rx_n; head = &rx_head; tail = &rx_tail;
    } else if (d == &dev[SYN]) {
        q = syn_q; qn = syn_n; head = &syn_head; tail = &syn_tail;
    } else {
        return;
    }
    if (*head == *tail) {
        if ((regs[ep][26] >> 4) == 2u && regs[ep][27]) {   /* bulk with a NAK limit: the request ends (ReqPkt stays) */
            regs[ep][20] = 0x28;
            nak_timeouts++;
        }
        return;
    }
    assert(ep_radr[ep]);                                /* the host code gave the endpoint its buffer */
    memcpy(ep_radr[ep], q[*tail % 8], qn[*tail % 8]);
    regs[ep][22] = qn[*tail % 8];
    regs[ep][23] = 0;
    (*tail)++;
    regs[ep][20] = 1;
}
static void deliver_rx(void) { deliver_rx_ep(1); }

static int csr0_rx_kept;                                /* EP0 as the device's: writing 0 clears SentStall only */
static void mock_write(uint32_t r, uint32_t v)
{
    if (r == 14) {
        index_reg = (uint8_t)v;
    } else if (csr0_rx_kept && index_reg == 0 && r == 17 && !v) {
        regs[0][17] &= 1u;                              /* the device's SentStall cleared: RxPktRdy stays */
    } else if (r == 1 && (v & 8u)) {                    /* POWER: bus reset */
        bus_reset();
        common[r] = (uint8_t)v;
    } else if (r < 16) {
        if (r == 0 && check_faddr && v != common[0]) {   /* nothing outstanding on either MIDI endpoint */
            uint32_t k;
            for (k = 1; k <= 2u; k++)
                assert(!(regs[k][17] & 1u) && ((regs[k][20] & 0x21u) != 0x20u));
            assert((regs[4][20] & 0x21u) != 0x20u);    /* nor the audio's IN on EP4 */
        }
        common[r] = (uint8_t)v;
    } else if (index_reg == 0 && r == 17 && ep_radr[0]) { /* EP0 CSR, host (the host code gave EP0 its buffer) */
        dev_t_ *d = by_addr(common[0]);
        if (v == 0x0A) {
            setup_requests++;
            uint8_t s[8];
            memcpy(s, ep_radr[0], 8);
            if (ep0_timeout)
                regs[0][17] = 2;
            else if (bus_dead || !d || root_resets < slow_until || (s[1] == 5u && root_resets < addr_until) ||
                     !answer_slow_port(d) || !answer(d, s))
                regs[0][17] = 0x10;                     /* no answer */
            else
                regs[0][17] = 0;
        } else if (v == 0x20) {
            uint32_t mps = d && d->mps0 ? d->mps0 : 8u, n = rsp_len - rsp_pos;
            if (n > mps)
                n = mps;
            memcpy(ep_radr[0], rsp + rsp_pos, n);
            rsp_pos += n;
            regs[0][22] = (uint8_t)n;
            regs[0][17] = 1;
        } else if (v == 0x60) {
            regs[0][22] = 0;
            regs[0][17] = bus_dead || !d ? 0x10 : 1;
            if (pend_dev) {
                pend_dev->addr = pend_addr;
                pend_dev->in_default = 0;
                if (pend_dev == dflt)
                    dflt = 0;
                pend_dev = 0;
            }
        } else if (v == 0x42) {
            regs[0][17] = bus_dead || !d ? 0x10 : 0;
        } else {
            regs[0][17] = (uint8_t)v;
        }
    } else if ((index_reg == 1 || index_reg == 2) && r == 17) {
        if (v & 0x40u) tx_toggle_clears++;
        if (v & 1u) tx_faddr[index_reg] = common[0];
#if FELUCCA_USB_HOST_MSC
        if (index_reg == 1 && (v & 1u) && bot_live()) {   /* a bulk OUT packet to the stick: taken at once */
            if (bus_dead) {
                regs[1][17] = 3u;                       /* nobody ACKs it */
                return;
            }
            if (bot_halted_out) {
                regs[1][17] = 0x20u;                    /* RxStall */
                return;
            }
            bot_out(ep_tadr[1], ep_cnt[1]);
            regs[1][17] = 0;
            return;
        }
#endif
        regs[index_reg][17] = v & 1u ? 3u : 0u;       /* TXPKTRDY/FIFONotEmpty until an explicit ACK */
    } else if (index_reg == 4 && r == 17) {             /* EP4 TX: the synth's playback, if it streams */
        if (v & 1u) {
            dev_t_ *d = by_addr(common[0]);
            const uint8_t *q = ep_tadr[4];
            const uint32_t n = ep_cnt[4];
            if (d == &dev[SYN] && d->out_alt == 1 && (regs[4][24] & 0x3Fu) == 0x13u && q && n % 8u == 0u && n &&
                n <= 392u) {
                for (uint32_t k = 0; k < n; k += 8u) {  /* 2 x 32 bit, the 16-bit sample in the top half */
                    const int32_t l = (int16_t)(q[k + 2] | q[k + 3] << 8), rr = (int16_t)(q[k + 6] | q[k + 7] << 8);
                    assert(q[k] == 0 && q[k + 1] == 0 && rr + l >= -1 && rr + l <= 0);   /* (R = -L: the shift
                                                         * rounds a negative step down, 1 off) */
                    if (l > iso_out_last) iso_out_steps++;
                    else if (l < iso_out_last) iso_out_back++;
                    iso_out_last = l;
                }
                iso_out_pkts++;
                iso_out_frames += n / 8u;
            } else {
                iso_out_bad++;
            }
        }
        regs[4][17] = 0;                                /* (sent in its frame; nothing kept) */
    } else if (index_reg == 4 && r == 20 && v == 0x20) {   /* EP4 ReqPkt: the synth's capture, if it streams */
        dev_t_ *d = by_addr(common[0]);
        if (d == &dev[SYN] && d->alt == 1 && (regs[4][26] & 0x3Fu) == 0x13u && ep_radr[4]) {
            uint8_t *o = ep_radr[4];
            for (uint32_t k = 0; k < 48u; k++, iso_ramp++) {
                uint32_t l = (iso_ramp & 0x3FFFu) << 16, rr = (uint32_t)-(int32_t)l;
                memcpy(o + 8u * k, &l, 4), memcpy(o + 8u * k + 4u, &rr, 4);
            }
            regs[4][22] = (uint8_t)384u, regs[4][23] = 384u >> 8;
            regs[4][20] = 1;
            iso_pkts++;
        } else {
            regs[4][20] = 0x08;                         /* (no answer to an isochronous IN: an error) */
        }
    } else if ((index_reg == 1 || index_reg == 2) && r == 20) {
        if (v == 0x20) {
            regs[index_reg][20] = 0x20;
            deliver_rx_ep(index_reg);
        } else if (v == 0x10) {
            regs[index_reg][20] &= (uint8_t)~1u;
        } else if (v == 0x80) {
            rx_toggle_clears++;                         /* ClrDataTog with nothing else */
            regs[index_reg][20] = 0;
        } else {
            regs[index_reg][20] = (uint8_t)v;
        }
    } else {
        regs[index_reg][r] = (uint8_t)v;
    }
}
static uint32_t model_ms(void);         /* the host code's clock (fm1_ms, declared with it below) */
static uint8_t last_read;
static void mock_rd(uint32_t r) { last_read = (uint8_t)r; }
static void deliver_rx(void);
static uint32_t mock_dt(void)
{
    uint32_t r = last_read;
#if FELUCCA_USB_HOST_MSC
    if (index_reg == 1 && r == 20 && bot_live())
        deliver_rx();                                   /* (the stick answers a request the host is still making) */
#endif
    if (r == 15)
        return devctl_ls ? 0x20u : 0x40u;
    if (r == 12 || r == 13) {                           /* FRAME1, FRAME2: a USB frame a ms of the model's clock, once
                                                         * frames go out */
        uint32_t f = root_resets > frames_after ? model_ms() : 0u;
        return r == 12 ? f & 0xFFu : (f >> 8) & 7u;
    }
    return r < 16 ? common[r] : regs[index_reg][r];
}
static void mock_enable(uint32_t eps) { (void)eps; }
static void mock_txbuf(uint32_t ep, void *p) { cram_dma += IN_CRAM(p); ep_tadr[ep] = p; }
static void mock_rxbuf(uint32_t ep, void *p) { cram_dma += IN_CRAM(p); ep_radr[ep] = p; }
static void mock_send(uint32_t ep, void *p, uint32_t n) { cram_dma += IN_CRAM(p); ep_tadr[ep] = p; ep_cnt[ep] = n; }
static void mock_ep0_send(void *p, uint32_t n) { mock_send(0, p, n); }
static void mock_ep0_buf(void *p) { ep_radr[0] = p; }
static void mock_nop(void) {}
static void mock_off(void) { off_count++; USB_CON0 = 0; }
static void mock_attach(void *p) { (void)p; }
static void mock_host_attach(void *p) { host_attaches++; ep_radr[0] = p; USB_CON0 = 0x25; }
static uint32_t mock_one(void) { return 1; }
static uint32_t mock_zero(void) { return 0; }
static uint32_t mock_line(void) { return line_state; }
static void fm1_delay_ms(uint32_t ms) { (void)ms; }

#define fm1_usb_ep_enable mock_enable
#define fm1_usb_ep_txbuf mock_txbuf
#define fm1_usb_ep_rxbuf mock_rxbuf
#define fm1_usb_ep_send mock_send
#define fm1_usb_ep0_send mock_ep0_send
#define fm1_usb_ep0_buf mock_ep0_buf
#define fm1_usb_ep4_rxbuf(p) mock_rxbuf(4, p)
#define fm1_usb_ep4_txbuf(p) mock_txbuf(4, p)
#define fm1_usb_ep4_send(p, n) mock_send(4, p, n)
#define fm1_usb_rx_sync mock_nop
#define fm1_usb_sie_on mock_one
#define fm1_usb_sie_done mock_one
#define fm1_usb_sie_wr_start mock_write
#define fm1_usb_sie_rd_start mock_rd
#define fm1_usb_sie_data mock_dt
#define fm1_usb_reset mock_nop
#define fm1_usb_off mock_off
#define fm1_usb_attach mock_attach
#define fm1_usb_host_attach mock_host_attach
#define fm1_usb_line mock_line
#define fm1_usb_sof_take mock_zero
static uint8_t isr_in_waits;            /* two devices: TIMER5 runs while the main loop waits (uh_hold) */
static void test_isr_tick(void);
#define fm1_wdt_feed() (fm1_ms++, isr_in_waits ? test_isr_tick() : (void)0)   /* the host code's waits run on this clock */
#define RING_PUBLISH() ((void)0)
#ifndef TEST_UAC
#define TEST_UAC 0
#endif
#ifndef TEST_HOST
#define TEST_HOST 1
#endif
#ifndef TEST_CDC
#define TEST_CDC 1
#endif
#ifndef TEST_48K
#define TEST_48K 0
#endif
#ifndef TEST_OUT
#define TEST_OUT TEST_UAC
#endif
#define FELUCCA_UAC TEST_UAC
#define FELUCCA_CDC TEST_CDC
#define FELUCCA_OTA 0
#define FELUCCA_USB_HOST TEST_HOST
#define FELUCCA_UAC_48K TEST_48K
static uint64_t pace_t, pace_tick_num = 1u, pace_tick_den = 2500u;   /* test_uac_pace's time and crystal */
static uint32_t pace_clock(void) { return (uint32_t)(pace_t * pace_tick_num / pace_tick_den); }
#define FELUCCA_UAC_CLOCK() pace_clock()
#define FELUCCA_UAC_OUT TEST_OUT
#define HALF_FRAMES 128u
static volatile uint32_t render_peak;
static volatile uint8_t render_busy;
static uint8_t sx_seen[8];                              /* FELUCCA_SYSEX_BYTE: the bytes the hook saw */
static uint32_t sx_seen_n;
#define FELUCCA_SYSEX_BYTE(b) (sx_seen_n < sizeof sx_seen ? (void)(sx_seen[sx_seen_n++] = (b)) : (void)0)
#ifdef TEST_SERIAL
const char *test_serial_fn(void) { return "0123456789ABCDEF"; }   /* FELUCCA_USB_SERIAL_FN: this device's serial number */
#define FELUCCA_USB_SERIAL_FN test_serial_fn
#endif
static uint32_t irq_save(void) { return 0; }           /* (the firmware's fm1_flash_access.h: nothing to hold off here) */
static void irq_restore(uint32_t f) { (void)f; }
#include "../chip/usb.c"
static uint32_t model_ms(void) { return fm1_ms; }

/* ------------------------------------------- the device's descriptors --- */
/* The configuration descriptor read as a host reads it: the interfaces in order, the audio control header's
 * collection, the endpoints, the IADs; then SET_INTERFACE through ep0_service, as the host sends it. Built in every
 * option set (run_usb_host_tests.sh); TEST_GOLDEN_PLAIN / TEST_GOLDEN_CDC hold the CRC-32 of the device +
 * configuration descriptors as the bsp built them before FELUCCA_UAC_MIDI_LAST, for the option sets that existed. */
#ifndef FELUCCA_UAC_MIDI_LAST
#define FELUCCA_UAC_MIDI_LAST 0
#endif
#ifndef FELUCCA_UAC_IAD
#define FELUCCA_UAC_IAD 0
#endif
typedef struct {
    uint8_t num, cls, sub, alts, nep[2], ep[2][2];
} t_if;
enum { T_AC, T_AS, T_ASO, T_MIDI, T_COMM, T_DATA };
static uint32_t t_crc32(uint32_t c, const uint8_t *p, uint32_t n)
{
    c = ~c;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++)
            c = c >> 1 ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}
static uint8_t t_role(const t_if *f)
{
    if (f->cls == 1)
        return f->sub == 1 ? T_AC : f->sub == 3 ? T_MIDI : f->ep[1][0] == 0x84 ? T_AS : T_ASO;
    return f->cls == 2 ? T_COMM : T_DATA;
}
static const char *T_NAME[] = {"AC", "AS in", "AS out", "MIDI", "CDC comm", "CDC data"};

static void t_setup(uint8_t rt, uint8_t rq, uint16_t val, uint16_t idx, uint16_t len)
{
    const uint8_t s[8] = {rt, rq, (uint8_t)val, (uint8_t)(val >> 8), (uint8_t)idx, (uint8_t)(idx >> 8),
                          (uint8_t)len, (uint8_t)(len >> 8)};
    memcpy(ep0buf, s, 8);
    usb.e0_tx = 0;
    sie_wr(S_INDEX, 0);
    regs[0][17] = 0x01;                                 /* RxPktRdy: a SETUP waits */
    ep0_service();
}
static int t_acked(void) { return regs[0][17] == 0x48; }

/* one presentation: the device + configuration descriptors as get_desc gives them; returns their CRC-32 */
static uint32_t check_descriptors(int cdc_on, int verbose)
{
    const uint8_t *dv, *c;
    uint16_t dl, cl;
    t_if f[8];
    uint8_t nf = 0, coll[4] = {0}, ncoll = 0, iad[3][2], niad = 0, iad_at[3], ac_cs = 0, i;
    uint16_t ac_total = 0, ac_sum = 0;
    int in_ac = 0;
#if FELUCCA_CDC
    usb_cdc_on = (uint8_t)cdc_on;
#endif
    assert(get_desc(0x0100, &dv, &dl) && dl == 18 && dv[0] == 18 && dv[1] == 1);
#ifdef TEST_SERIAL
    {   /* the serial number: string USB_STR_SERIAL (0x30 on our line, clear of the audio's names), the function's, whole */
        const uint8_t *sd;
        uint16_t sl;
        assert(dv[16] == USB_STR_SERIAL);
        assert(get_desc(0x0300 | USB_STR_SERIAL, &sd, &sl) && sd[1] == 3 && sl == sd[0] && sl == 2u + 2u * 16u);
        for (uint32_t j = 0; j < 16u; j++)
            assert(sd[2 + 2 * j] == (uint8_t)"0123456789ABCDEF"[j] && sd[3 + 2 * j] == 0);
    }
#else
    assert(dv[16] == 0);                                /* no serial number */
#endif
    assert(get_desc(0x0200, &c, &cl) && c[1] == 2);
    assert((c[2] | c[3] << 8) == cl);                   /* wTotalLength: the whole descriptor */
    memset(f, 0, sizeof f);
    for (uint32_t p = c[0]; p < cl; p += c[p]) {
        const uint8_t *d = c + p;
        assert(d[0] >= 2 && p + d[0] <= cl);
        if (d[1] == 4) {                                /* interface */
            in_ac = d[5] == 1 && d[6] == 1;
            if (d[3] == 0) {
                assert(nf < 8 && d[2] == nf);           /* numbered 0.. in the order they come */
                f[nf].num = d[2];
                f[nf].cls = d[5];
                f[nf].sub = d[6];
                nf++;
            } else
                assert(nf && d[2] == f[nf - 1].num && d[3] == f[nf - 1].alts + 1u);
            f[nf - 1].alts = d[3];
        } else if (d[1] == 5) {                         /* endpoint, of the interface setting before it */
            t_if *g = &f[nf - 1];
            uint8_t a = g->alts > 1 ? 1 : g->alts;
            assert(g->nep[a] < 2);
            g->ep[a][g->nep[a]++] = d[2];
        } else if (d[1] == 0x0B) {                      /* IAD: before the first interface it groups */
            assert(niad < 3 && d[0] == 8 && d[2] == nf);
            iad[niad][0] = d[2];
            iad[niad][1] = d[3];
            iad_at[niad++] = d[4];
        } else if (d[1] == 0x24 && in_ac) {             /* class-specific audio control */
            if (d[2] == 1) {
                ac_total = (uint16_t)(d[5] | d[6] << 8);
                ncoll = d[7];
                assert(d[0] == 8 + ncoll && ncoll <= 4);
                memcpy(coll, d + 8, ncoll);
            }
            ac_sum = (uint16_t)(ac_sum + d[0]);
            ac_cs++;
        }
    }
    assert(c[4] == nf && ac_cs && ac_total == ac_sum);

    /* what it should be, written out independently of the descriptor macros */
    const int has_uac = FELUCCA_UAC, out = FELUCCA_UAC_OUT, ml = FELUCCA_UAC_MIDI_LAST, nas = has_uac + out;
    const int as_first = FELUCCA_UAC_AS_FIRST && !ml;
    const int cdc_first = cdc_on && FELUCCA_USB_LAYOUT == 1;
    uint8_t want[8], nw = 0, aud;
    if (cdc_first) {
        want[nw++] = T_COMM;
        want[nw++] = T_DATA;
    }
    aud = nw;
    want[nw++] = T_AC;
    if (!ml)
        want[nw++] = T_MIDI;
    for (i = 0; i < nas; i++)
        want[nw++] = (uint8_t)(i ? T_ASO : T_AS);
    if (ml)
        want[nw++] = T_MIDI;
    if (cdc_on && !cdc_first) {
        want[nw++] = T_COMM;
        want[nw++] = T_DATA;
    }
    assert(nf == nw);
    for (i = 0; i < nf; i++)
        assert(t_role(&f[i]) == want[i]);
    if (verbose) {
        printf("  %s: interfaces", cdc_on ? "with the console" : "plain");
        for (i = 0; i < nf; i++)
            printf(" %u %s%s", f[i].num, T_NAME[t_role(&f[i])], i + 1 < nf ? "," : "");
        printf("; AC collection");
        for (i = 0; i < ncoll; i++)
            printf(" %u", coll[i]);
        printf("; %u bytes, bcdDevice %02X.%02X\n", cl, dv[13], dv[12]);
    }
    /* the collection: the audio function's streaming interfaces and MIDI, in the order the option asks */
    {
        uint8_t wc[4], nwc = 0, midi = 0, as0 = 0;
        for (i = 0; i < nf; i++) {
            if (want[i] == T_MIDI)
                midi = i;
            if (want[i] == T_AS && !as0)
                as0 = i;
        }
        if (!has_uac)
            wc[nwc++] = midi;
        else if (ml == 2)
            for (i = 0; i < nas; i++)
                wc[nwc++] = (uint8_t)(as0 + i);
        else if (ml || as_first) {
            for (i = 0; i < nas; i++)
                wc[nwc++] = (uint8_t)(as0 + i);
            wc[nwc++] = midi;
        } else {
            wc[nwc++] = midi;
            for (i = 0; i < nas; i++)
                wc[nwc++] = (uint8_t)(as0 + i);
        }
        assert(ncoll == nwc && !memcmp(coll, wc, nwc));
        assert(ac_total == (has_uac ? (out ? 53 : 31) - (ml == 2) : 9));
    }
    /* the endpoints never move */
    for (i = 0; i < nf; i++) {
        const t_if *g = &f[i];
        switch (want[i]) {
        case T_AC: assert(g->alts == 0 && g->nep[0] == 0); break;
        case T_MIDI: assert(g->alts == 0 && g->nep[0] == 2 && g->ep[0][0] == 0x01 && g->ep[0][1] == 0x81); break;
        case T_AS: assert(g->alts == 1 && !g->nep[0] && g->nep[1] == 1 && g->ep[1][0] == 0x84); break;
        case T_ASO: assert(g->alts == 1 && !g->nep[0] && g->nep[1] == 1 && g->ep[1][0] == 0x04); break;
        case T_COMM: assert(g->nep[0] == 1 && g->ep[0][0] == 0x82); break;
        case T_DATA: assert(g->nep[0] == 2 && g->ep[0][0] == 0x03 && g->ep[0][1] == 0x83); break;
        }
    }
    /* IADs: with the console, one per function; plain, the audio function's only with FELUCCA_UAC_IAD */
    {
        uint8_t fn = (uint8_t)(1 + nas + (ml != 2)), k = 0;
        int plain_iad = FELUCCA_UAC_IAD && has_uac;
        if (cdc_on) {
            assert(niad == 2);
            if (cdc_first)
                assert(iad[0][0] == 0 && iad[0][1] == 2 && iad_at[0] == 2), k = 1;
            assert(iad[k][0] == aud && iad[k][1] == fn && iad_at[k] == 1);
            if (!cdc_first)
                assert(iad[1][0] == nf - 2 && iad[1][1] == 2 && iad_at[1] == 2);
            assert(dv[2] == 0x00 && dv[3] == 0x02);
        } else {
            assert(niad == (plain_iad ? 1 : 0));
            if (plain_iad)
                assert(iad[0][0] == 0 && iad[0][1] == fn && iad_at[0] == 1);
            if (plain_iad)
                assert(dv[4] == 0xEF && dv[5] == 2 && dv[6] == 1 && dv[2] == 0x00 && dv[3] == 0x02);
            else
                assert(dv[4] == 0 && dv[5] == 0 && dv[6] == 0 && dv[2] == 0x10 && dv[3] == 0x01);
        }
    }
    /* bcdDevice: each option set its own, so a host never reuses what it cached for another */
    {
        uint32_t lo = 0x10u * (uint32_t)(has_uac + FELUCCA_UAC_48K) + 0x20u * (uint32_t)(FELUCCA_UAC_CH > 2) + 0x40u * (uint32_t)out + 0x08u * (uint32_t)as_first
                      + 0x80u * (uint32_t)(ml == 1) + (cdc_on ? 0x01u + 2u * FELUCCA_USB_LAYOUT : 0u);
        uint32_t hi = 3u + (uint32_t)(ml == 2) + 2u * (uint32_t)(FELUCCA_UAC_IAD && has_uac);
        assert(dv[12] == lo && dv[13] == hi);
    }
    /* SET_INTERFACE: the stream starts and stops on its own interface only */
    usb.config = 1;
    for (i = 0; i < nf; i++) {
        uint8_t n = f[i].num;
        if (want[i] == T_AS || want[i] == T_ASO) {
#if FELUCCA_UAC
            volatile uint8_t *alt = &uac.alt;
#if FELUCCA_UAC_OUT
            if (want[i] == T_ASO)
                alt = &uo.alt;
#endif
            t_setup(0x01, 0x0B, 1, n, 0);
            assert(t_acked() && *alt == 1);
            t_setup(0x81, 0x0A, 0, n, 1);
            assert(ep_cnt[0] == 1 && ep0buf[0] == 1);
            for (uint8_t j = 0; j < nf; j++)            /* alt 1 elsewhere: the other stream's, or stalled */
                if (j != i) {
                    int stream = want[j] == T_AS || want[j] == T_ASO;
                    t_setup(0x01, 0x0B, 1, f[j].num, 0);
                    assert(t_acked() == stream && *alt == 1);
                    t_setup(0x01, 0x0B, 0, f[j].num, 0);
                    assert(t_acked() && *alt == 1);
                }
            t_setup(0x01, 0x0B, 0, n, 0);
            assert(t_acked() && *alt == 0);
#endif
        } else {
            t_setup(0x01, 0x0B, 1, n, 0);
            assert(!t_acked());
            t_setup(0x01, 0x0B, 0, n, 0);
            assert(t_acked());
            t_setup(0x81, 0x0A, 0, n, 1);
            assert(ep_cnt[0] == 1 && ep0buf[0] == 0);
        }
    }
    usb.config = 0;
    return t_crc32(t_crc32(0, dv, 18), c, cl);
}

static void test_descriptors(void)
{
    uint32_t plain, cdc = 0;
    int verbose = getenv("USB_DESC_DUMP") != 0;
    usb_start();
    plain = check_descriptors(0, verbose);
#if FELUCCA_CDC
    cdc = check_descriptors(1, verbose);
    usb_cdc_on = FELUCCA_CDC_DEFAULT != 0;
#endif
    if (getenv("USB_DESC_CRC"))
        printf("crc plain %08X cdc %08X\n", plain, cdc);
#ifdef TEST_GOLDEN_PLAIN
    assert(plain == (uint32_t)TEST_GOLDEN_PLAIN);
#endif
#ifdef TEST_GOLDEN_CDC
    assert(cdc == (uint32_t)TEST_GOLDEN_CDC);
#endif
    usb_detach();
    puts("USB device: descriptors as a host reads them, SET_INTERFACE on the streams: OK");
}

#if FELUCCA_USB_HOST
/* ---------------------------------------------------------- the tests --- */
static void connect(int which)
{
    devices_init();
    root = which;
    bus_dead = devctl_ls = ep0_timeout = 0;
    slow_until = addr_until = frames_after = 0;
    memset(common, 0, sizeof common);
    memset(regs, 0, sizeof regs);
    dflt = 0;
    rx_head = rx_tail = 0;
    syn_head = syn_tail = 0;
    check_faddr = isr_in_waits = 0;
    nak_timeouts = 0;
    mi_r = mi_w = 0;
    mo_r = mo_w = 0;
    wire_n = 0;
    root_resets = host_attaches = 0;
    memset(port_resets, 0, sizeof port_resets);
    midi_in_overflow = 0;
    if (which == HUB) {
        dev[HUB].port_dev[1] = UNSUP + 1;               /* port 1: a device the host does not run, port 3: the keyboard */
        dev[HUB].port_dev[3] = KBD + 1;
    }
    line_state = 2;
    uh_d[0].pkts = uh_d[0].events = 0;
}

static void host_on(void)
{
    usb_host_switch(1);
    usb_host_task(fm1_ms);
    assert(uh.on && uh.msg == UH_MSG_ON && !usb.up);
    uh.msg = 0;
}

static int enumerate(void)                              /* the main loop until run or give-up */
{
    int k;
    for (k = 0; k < 400 && !uh.run; k++) {
        fm1_ms += 20;
        usb_host_task(fm1_ms);
    }
    return uh.run;
}

static void push_packet(uint32_t pkt)
{
    uint8_t *q = rx_q[rx_head % 8];
    q[0] = (uint8_t)pkt;
    q[1] = (uint8_t)(pkt >> 8);
    q[2] = (uint8_t)(pkt >> 16);
    q[3] = (uint8_t)(pkt >> 24);
    rx_n[rx_head % 8] = 4;
    rx_head++;
}

static void poll_n(int n)
{
    while (n--) {
        usb_poll();
        deliver_rx();
    }
}

static void test_parse(void)
{
    uh_midi_t m;
    uint8_t cut[128];
    assert(uh_parse_midi(kbd_cfg, kbd_cfg_len, &m));
    assert(m.found && m.cfg == 1 && m.iface == 1 && m.alt == 0 && m.in_ep == 1 && m.in_type == 2 &&
           m.in_mps == 64 && m.out_ep == 2);
    assert(!uh_parse_midi(stick_cfg, 32, &m) && !m.found);
    assert(!uh_parse_midi(hub_cfg, 25, &m));
    memcpy(cut, kbd_cfg, kbd_cfg_len);
    assert(uh_parse_midi(cut, 76, &m) && m.out_ep && !m.in_ep); /* OUT remains usable when IN is truncated */
    assert(uh_parse_midi(cut, kbd_cfg_len, &m));
    cut[72] = 0;                                            /* a zero-length descriptor ends the walk safely */
    assert(uh_parse_midi(cut, kbd_cfg_len, &m) && m.out_ep && !m.in_ep);
    assert(uh_midi_ok(0x643C9009u) == 0x643C9009u);        /* note on ch0 */
    assert(uh_midi_ok(0x643C9019u) == 0x643C9009u);        /* cable 1 is dropped */
    assert(uh_midi_ok(0x0000F80Fu) == 0x0000F80Fu);        /* clock */
    assert(uh_midi_ok(0x0000F70Fu) == 0 && uh_midi_ok(0x4F7DF004u) == 0);   /* SysEx, other realtime */
    assert(uh_midi_ok(0x643C8009u) == 0);                  /* CIN does not match status */
    assert(uh_midi_ok(0x003CC00Cu) == 0x003CC00Cu);        /* program change */
    assert(uh_midi_ok(0x64BC9009u) == 0 && uh_midi_ok(0xE43C9009u) == 0);   /* data bytes with bit 7 */
    puts("USB host: descriptor walk and packet filter: OK");
}

static void test_keyboard(int via_hub)
{
    connect(via_hub ? HUB : KBD);
    host_on();
    assert(enumerate());
    assert(uh.run && uh.msg == UH_MSG_MIDI);
    uh.msg = 0;
    assert(dev[KBD].cfg == 1 && dev[KBD].addr == uh_d[0].dev && dev[KBD].addr != 0);
    if (via_hub) {
        assert(dev[HUB].cfg == 1 && dev[HUB].addr == 1);
        assert(dev[UNSUP].addr != 0 && dev[UNSUP].addr != dev[KBD].addr);   /* port 1's device: addressed, passed over */
        assert(dev[KBD].addr == 4);                    /* stable address per hub port */
    } else {
        assert(dev[KBD].addr == 1);
    }
    assert(common[0] == dev[KBD].addr);                 /* FADDR is the keyboard's for the endpoint */
    assert(regs[1][26] == (2 << 4 | 1));                /* RXTYPE: bulk, endpoint 1 */
    assert(regs[1][19] == 0xFF);

    /* events: note on, SysEx (dropped), clock, note on from cable 1 */
    push_packet(0x643C9009u);                           /* cin 9: 90 3C 64 */
    push_packet(0x4F7DF004u);                           /* SysEx start: dropped */
    push_packet(0x0000F80Fu);                           /* clock */
    push_packet(0x7F409119u);                           /* cable 1 note on ch1 */
    poll_n(8);
    assert(mi_w - mi_r == 3);
    assert(midi_in_q[mi_r % MQ] == 0x643C9009u && midi_in_source[mi_r % MQ] == 1);
    assert(midi_in_q[(mi_r + 1) % MQ] == 0x0000F80Fu);
    assert(midi_in_q[(mi_r + 2) % MQ] == 0x7F409109u);  /* the cable bits are gone */
    assert(uh_d[0].pkts == 4 && uh_d[0].events == 3);

    /* a full ring holds the packet back instead of overflowing */
    mi_r = mi_w = 0;
    mi_w = MQ - 10u;                                    /* fewer than EP1_ROOM free */
    mi_r = 0;
    push_packet(0x643C9009u);
    poll_n(4);
    assert(mi_w == MQ - 10u && !midi_in_overflow);
    mi_r = mi_w;                                        /* the main loop drained it */
    poll_n(2);
    assert(mi_w == mi_r + 1u);
    mi_r = mi_w;

    /* the cable goes: errors, then a fault the main loop recovers from */
    bus_dead = 1;
    line_state = 0;
    rx_toggle_clears = 0;
    poll_n(40);
    assert(!uh.run && uh.fault);
    assert(rx_toggle_clears == 0);                      /* errors never reset the data toggle */
    fm1_ms += 20;
    usb_host_task(fm1_ms);
    assert(!uh.fault && !uh.run && uh.msg == UH_MSG_LOST);
    uh.msg = 0;
    for (int k = 0; k < 100; k++) {                     /* nothing attached: nothing happens */
        fm1_ms += 20;
        usb_host_task(fm1_ms);
    }
    assert(!uh.run && uh.msg == 0);

    /* plugged in again */
    bus_dead = 0;
    bus_reset();
    line_state = 2;
    assert(enumerate() && uh.msg == UH_MSG_MIDI);
    uh.msg = 0;

    /* back to a device: the host leaves the port */
    usb_host_switch(0);
    usb_host_task(fm1_ms);
    assert(!uh.on && !uh.run && uh.msg == UH_MSG_OFF);
    uh.msg = 0;
    usb.up = 0;
    usb_retry(fm1_ms + 5000u);                          /* usb_start again as a device */
    assert(usb.up);
    usb.up = 0;
    printf("USB host: keyboard %s: enumeration, events, ring back-pressure, unplug, replug, back to device: OK\n",
           via_hub ? "behind a hub" : "direct");
}

#if FELUCCA_USB_HOST_RAW
static void test_raw(void)
{
    uint32_t p = 0;
    connect(KBD);
    host_on();
    assert(enumerate());
    uh.msg = 0;
    mi_r = mi_w = 0;
    assert(!usb_host_rx(&p));                           /* off by default: nothing waits */

    /* raw: every packet as it came (SysEx, cable 1), CIN 0 padding left out, none to the MIDI input ring */
    usb_host_raw(1);
    push_packet(0x4F7DF004u);                           /* SysEx start on cable 0 */
    push_packet(0x00000000u);                           /* CIN 0: padding */
    push_packet(0x7F409119u);                           /* a note on cable 1 */
    push_packet(0x643C9009u);                           /* a note on cable 0 */
    poll_n(8);
    assert(mi_w == mi_r);
    assert(usb_host_rx(&p) && p == 0x4F7DF004u);
    assert(usb_host_rx(&p) && p == 0x7F409119u);        /* the cable bits stay */
    assert(usb_host_rx(&p) && p == 0x643C9009u);
    assert(!usb_host_rx(&p));

    /* a ring with less than 16 free holds the packet in the endpoint; the reader makes room, the packet arrives */
    uh_d[0].raw_r = 0;
    uh_d[0].raw_w = UH_RAW_N - 10u;
    push_packet(0x643C9009u);
    poll_n(4);
    assert(uh_d[0].raw_w == UH_RAW_N - 10u);
    uh_d[0].raw_r = uh_d[0].raw_w;
    poll_n(2);
    assert(uh_d[0].raw_w == uh_d[0].raw_r + 1u);
    uh_d[0].raw_r = uh_d[0].raw_w;

    /* off again: what waits is dropped, the MIDI input as before */
    push_packet(0x643C9009u);
    poll_n(2);
    usb_host_raw(0);
    assert(!usb_host_rx(&p));
    push_packet(0x643C9009u);
    poll_n(4);
    assert(mi_w == mi_r + 1u && midi_in_q[mi_r % MQ] == 0x643C9009u);
    mi_r = mi_w;

    usb_host_switch(0);
    usb_host_task(fm1_ms);
    assert(!uh.on && !uh.run);
    uh.msg = 0;
    usb.up = 0;
    usb_retry(fm1_ms + 5000u);
    assert(usb.up);
    usb.up = 0;
    puts("USB host: raw input: every packet, padding left out, back-pressure, off again: OK");
}
#endif

static void test_no_midi(void)
{
    connect(UNSUP);
    host_on();
    assert(!enumerate());
    assert(uh.msg == UH_MSG_NOMIDI);                    /* said once, then quiet */
    assert(root_resets == 1 && host_attaches == 1 && dev[UNSUP].seen_probe == 1);
    uh.msg = 0;
    {
        int k;
        for (k = 0; k < 400; k++) {
            fm1_ms += 20;
            usb_host_task(fm1_ms);
        }
    }
    assert(uh.msg == 0 && !uh.run);
    assert(root_resets == 1 && host_attaches == 1 && dev[UNSUP].seen_probe == 1);
    /* A real root unplug rearms detection, even after an unsupported device. */
    line_state = 0;
    for (int k = 0; k < 5; k++) { fm1_ms += 20; usb_host_task(fm1_ms); }
    root = KBD; line_state = 2;
    assert(enumerate() && uh.msg == UH_MSG_MIDI && root_resets == 2);
    usb_host_switch(0);
    usb_host_task(fm1_ms);
    uh.msg = 0;

    connect(KBD);
    devctl_ls = 1;
    host_on();
    assert(!enumerate() && uh.msg == UH_MSG_LOW);
    assert(!root_resets && host_attaches == 1);
    uh.msg = 0;
    for (int k = 0; k < 600; k++) {                     /* 12 s with the device still attached: said once */
        fm1_ms += 20;
        usb_host_task(fm1_ms);
    }
    assert(uh.msg == 0 && !uh.run);
    assert(!root_resets && host_attaches == 1);
    usb_host_switch(0);
    usb_host_task(fm1_ms);
    uh.msg = 0;
    puts("USB host: a device the host does not run, a low-speed device: reported, no endpoint started: OK");
}

/* Idle hub polls may use EP0, but must never reset/reconfigure devices or enter any timed waits. */
static void idle_hub(int ticks)
{
    uint32_t resets = root_resets, attaches = host_attaches, probes = dev[UNSUP].seen_probe;
    uint32_t configs = dev[HUB].seen_set_cfg;
    uint32_t ports[8];
    memcpy(ports, port_resets, sizeof ports);
    while (ticks--) {
        fm1_ms += 20;
        uint32_t now = fm1_ms;
        usb_host_task(now);
        assert(fm1_ms == now && !uh.run && !uh.msg);
    }
    assert(root_resets == resets && host_attaches == attaches && dev[UNSUP].seen_probe == probes);
    assert(!memcmp(ports, port_resets, sizeof ports));
    assert(dev[HUB].cfg == 1 && dev[HUB].seen_set_cfg == configs);
}

static void test_idle_hub(int with_stick)
{
    connect(HUB);
    dev[HUB].port_dev[3] = 0;
    if (!with_stick) dev[HUB].port_dev[1] = 0;
    host_on();
    assert(!enumerate() && uh.msg == UH_MSG_NOMIDI);
    assert(root_resets == 1 && host_attaches == 1);
    assert(dev[UNSUP].seen_probe == (uint32_t)with_stick);
    uh.msg = 0;
    idle_hub(3000);                                    /* one minute: no reset, power-good or reset waits */

    /* An unsupported downstream attachment is tried once, and its change is acknowledged. */
    dev[HUB].port_dev[1] = UNSUP + 1;
    dev[HUB].port_chg[1] |= 1;
    uint32_t probes = dev[UNSUP].seen_probe;
    assert(!enumerate() && dev[UNSUP].seen_probe == probes + 1 && !dev[HUB].port_chg[1]);
    idle_hub(600);
    dev[HUB].port_dev[1] = 0;
    dev[HUB].port_en[1] = 0;
    dev[HUB].port_chg[1] |= 1;                         /* disconnects are acknowledged without port reset */
    idle_hub(100);
    assert(!dev[HUB].port_chg[1]);

    /* An idle MIDI hot-plug resets only its port, preserving the powered hub and the stick. */
    uint32_t stick_resets = port_resets[1];
    dev[HUB].port_dev[3] = KBD + 1;
    dev[HUB].port_chg[3] |= 1;
    assert(enumerate() && uh.msg == UH_MSG_MIDI);
    assert(root_resets == 1 && host_attaches == 1 && port_resets[1] == stick_resets);
    assert(dev[KBD].addr == 4 && port_resets[3] == 1 && !dev[HUB].port_chg[3]);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    printf("USB host: idle hub %s: no repeated resets/waits, downstream hot-plug: OK\n",
           with_stick ? "with a device it does not run" : "empty");
}

/* behind a hub: the keyboard on port 2 answers nothing until its port's third reset (the Digitone II behind a powered hub,
 * 2026-12-04: one 20 ms recovery and no second try left it unseen): found, its port reset three times */
static void test_slow_hub_device(void)
{
    uint32_t r0;
    connect(HUB);
    dev[HUB].port_dev[1] = 0;
    dev[HUB].port_dev[2] = KBD + 1;
    r0 = port_resets[2];
    slow_port = 2, slow_port_until = r0 + 3u;
    host_on();
    assert(enumerate() && uh_d[0].run && port_resets[2] == r0 + 3u);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    slow_port = slow_port_until = 0;
    dev[HUB].port_dev[2] = 0;
    printf("USB host: a device behind a hub answering after its port's third reset: found: OK\n");
}

/* a device that answers nothing until the third reset (its recovery 400 ms: an Elektron Digitone II, NO MIDI 1 -1 before):
 * enumerated, the resets stopped there */
static void test_slow_device(void)
{
    test_slow_hub_device();
    connect(KBD);
    slow_until = 3;
    host_on();
    int e = enumerate();
    assert(e && uh.msg == UH_MSG_MIDI && root_resets == 3);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    slow_until = 0;
    printf("USB host: a device answering after the third root reset (400 ms): found: OK\n");
}

/* an OXI ONE: its device descriptor answered, then not SET_ADDRESS until a reset: reset, asked again, found */
static void test_addr_after_reset(void)
{
    connect(KBD);
    addr_until = 2;
    host_on();
    int e = enumerate();
    assert(e && uh.msg == UH_MSG_MIDI && root_resets == 2 && dev[KBD].addr == 1);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    printf("USB host: a device answering SET_ADDRESS only after a reset: reset, found: OK\n");
}

/* no frames after the first root reset (seen on the FM-1, flutter's tests): nothing asked, reset again, found */
static void test_no_frames(void)
{
    connect(KBD);
    frames_after = 1;
    host_on();
    int e = enumerate();
    assert(e && uh.msg == UH_MSG_MIDI && root_resets == 2);   /* (asked after the first, it would answer there) */
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    printf("USB host: no frames after the first reset: reset again before asking, found: OK\n");
}

static void test_failed_probe(void)
{
    connect(-1);                                      /* a powered line with nothing answering EP0 */
    ep0_timeout = 1;
    host_on();
    assert(!enumerate() && uh.msg == UH_MSG_NOMIDI);
    uh.msg = 0;
    uint32_t requests = setup_requests;
    for (int k = 0; k < 3000; k++) {
        fm1_ms += 20;
        uint32_t now = fm1_ms;
        usb_host_task(now);
        assert(fm1_ms == now && !uh.run && !uh.msg);
    }
    assert(root_resets == UH_ROOT_TRIES && host_attaches == 1 && setup_requests == requests);   /* (reset again, longer: uh_connect) */
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;

    connect(HUB);
    memset(dev[HUB].port_dev, 0, sizeof dev[HUB].port_dev);
    host_on(); assert(!enumerate()); uh.msg = 0;
    ep0_timeout = 1;                                  /* configured hub stops answering without line drop */
    for (int k = 0; k < 30; k++) { fm1_ms += 20; usb_host_task(fm1_ms); }
    assert(!uh.hub_addr && root_resets == 1);
    requests = setup_requests;
    idle_hub(600);
    assert(setup_requests == requests);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    puts("USB host: failed EP0 probe and unresponsive idle hub wait for unplug/replug: OK");
}

static void test_hub_synth_unplug(void)
{
    static const uint8_t synth[] = {9,2,25,0,1,1,0,0x80,50, 9,4,1,0,1,1,3,0,0, 7,5,2,2,8,0,0};
    connect(HUB);
    memcpy(kbd_cfg, synth, sizeof synth);
    dev[KBD].cfglen = sizeof synth;
    host_on(); assert(enumerate() && !uh_d[0].in_ep && uh_d[0].out_mps);
    assert(midi_out_try(0x643c9009u)); usb_poll();
    dev[HUB].port_dev[3] = 0;
    dev[HUB].port_en[3] = 0;
    dev[HUB].port_chg[3] |= 1;
    dev[KBD].present = 0;
    /* OUT errors while the root hub remains on the line. */
    for (uint32_t k = 0; k < UH_MAX_ERRORS; k++) { regs[1][17] = 4; usb_poll(); }
    assert(uh.fault && !uh.run && line_state == 2);
    usb_host_task(fm1_ms); assert(!uh.fault && uh.msg == UH_MSG_LOST && mo_r == mo_w);
    uh.msg = 0;
    assert(!enumerate() && uh.msg == UH_MSG_NOMIDI);
    uh.msg = 0;
    assert(root_resets == 2 && host_attaches == 2);
    idle_hub(3000);
    dev[KBD].present = 1;
    dev[HUB].port_dev[3] = KBD + 1;
    dev[HUB].port_chg[3] |= 1;
    assert(enumerate() && !uh_d[0].in_ep && uh_d[0].out_mps && uh.msg == UH_MSG_MIDI);
    assert(root_resets == 2 && host_attaches == 2 && dev[KBD].addr == 4);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    puts("USB host: unplugged OUT-only synth leaves hub idle without retry resets; replug works: OK");
}

#if FELUCCA_USB_HOST_NAME
/* the product string (usb_host_name): read once at enumeration, direct and behind the hub; cut, folded to ASCII;
 * a device without strings, or with no iProduct, connects all the same with no name; gone with the session */
static void test_name(void)
{
    static char longname[48];
    uint32_t reads;
    connect(KBD);
    str_on = 1;
    str_product = "Test Keys 25  ";
    host_on(); assert(enumerate() && !strcmp(usb_host_name(), "Test Keys 25") && str_reads == 1);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    assert(!strcmp(usb_host_name(), ""));
    connect(HUB);
    str_on = 1;
    memset(longname, 'K', 40);
    longname[3] = '\x01';
    longname[40] = 0;
    str_product = longname;
    reads = str_reads;
    host_on(); assert(enumerate() && strlen(usb_host_name()) == UH_NAME_MAX && usb_host_name()[3] == '?' &&
                      usb_host_name()[4] == 'K' && str_reads == reads + 1u);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    connect(KBD);
    str_on = 0;                                         /* the strings stall */
    host_on(); assert(enumerate() && !strcmp(usb_host_name(), "") && uh.msg == UH_MSG_MIDI);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    str_product = "Test Keys 25";
    puts("USB host: the device's product string (direct, behind a hub, cut, ASCII; none: connected): OK");
}
#endif

static void ack_tx(void)
{
    const uint8_t *p = ep_tadr[1];
    assert(regs[1][17] & 1u);
    assert(ep_cnt[1] && ep_cnt[1] <= uh_d[0].out_mps && !(ep_cnt[1] & 3u));
    for (uint32_t i = 0; i < ep_cnt[1]; i += 4u) {
        assert(wire_n < sizeof wire / sizeof wire[0]);
        wire[wire_n++] = (uint32_t)p[i] | (uint32_t)p[i+1] << 8 | (uint32_t)p[i+2] << 16 | (uint32_t)p[i+3] << 24;
    }
    regs[1][17] = 0;                                   /* ACK empties the FIFO and clears TXPKTRDY */
}

static void recover_host(void)
{
    usb_host_task(fm1_ms);
    assert(!uh.run && !uh.fault && midi_usb_lost && mo_r == mo_w);
    midi_usb_lost = 0;                                 /* the production audio ISR consumes this */
    assert(enumerate());
}

static void test_host_output(int via_hub)
{
    connect(via_hub ? HUB : KBD);
    host_on(); assert(enumerate());
    assert(usb_midi_out_ready() && !usb.config);
    line_state = 0; usb_poll(); assert(uh.run);        /* an EOP sample is not an unplug */
    line_state = 2; usb_poll(); assert(uh.run && !uh.line_idle);
    assert(regs[1][24] == 0x22 && regs[1][25] == 0 && regs[1][18] == 0x20);
    uint32_t first = mo_r, toggles = tx_toggle_clears;
    for (uint32_t i = 0; i < MQ; i++)
        assert(midi_out_try(0x09u | (0x90u | (i & 15u)) << 8 | i << 16 | 93u << 24));
    assert(!midi_out_try(0x003c8008u));               /* full: releases remain CPU0's responsibility */
    usb_poll();
    assert(uh_d[0].tx_count == 16 && mo_r == first && ep_cnt[1] == 64);
    uint8_t pending[64]; memcpy(pending, ep_tadr[1], 64);
    push_packet(0x643c9009u); poll_n(8);                /* input continues while output is busy */
    assert(mi_w == 1 && mo_r == first && !memcmp(pending, ep_tadr[1], 64));
    regs[1][17] = 0x80; usb_poll();                    /* NAK: retain ring and data */
    assert(mo_r == first && tx_toggle_clears == toggles);
    regs[1][17] = 0x04; usb_poll();                    /* transient bus error: same packet/toggle */
    assert(mo_r == first && !memcmp(pending, ep_tadr[1], 64) && tx_toggle_clears == toggles);
    while (mo_r != mo_w) { ack_tx(); usb_poll(); }
    assert(wire_n == MQ && !uh_d[0].tx_count);
    for (uint32_t i = 0; i < MQ; i++)
        assert(wire[i] == (0x09u | (0x90u | (i & 15u)) << 8 | i << 16 | 93u << 24));
    /* Ring wrap and short packets preserve release/controller order. */
    assert(midi_out_try(0x003c8008u)); assert(midi_out_try(0x000040bbu));
    usb_poll(); assert(ep_cnt[1] == 8 && mo_w - mo_r == 2);
    ack_tx(); usb_poll(); assert(wire[MQ] == 0x003c8008u && wire[MQ+1] == 0x000040bbu);
    /* A stall discards old queued note-ons and requests cleanup, then re-enumerates. */
    assert(midi_out_try(0x643c9009u)); usb_poll(); regs[1][17] = 0x20; usb_poll();
    assert(uh.fault && !uh.run && !midi_out_try(0x643d9009u)); recover_host();
    assert(mo_r == mo_w && !uh_d[0].tx_count);
    /* Persistent errors and an unresponsive/NAKing output have bounded recovery. */
    assert(midi_out_try(0x643c9009u)); usb_poll();
    for (uint32_t i = 0; i < UH_MAX_ERRORS; i++) { regs[1][17] = 4; usb_poll(); }
    assert(uh.fault); recover_host();
    assert(midi_out_try(0x643c9009u)); usb_poll(); fm1_ms += 500; usb_poll();
    assert(uh.fault); recover_host();
    /* A console-layout change must not take host DMA away from its ISR. */
    uint32_t off = off_count, type = regs[1][24];
    usb_cdc_switch(!usb_cdc_on);
    assert(uh.run && off_count == off && regs[1][24] == type);
    usb_host_switch(0); usb_host_task(fm1_ms);
    assert(!uh.on && !usb_midi_out_ready());
    usb_retry(fm1_ms + 1000); usb.config = 1;
    assert(midi_out_try(0x643c9009u));               /* ordinary computer-facing output remains available */
    usb.config = usb.up = 0; mo_r = mo_w;
    printf("USB host OUT %s: duplex, ACK ownership, NAK/error retries, bounded faults, mode settings: OK\n",
           via_hub ? "behind a hub" : "direct");
}

static void test_endpoint_selection(void)
{
    uh_midi_t m;
    uint8_t d[] = {9,2,41,0,1,1,0,0x80,50,
                  9,4,2,1,1,1,3,0,0, 7,5,2,2,8,0,0,
                  9,4,2,2,1,1,3,0,0, 7,5,0x81,2,64,0,0};
    assert(uh_parse_midi(d, sizeof d, &m) && m.alt == 1 && m.out_ep == 2 && m.out_mps == 8 && !m.in_ep);
    d[14] = 0;                                        /* first alternate isn't MIDI: use second */
    assert(uh_parse_midi(d, sizeof d, &m) && m.alt == 2 && m.in_ep == 1 && !m.out_ep);
    d[32] = 2;                                        /* MIDI 2.0 protocol is not a MIDI 1.0 event stream */
    assert(!uh_parse_midi(d, sizeof d, &m));
    d[32] = 0; d[38] = 0;                             /* invalid packet size */
    assert(!uh_parse_midi(d, sizeof d, &m));
    {   /* Elektron Digitone II (1935:0134), its descriptor as read: bulk 512 on both MIDI endpoints, given to a
         * full-speed host as well (it stalls the device qualifier): used as 64 */
        static const uint8_t dn2[] = {
            0x09,0x02,0x65,0x00,0x02,0x01,0x00,0xc0,0x03, 0x09,0x04,0x00,0x00,0x00,0x01,0x01,0x00,0x00,
            0x09,0x24,0x01,0x00,0x01,0x09,0x00,0x01,0x01, 0x09,0x04,0x01,0x00,0x02,0x01,0x03,0x00,0x00,
            0x07,0x24,0x01,0x00,0x01,0x41,0x00, 0x06,0x24,0x02,0x01,0x01,0x00, 0x06,0x24,0x02,0x02,0x02,0x00,
            0x09,0x24,0x03,0x01,0x03,0x01,0x02,0x01,0x00, 0x09,0x24,0x03,0x02,0x04,0x01,0x01,0x01,0x00,
            0x09,0x05,0x01,0x02,0x00,0x02,0x00,0x00,0x00, 0x05,0x25,0x01,0x01,0x01,
            0x09,0x05,0x81,0x02,0x00,0x02,0x00,0x00,0x00, 0x05,0x25,0x01,0x01,0x03};
        assert(sizeof dn2 == 101u);
        assert(uh_parse_midi(dn2, sizeof dn2, &m) && m.iface == 1 && m.in_ep == 1 && m.in_mps == 64 && m.out_ep == 1 &&
               m.out_mps == 64);
        printf("USB host: Digitone II's high-speed bulk 512 taken as 64: OK\n");
    }
    /* A receive-only controller rejects output; an output-only synth is still enumerated. */
    connect(KBD); kbd_cfg_len = build_kbd_cfg(kbd_cfg, 0);
    host_on(); assert(enumerate() && uh_d[0].in_ep && !uh_d[0].out_mps && !midi_out_try(0x643c9009u));
    usb_host_switch(0); usb_host_task(fm1_ms);
    connect(KBD);
    kbd_cfg_len = 25; memcpy(kbd_cfg, d, 25); kbd_cfg[14] = 1;
    kbd_cfg[2] = 25;
    host_on(); assert(enumerate() && !uh_d[0].in_ep && uh_d[0].out_mps == 8 && dev[KBD].alt == 1);
    for (uint32_t i = 0; i < 3; i++) assert(midi_out_try(0x643c9009u + (i << 16)));
    usb_poll(); assert(ep_cnt[1] == 8); ack_tx(); usb_poll();
    assert(ep_cnt[1] == 4); ack_tx(); usb_poll(); assert(wire_n == 3 && mo_r == mo_w);
    line_state = 0; poll_n(16); assert(!uh.run && uh.fault); /* idle output-only unplug still detected */
    usb_host_switch(0); usb_host_task(fm1_ms);
    puts("USB host: output-only synth, input-only controller, alternate boundaries, protocol/packet validation: OK");
}

static void test_device_mode_untouched(void)
{
    /* with the host off, usb_poll is the device driver and usb_host_task does nothing */
    connect(KBD);
    uh.want = uh.on = uh.run = 0;
    usb.up = 0;
    usb_host_task(100);
    assert(!uh.on && !uh.msg);
    usb_retry(fm1_ms + 5000u);
    assert(usb.up);
    usb.up = 0;
    puts("USB host: off at boot, the device side starts as before: OK");
}

static void test_mode_lifecycle(void)
{
    connect(KBD);
    usb_start(); usb.config = 1;
    cdc.dtr = 1;
#if FELUCCA_UAC
    uac_stream(1);
#endif
#if FELUCCA_UAC_OUT
    uo_stream(1);
#endif
    uint32_t link = midi_out_link();
    host_on();
    assert(usb_host_active() && !usb_host_connected() && !cdc.dtr);
#if FELUCCA_UAC
    assert(!uac.alt);
#endif
#if FELUCCA_UAC_OUT
    assert(!uo.alt);
#endif
    assert(enumerate() && usb_host_connected() && midi_out_link() == link + 1u);
    assert(usb_host_message() == UH_MSG_MIDI && usb_host_message() == UH_MSG_NONE);
    uint32_t off = off_count;
    usb_retry(fm1_ms + 5000u);
    assert(uh.run && off_count == off && !usb.up);
    usb_detach();
    assert(!usb_host_active() && !uh.run && midi_usb_lost);
    usb_host_switch(1); usb_host_task(fm1_ms + 5000u); usb_retry(fm1_ms + 5000u);
    assert(!uh.on && !usb.up && off_count == off + 1u);
    puts("USB host: mode API, audio/CDC stop, link generation, retry exclusion and detach: OK");
}

#if FELUCCA_USB_HOST_MSC
/* ---------------------------------------------- the mass-storage class --- */
static uint32_t t_tag;
/* a SCSI command the way a caller of usb_msc_* sends it: CBW, data (in or out), CSW. Its status (0 good), or < 0 */
static int t_scsi(const uint8_t *cb, uint32_t cblen, void *buf, uint32_t len, int in)
{
    uint8_t cbw[31] = {'U', 'S', 'B', 'C'}, csw[13];
    int r;
    t_tag++;
    cbw[4] = (uint8_t)t_tag, cbw[5] = (uint8_t)(t_tag >> 8);
    cbw[8] = (uint8_t)len, cbw[9] = (uint8_t)(len >> 8), cbw[10] = (uint8_t)(len >> 16);
    cbw[12] = in ? 0x80u : 0;
    cbw[14] = (uint8_t)cblen;
    memcpy(cbw + 15, cb, cblen);
    if ((r = usb_msc_out(cbw, 31)) < 0)
        return r;
    if (len) {
        r = in ? usb_msc_rx(buf, len, 500) : usb_msc_out(buf, len);
        if (r == USB_MSC_STALL) {
            assert(usb_msc_clear(in) == 0);
        } else if (r < 0) {
            return r;
        } else if (in) {
            assert((uint32_t)r == len);
        }
    }
    if ((r = usb_msc_rx(csw, 13, 500)) < 0)
        return r;
    assert(r == 13 && !memcmp(csw, "USBS", 4));
    assert(((uint32_t)csw[4] | (uint32_t)csw[5] << 8) == t_tag);
    return csw[12];
}
static int t_rw(uint8_t op, uint32_t lba, uint32_t k, void *buf)
{
    uint8_t cb[10] = {op, 0, (uint8_t)(lba >> 24), (uint8_t)(lba >> 16), (uint8_t)(lba >> 8), (uint8_t)lba, 0,
                      (uint8_t)(k >> 8), (uint8_t)k, 0};
    return t_scsi(cb, 10, buf, k * 512u, op == 0x28);
}

static void stick_up(int via_hub)
{
    connect(via_hub ? HUB : STICK);
    if (via_hub)
        dev[HUB].port_dev[1] = 0, dev[HUB].port_dev[2] = STICK + 1, dev[HUB].port_dev[3] = 0;
    bot_phase = 0;
    bot_cmds = bot_resets = bot_clears = bot_delay_set = 0;
    bot_stall_in = bot_halted_in = bot_halted_out = 0;
    host_on();
    assert(enumerate() && uh.msg == UH_MSG_MSC && uh.msc && usb_msc_ready());
    uh.msg = 0;
}

#if !FELUCCA_USB_HOST_MIDI || !FELUCCA_USB_HOST_HUB
/* a drive-only host (no MIDI devices, no hubs): a keyboard and a hub are left alone, unconfigured; the stick still
 * starts afterwards */
static void test_drive_only(void)
{
    connect(KBD);
    host_on();
    assert(!enumerate() && !uh.run && !uh.msc && dev[KBD].cfg == 0);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    connect(HUB);
    host_on();
    assert(!enumerate() && !uh.run && dev[HUB].cfg == 0);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
    stick_up(0);
    usb_host_switch(0); usb_host_task(fm1_ms); uh.msg = 0;
}
#endif

static void test_msc_parse(void)
{
    static const uint8_t two[] = {9, 2, 48, 0, 1, 1, 0, 0x80, 50,
                                  9, 4, 0, 0, 1, 3, 1, 1, 0, 7, 5, 0x81, 3, 8, 0, 10,
                                  9, 4, 1, 0, 2, 8, 6, 0x50, 0,
                                  7, 5, 0x82, 2, 64, 0, 0, 7, 5, 0x03, 2, 64, 0, 0};
    uh_msc_t m;
    uint8_t d[32];
    assert(uh_parse_msc(stick_cfg, 32, &m) && m.cfg == 1 && m.iface == 0 && m.in_ep == 1 && m.out_ep == 2);
    assert(uh_parse_msc(two, sizeof two, &m) && m.iface == 1 && m.in_ep == 2 && m.out_ep == 3);
    assert(!uh_parse_msc(kbd_cfg, kbd_cfg_len, &m) && !uh_parse_msc(hub_cfg, 25, &m));
    memcpy(d, stick_cfg, 32), d[22] = 8;                /* a bulk endpoint of 8 bytes */
    assert(!uh_parse_msc(d, 32, &m));
    memcpy(d, stick_cfg, 32), d[15] = 2;                /* another command set */
    assert(!uh_parse_msc(d, 32, &m));
    memcpy(d, stick_cfg, 32), d[16] = 0x62;             /* UAS */
    assert(!uh_parse_msc(d, 32, &m));
    memcpy(d, stick_cfg, 32), d[28] = 3;                /* the OUT endpoint interrupt */
    assert(!uh_parse_msc(d, 32, &m));
    assert(!uh_parse_msc(stick_cfg, 23, &m));           /* cut before the OUT endpoint: half a pair */
    memcpy(d, stick_cfg, 32), d[18] = 0;                /* a zero-length descriptor ends the walk */
    assert(!uh_parse_msc(d, 32, &m));
    memcpy(d, stick_cfg, 32), d[25] = 40;               /* one that runs past the buffer */
    assert(!uh_parse_msc(d, 32, &m));
    puts("USB host: mass-storage descriptor walk: OK");
}

static void test_msc(int via_hub)
{
    static uint8_t w[3 * 512] __attribute__((aligned(4))), r[3 * 512 + 4] __attribute__((aligned(4)));
    uint8_t cap[8], inq[36], cb[10] = {0};
    uint32_t i, done, gen;
    int n;
    stick_up(via_hub);
    assert(dev[STICK].cfg == 1 && !uh_d[0].in_ep && !uh_d[0].out_mps);   /* no MIDI endpoint in this session */
    assert(regs[1][26] == (2 << 4 | 1) && regs[1][24] == (2 << 4 | 2));   /* RXTYPE / TXTYPE: bulk, EP1 / EP2 */
    cb[0] = 0x25;                                       /* READ CAPACITY(10) */
    assert(t_scsi(cb, 10, cap, 8, 1) == 0 && cap[3] == BOT_BLOCKS - 1u && cap[6] == 2);
    cb[0] = 0x12, cb[4] = 36;                           /* INQUIRY */
    assert(t_scsi(cb, 6, inq, 36, 1) == 0 && !memcmp(inq + 8, "TEST", 4));
    cb[0] = 0, cb[4] = 0;                               /* TEST UNIT READY */
    assert(t_scsi(cb, 6, 0, 0, 1) == 0);
    /* WRITE(10) then READ(10): the blocks land in the disk and come back, into an aligned buffer (by DMA) and into
     * one that is not (through uh_rx) */
    for (i = 0; i < sizeof w; i++)
        w[i] = (uint8_t)(i * 7u + 3u);
    assert(t_rw(0x2A, 5, 3, w) == 0 && !memcmp(bot_img + 5 * 512, w, sizeof w));
    assert(t_rw(0x28, 5, 3, r) == 0 && !memcmp(r, w, sizeof w));
    memset(r, 0, sizeof r);
    assert(t_rw(0x28, 5, 3, r + 1) == 0 && !memcmp(r + 1, w, sizeof w));
    assert(t_rw(0x28, BOT_BLOCKS - 1u, 2, r) == 1); /* past the end: a failed CSW */
    /* a buffer in cache RAM (aligned, out of the DMA's reach): written from and read into through the bounce buffers,
     * the controller never given it (on the FM-1 a bus error: the crash of 2026-12-11) */
    memcpy(cram, w, sizeof cram);
    assert(t_rw(0x2A, 9, 2, cram) == 0 && !memcmp(bot_img + 9 * 512, w, sizeof cram));
    memset(cram, 0, sizeof cram);
    assert(t_rw(0x28, 9, 2, cram) == 0 && !memcmp(cram, w, sizeof cram));
    assert(cram_dma == 0);
    /* nothing past the buffer's end is written, though the DMA writes past a full packet: the last one goes through uh_rx
     * (LOOM-8 SD 2026-12-12: the pump's reads into 8 KB of its pool damaged the sample data after them, clicks) */
    {
        static uint8_t g[3 * 512 + 8] __attribute__((aligned(4)));
        memset(g, 0x5A, sizeof g);
        assert(t_rw(0x28, 5, 3, g) == 0 && !memcmp(g, w, 3 * 512));
        for (i = 0; i < 8; i++)
            assert(g[3 * 512 + i] == 0x5A);
    }
    /* a slow stick: the request stays pending and the caller is not held */
    bot_delay_set = 5;
    cb[0] = 0x28, cb[8] = 1;
    {
        uint8_t cbw[31] = {'U', 'S', 'B', 'C', 0x77, 0, 0, 0, 0, 2, 0, 0, 0x80, 0, 10};
        memcpy(cbw + 15, cb, 10);
        assert(usb_msc_out(cbw, 31) == 0);
        usb_msc_rx_req(r, 64);
        assert(ep_radr[1] != r);                       /* (room for the packet alone: through uh_rx) */
        for (i = 0; (n = usb_msc_rx_poll(64, &done)) == 0; i++)
            assert(!done && i < 10);
        assert(i >= 3 && n == 64 && done && !memcmp(r, bot_img, 64));   /* (NAKed a while, then the packet) */
        bot_delay_set = 0;
        assert(usb_msc_rx(r + 64, 512 - 64, 500) == 512 - 64);
        assert(usb_msc_rx(r, 13, 500) == 13 && r[4] == 0x77 && r[12] == 0);
    }
    /* a command the stick refuses with its IN endpoint halted: the halt cleared, the CSW read; then the reset */
    cb[0] = 0xEE;
    i = bot_clears;
    assert(t_scsi(cb, 10, r, 64, 1) == 1 && bot_clears == i + 1u && !bot_halted_in);
    assert(usb_msc_reset() == 0 && bot_resets == 1 && bot_clears == i + 3u);
    assert(t_rw(0x28, 5, 1, r) == 0 && !memcmp(r, w, 512));   /* the pipe still good */
    /* the cable pulled mid-read: the poll ends the session, the reader hears it, the device found again later */
    gen = usb_msc_session();
    assert(gen);
    assert(usb_msc_out((uint8_t[31]){'U', 'S', 'B', 'C', 1, 0, 0, 0, 0, 2, 0, 0, 0x80, 0, 10, 0x28, 0, 0, 0, 0, 0, 0, 0, 1}, 31) == 0);
    bot_delay_set = bot_delay = 1000;
    usb_msc_rx_req(r, 64);
    assert(usb_msc_rx_poll(64, &done) == 0);
    line_state = 0;
    for (i = 0; i < 16; i++)
        uh_poll();
    assert(!usb_msc_ready() && usb_msc_rx_poll(64, &done) == USB_MSC_GONE);
    usb_host_task(fm1_ms);
    assert(uh.msg == UH_MSG_LOST && !uh.msc);
    uh.msg = 0;
    line_state = 2;
    bot_delay_set = bot_delay = 0;
    bot_phase = 0;
    assert(enumerate() && uh.msg == UH_MSG_MSC && usb_msc_ready() && usb_msc_session() == gen + 1u);
    uh.msg = 0;
    /* a stick that stops answering: 500 ms, then the session is ended for a fresh look */
    bot_delay_set = 100000;
    n = t_rw(0x28, 0, 1, r);
    assert(n == USB_MSC_GONE && uh.fault);
    bot_delay_set = 0;
    usb_host_switch(0);
    usb_host_task(fm1_ms);
    assert(!uh.msc && !usb_msc_ready());
    uh.msg = 0;
    printf("USB host: a stick %s: commands, reads into any buffer, writes, a slow stick, a stall, the reset, "
           "pulled, silent: OK\n", via_hub ? "behind a hub" : "direct");
}
#endif

static void test_isr_tick(void) { usb_poll(); }
#if FELUCCA_USB_HOST_DEVS > 1
static void push_syn(uint32_t pkt)
{
    uint8_t *q = syn_q[syn_head % 8];
    q[0] = (uint8_t)pkt;
    q[1] = (uint8_t)(pkt >> 8);
    q[2] = (uint8_t)(pkt >> 16);
    q[3] = (uint8_t)(pkt >> 24);
    syn_n[syn_head % 8] = 4;
    syn_head++;
}
static uint32_t wire_to[512];           /* the address each wire packet went to */
static void ack_ep(uint32_t ep)         /* the device ACKs EP1 / EP2's OUT: its packets on the wire, with their address */
{
    const uint8_t *p = ep_tadr[ep];
    assert(ep_cnt[ep] && ep_cnt[ep] <= uh_d[ep - 1u].out_mps && !(ep_cnt[ep] & 3u));
    for (uint32_t i = 0; i < ep_cnt[ep]; i += 4u) {
        assert(wire_n < sizeof wire / sizeof wire[0]);
        wire_to[wire_n] = tx_faddr[ep];
        wire[wire_n++] = (uint32_t)p[i] | (uint32_t)p[i+1] << 8 | (uint32_t)p[i+2] << 16 | (uint32_t)p[i+3] << 24;
    }
    regs[ep][17] = 0;
}
static void run_ms(uint32_t ms)         /* TIMER5 and the main loop for `ms`, the devices ACKing every OUT */
{
    for (uint32_t t = 0; t < ms; t++) {
        fm1_ms++;
        usb_poll();
        for (uint32_t ep = 1; ep <= 2u; ep++)
            if (regs[ep][17] & 1u)
                ack_ep(ep);
#if FELUCCA_USB_HOST_AUDIO
        for (uint32_t q = 0; q < 9u; q++) {             /* (TIMER5's other ticks in the frame, as on the FM-1: the audio
                                                         * service at 10 kHz, which shares the frame with the other device;
                                                         * the devices ACK an OUT within the tick, as a bus does in ~50 us) */
            usb_host_audio_nested();
            for (uint32_t ep = 1; ep <= 2u; ep++)
                if (regs[ep][17] & 1u)
                    ack_ep(ep);
        }
#endif
        if (!(t % 20u))
            usb_host_task(fm1_ms);
    }
}
/* A controller (port 3) and a synth (port 2) behind the hub: both enumerate (the second while the first runs), each
 * keeps its own endpoint and address, FADDR changes only between turns, input comes apart by device, midi_out_q goes
 * to the device it is routed to and a device's own ring to that device. */
static void test_two_devices(void)
{
    uint32_t i, k, s, c, p, got_k = 0, got_s = 0, to_k = 0, to_s = 0, turns, naks, stuck, pkts;
    connect(HUB);
    dev[HUB].port_dev[1] = 0;
    dev[HUB].port_dev[2] = SYN + 1;
    str_on = 1;
    check_faddr = isr_in_waits = 1;
    host_on();
    assert(enumerate());
    for (i = 0; i < 2500 && !(usb_host_dev_up(0) && usb_host_dev_up(1)); i++)
        run_ms(20);                                     /* (the synth's audio in: a hub port every 10 s, 40 s for all) */
    assert(usb_host_dev_up(0) && usb_host_dev_up(1));
    s = strcmp(usb_host_name_dev(0), "Test Synth") == 0 ? 0u : 1u;   /* the synth's port is scanned first */
    k = s ^ 1u;
    assert(s == 0 && !strcmp(usb_host_name_dev(k), "Test Keys 25"));
    assert(uh_d[0].dev != uh_d[1].dev && uh_d[s].dev == dev[SYN].addr && uh_d[k].dev == dev[KBD].addr);
    usb_host_raw_dev(0, 1);
    usb_host_raw_dev(1, 1);
    for (i = 0; i < 5; i++) {                            /* input from both, apart */
        push_packet(0x007F3C99u | i << 16);
        push_syn(0x00F8000Fu);
        run_ms(10);
    }
    run_ms(20);
    while (usb_host_rx_dev(k, &p)) { assert((p & 0xFFFFu) == 0x3C99u); got_k++; }
    while (usb_host_rx_dev(s, &p)) { assert(p == 0x00F8000Fu); got_s++; }
    fprintf(stderr, "two devices: keys %u synth %u, turns k %u pkts k %u ev k %u, cuts k %u s %u late k %u s %u\n", (unsigned)got_k, (unsigned)got_s, (unsigned)uh_d[k].turns, (unsigned)uh_d[k].pkts, (unsigned)uh_d[k].events,
            (unsigned)uh_d[k].stuck, (unsigned)uh_d[s].stuck, (unsigned)uh_d[k].late, (unsigned)uh_d[s].late);
    assert(got_k == 5 && got_s == 5);
    {                                                   /* the in measure: the keys' 5 notes counted, in packets with data */
        uint32_t o[15];
        usb_host_dev_outs(k, o);
        fprintf(stderr, "in measure: on %u off %u empty %u zero %u data %u last_n %u last 0x%08x\n", (unsigned)o[3],
                (unsigned)o[4], (unsigned)o[7], (unsigned)o[8], (unsigned)o[9], (unsigned)o[10], (unsigned)o[11]);
        assert(o[3] + o[4] == 5u && o[9] >= 5u && o[7] == 0u && (o[11] & 0xFFFFu) == 0x3C99u);
    }
    {                                                   /* raw 2: only the synth's SysEx raw (the Digitone's live channel
                                                         * answers), its clock to the MIDI input as before */
        const uint32_t w0 = mi_w;
        uint32_t sx = 0;
        usb_host_raw_dev(s, 2);
        push_syn(0x3C7DF004u);                          /* CIN 4: F0 7D 3C, three bytes going on */
        push_syn(0x0000F80Fu);                          /* CIN F: the clock */
        push_syn(0x0000F705u);                          /* CIN 5: F7, the end */
        run_ms(40);
        while (usb_host_rx_dev(s, &p)) { assert(p == 0x3C7DF004u || p == 0x0000F705u); sx++; }
        assert(sx == 2 && mi_w - w0 == 1u);
        usb_host_raw_dev(s, 1);
    }
    usb_host_midi_to(s);                                 /* the firmware's MIDI output (the clock) to the synth */
    wire_n = 0;
    for (i = 0; i < 8; i++) {
        assert(midi_out_try(0x0000F80Fu));
        assert(usb_host_tx_dev(k, 0x00057F90u | i << 16));   /* a light to the controller */
        run_ms(4);
    }
    run_ms(40);
    for (i = 0; i < wire_n; i++) {
        if (wire[i] == 0x0000F80Fu) { assert(wire_to[i] == uh_d[s].dev); to_s++; }
        else { assert((wire[i] & 0xFF00FFFFu) == 0x00007F90u && wire_to[i] == uh_d[k].dev); to_k++; }
    }
    assert(to_s == 8 && to_k == 8 && mo_r == mo_w);
    for (c = 0; c < 2; c++) {
        usb_host_dev_counts(c, &turns, &naks, &stuck, &pkts);
#if FELUCCA_USB_HOST_AUDIO
        assert(turns > 10);                             /* (the synth's audio shares the frames: its frame start cuts
                                                         * the keys' turn, the keys' turn starts by cutting its MIDI IN) */
#else
        assert(turns > 10 && naks > 5 && !stuck);
#endif
    }
    assert(nak_timeouts > 10);
#if FELUCCA_USB_HOST_AUDIO
    {
        uint32_t a[31], in0, out0, kt0;                 /* the controller beside it: the audio goes on, both ways, every
                                                         * frame, and the keys have a turn in every frame too */
        usb_host_audio_counts(a);
        assert(a[0] && dev[SYN].alt == 1 && dev[SYN].out_alt == UHO_ON && uho.on == UHO_ON);
        in0 = iso_pkts, out0 = iso_out_pkts, kt0 = uh_d[k].turns;
        run_ms(500);
        usb_host_audio_counts(a);
        assert(a[29] <= 2u);                            /* no gap in the stream beside the keys (ms) */
        fprintf(stderr, "two devices + audio: in %u out %u keys' turns %u in 500 ms, stale %u errs %u waited %u\n",
                (unsigned)(iso_pkts - in0), (unsigned)(iso_out_pkts - out0), (unsigned)(uh_d[k].turns - kt0),
                (unsigned)a[8], (unsigned)a[3], (unsigned)a[7]);
        assert(iso_pkts - in0 >= 495u && (!UHO_ON || iso_out_pkts - out0 >= 495u) && !iso_out_bad && !a[8] && !a[3]);
        assert(uh_d[k].turns - kt0 >= 495u);
        {                                               /* no packet under the other device's address; the device whose
                                                         * turn it is not has its IN parked on endpoint 15 */
            uint32_t ok_[15], os_[15];
            usb_host_dev_outs(k, ok_);
            usb_host_dev_outs(s, os_);
            assert(ok_[13] == 0u && os_[13] == 0u);
            assert((regs[(uh.cur ^ 1u) + 1u][26] & 15u) == 15u && (regs[uh.cur + 1u][26] & 15u) != 15u);
        }
        {                                               /* the hand-over's measure: every frame handed, the OUT gone at
                                                         * once (the model sends it as it is written); mode 1 the same */
            uint32_t h[25];
            usb_host_audio_share(-1, h);
            fprintf(stderr, "share: in_at %u %u %u %u %u %u %u %u %u %u\n", (unsigned)h[5], (unsigned)h[6], (unsigned)h[7], (unsigned)h[8], (unsigned)h[9], (unsigned)h[10], (unsigned)h[11], (unsigned)h[12], (unsigned)h[13], (unsigned)h[14]);
            fprintf(stderr, "share: back %u handed %u held midi %u out %u cut %u\n", (unsigned)h[0], (unsigned)h[1],
                    (unsigned)h[2], (unsigned)h[3], (unsigned)h[4]);
            assert(h[0] == UHA_BACK && h[1] >= 495u);   /* every frame handed to the keys */
            assert(h[5u + UHA_BACK + 1u] >= 495u);      /* (the model answers at once: the audio asked at the take-back
                                                         * comes in at the next call) */
            usb_host_audio_share(0, h);                 /* 0: never handed; the audio goes on */
            in0 = iso_pkts;
            run_ms(100);
            assert(h[0] == 0 && iso_pkts - in0 >= 99u);
            usb_host_audio_share(UHA_BACK, h);
        }
        {                                               /* a Launchpad's mode change: a burst of LED messages to the keys
                                                         * while the synth streams (cue19 on hw: it took seconds) */
            uint32_t q = 0, t, o[15], w0 = wire_n;
            in0 = iso_pkts;
            for (t = 0; t < 200u && (q < 200u || wire_n - w0 < q); t++) {   /* (refilled as room comes, as the app's
                                                         * Launchpad page does from the main loop) */
                while (q < 200u && usb_host_tx_dev(k, 0x00337F90u | (q & 0x3Fu) << 16 | 0x09u))
                    q++;
                run_ms(1);
            }
            usb_host_dev_outs(k, o);
            fprintf(stderr, "burst: %u queued, all out in %u ms (%u OUT packets), audio %u packets meanwhile\n", (unsigned)q,
                    (unsigned)t, (unsigned)o[0], (unsigned)(iso_pkts - in0));
            assert(q == 200u && wire_n - w0 == q && t <= 40u && iso_pkts - in0 >= t - 1u);   /* the audio every frame */
        }
    }
#endif
    check_faddr = isr_in_waits = 0;
    usb_host_switch(0);
    usb_host_task(fm1_ms);
    puts("USB host, two devices behind a hub: both found, turns on one FADDR, input apart, output routed: OK");
}
#if FELUCCA_USB_HOST_MSC
/* A drive preferred (usb_host_prefer) and none behind the hub: the first MIDI device runs, and the one the first scan
 * probed and left (its change bit already read: uh.hub_left) joins it. A drive there: it runs alone, no MIDI device
 * joins it. */
static void test_two_devices_drive_preferred(void)
{
    uint32_t i;
    connect(HUB);
    dev[HUB].port_dev[1] = 0;
    dev[HUB].port_dev[2] = SYN + 1;
    usb_host_prefer(UH_DEV_MSC);
    check_faddr = isr_in_waits = 1;                     /* (the ISR runs in the main loop's waits: uh_hold) */
    host_on();
    assert(enumerate() && !uh.msc && uh.hub_left);
    for (i = 0; i < 2500 && !(usb_host_dev_up(0) && usb_host_dev_up(1)); i++)
        run_ms(20);                                     /* (with the synth's audio in, a hub port every 10 s) */
    assert(usb_host_dev_up(0) && usb_host_dev_up(1) && !uh.hub_left && uh_d[0].dev != uh_d[1].dev);
    usb_host_switch(0);
    usb_host_task(fm1_ms);
    connect(HUB);
    dev[HUB].port_dev[1] = SYN + 1;
    dev[HUB].port_dev[2] = STICK + 1;
    check_faddr = isr_in_waits = 1;
    host_on();
    assert(enumerate() && uh.msg == UH_MSG_MSC && usb_msc_ready() && uh_d[0].dev == dev[STICK].addr);
    run_ms(400);
    assert(usb_msc_ready() && !usb_host_dev_up(0) && !usb_host_dev_up(1));
    usb_host_switch(0);
    usb_host_task(fm1_ms);
    check_faddr = isr_in_waits = 0;
    usb_host_prefer(UH_DEV_MIDI);
    uh.msg = 0;
    puts("USB host, two devices and a drive preferred: the MIDI device left by the scan joins, a drive runs alone: OK");
}
#endif
#endif

#if FELUCCA_USB_HOST_AUDIO
/* The synth (the Digitone II's full-speed audio interfaces) alone behind the hub: its capture alt set at enumeration,
 * one isochronous IN a ms on EP4, its 32-bit pairs into the ring as 16 bit, played at the I2S clock (32-frame blocks,
 * ~44,117.6 Hz: 44 blocks every 32 ms) for 4 s with the ring neither dry nor full once primed; unplugged, it stops */
static void test_audio_in(void)
{
    uint32_t t, b = 0, c[31];
    int32_t out[64], src[64];
    int played = 0;
    uint32_t ramp = 0;
    connect(HUB);
    dev[HUB].port_dev[1] = 0;
    dev[HUB].port_dev[3] = 0;
    dev[HUB].port_dev[2] = SYN + 1;
    str_on = 1;
    check_faddr = isr_in_waits = 1;
    host_on();
    assert(enumerate());
    for (t = 0; t < 40 && !uha.on; t++)
        run_ms(20);
    assert(uha.on && dev[SYN].alt == 1 && uha.sub == 4 && uha.ch == 2 && uha.pend.ep == 3 && uha.pend.mps == 392);
#if UHO_ON
    assert(uho.on && dev[SYN].out_alt == 1 && uho.sub == 4 && uho.ch == 2 && uho.pend.ep == 3);   /* its playback too */
#else
    assert(!uho.on && dev[SYN].out_alt == 0);          /* (its playback off: UHO_ON 0) */
#endif
    out[0] = 12345;
    assert(usb_host_audio_play(out, 32, 4096) && (uha_w - uha_r >= UHA_TGT || out[0] == 12345));   /* priming: the
                                                         * FM-1's own sound as it was */
    iso_pkts = iso_out_pkts = iso_out_bad = iso_out_frames = iso_out_steps = iso_out_back = 0;
    uho.pkts = uho.dry = uho.overruns = uho.busy = 0;
    uha.pkts = uha.errs = uha.overruns = uha.underruns = uha.stale = uha.plays = 0;   /* (from here: the earlier
                                                         * tests' and the ring's fill before the first play left out) */
    for (t = 0; t < 4000; t++) {
        run_ms(1);
        for (; b * 32u < (t + 1u) * 44u; b++) {          /* (44 blocks of 32 every 32 ms: 44,000 Hz, the servo's work) */
            int r;
            for (uint32_t k = 0; k < 32u; k++, ramp++) {   /* the FM-1's own sound: a slow ramp, R = -L (16 bit << 8) */
                const int32_t v = (int32_t)(ramp & 0x3FFFu) << 8;
                src[2u * k] = v, src[2u * k + 1u] = -v;
            }
            usb_host_audio_out_put(src, 32);
            memset(out, 0, sizeof out);                 /* (the FM-1 silent: the block is the cue alone, mixed in) */
            r = usb_host_audio_play(out, 32, 4096);
            if (r && played && t > 100) {               /* the ramp, resampled: rising ~1.09 a frame, L = -R */
                int32_t d = out[2] - out[0];
                assert(out[1] == -out[0] || out[0] == 0);
                assert((d > 200 && d < 360) || out[0] > (0x3F00 << 8) || out[2] < (0x100 << 8));
            }
            played |= r;
        }
    }
    usb_host_audio_counts(c);
    fprintf(stderr, "audio in: pkts %u errs %u over %u under %u stale %u plays %u\n", (unsigned)c[1], (unsigned)c[3],
            (unsigned)c[5], (unsigned)c[6], (unsigned)c[8], (unsigned)c[9]);
    assert(iso_pkts > 3900 && c[1] > 3900 && !c[3] && !c[5] && !c[8] && c[9] > 5000);
    assert(c[16] == 0 && c[17] == 0);                   /* nothing written past the packet's 400 B */
    assert(c[20] > 0 && c[23] > 3900 && c[24] == 0 && c[25] == 0);   /* the ramp's level; every packet at the receive
                                                         * address (the model's DMA) */
    {                                                   /* inside the render: never while the main loop holds the bus */
        const uint32_t n0 = uha.nested, r0 = uha.req;
        uh.hold = 1;
        usb_host_audio_nested();
        assert(uha.nested == n0 && uha.req == r0);
        uh.hold = 0;
        usb_host_audio_nested();
        assert(uha.nested == n0 + 1u);
    }
    assert(c[6] == 0 && c[10] == 0 && !c[12] && !c[13]);   /* never ran dry once primed; the frame number always
                                                         * moved; 48 frames a packet */
    assert(c[11] >= 990 && c[11] <= 1010);              /* the model's 1000 frames a second, measured */
#if UHO_ON
    fprintf(stderr, "audio out: pkts %u bad %u frames %u dry %u over %u busy %u up %u down %u\n", (unsigned)iso_out_pkts,
            (unsigned)iso_out_bad, (unsigned)iso_out_frames, (unsigned)uho.dry, (unsigned)uho.overruns,
            (unsigned)uho.busy, (unsigned)iso_out_steps, (unsigned)iso_out_back);
    assert(iso_out_pkts > 3900 && !iso_out_bad && !uho.overruns && !uho.busy);   /* a packet every frame */
    assert(iso_out_frames >= 48u * iso_out_pkts && iso_out_frames <= 49u * iso_out_pkts);
    assert(uho.dry <= 1u);                              /* (once at most: priming) */
    assert(iso_out_back <= 24u && iso_out_steps > 150000u);   /* the ramp, rising frame after frame (a wrap each 16384
                                                         * source frames: ~11 in 4 s, two falls each, the interpolated
                                                         * frame across it and the next) */
#endif
    {                                                   /* errors end the session with the synth still there: it is told
                                                         * (alternate 0) before the bus is reset, then found again */
        uint32_t q = uha.quiet_ok;
        for (t = 0; t < UH_MAX_ERRORS + 2u && uh.run; t++) { regs[uha.i + 1u][20] = 4; usb_poll(); }
        assert(!uh.run && uh.fault);
        usb_host_task(fm1_ms);
        assert(!uha.on && !uho.on && dev[SYN].alt == 0 && dev[SYN].out_alt == 0 && uha.quiet_ok == q + 1u);
        for (t = 0; t < 100 && !uha.on; t++)
            run_ms(20);
        assert(uha.on && dev[SYN].alt == 1);
    }
    dev[HUB].port_dev[2] = 0;                           /* unplugged: the session ends, the audio with it */
    dev[HUB].port_en[2] = 0;
    dev[HUB].port_chg[2] |= 1;
    dev[SYN].present = 0;
    for (t = 0; t < UH_MAX_ERRORS + 2u; t++) { regs[uha.i + 1u][20] = 4; usb_poll(); }
    usb_host_switch(0);
    usb_host_task(fm1_ms);
    out[0] = 12345;
    assert(!uha.on && !usb_host_audio_play(out, 32, 4096) && out[0] == 12345);   /* not streaming: the block untouched */
    dev[SYN].present = 1;
    dev[HUB].port_dev[2] = SYN + 1;
    check_faddr = isr_in_waits = 0;
    printf("USB host audio in: the synth's capture at 48 kHz, %u packets, played at the I2S clock 4 s, no gap: OK\n",
           (unsigned)c[1]);
}
#endif

int main(void)
{
    devices_init();
    test_parse();
    test_device_mode_untouched();
#if FELUCCA_USB_HOST_MIDI && FELUCCA_USB_HOST_HUB      /* (MIDI devices, many behind a hub) */
    test_keyboard(0);
    test_keyboard(1);
#if FELUCCA_USB_HOST_RAW
    test_raw();
#endif
    test_no_midi();
    test_idle_hub(0);
    test_idle_hub(1);
    test_failed_probe();
    test_slow_device();
    test_addr_after_reset();
    test_no_frames();
    test_hub_synth_unplug();
    test_host_output(0);
    test_host_output(1);
    test_endpoint_selection();
#if FELUCCA_USB_HOST_NAME
    test_name();                                        /* (before the lifecycle test, which detaches) */
#endif
#if FELUCCA_USB_HOST_DEVS > 1
    test_two_devices();                                 /* (before the lifecycle test, which detaches) */
#if FELUCCA_USB_HOST_MSC
    test_two_devices_drive_preferred();
#endif
#endif
#if FELUCCA_USB_HOST_AUDIO
    test_audio_in();
#endif
#endif
#if FELUCCA_USB_HOST_MSC
    test_msc_parse();
#if !FELUCCA_USB_HOST_MIDI || !FELUCCA_USB_HOST_HUB
    test_drive_only();
#endif
    test_msc(0);
#if FELUCCA_USB_HOST_HUB
    test_msc(1);
#endif
#endif
#if FELUCCA_USB_HOST_MIDI
    test_mode_lifecycle();
#endif
    test_descriptors();
    puts("USB host: all OK");
    return 0;
}

#else
#if FELUCCA_UAC
/* The packets' pacing: renders of HALF_FRAMES on the FM-1's I2S clock (its crystal / 544, the crystal ppm off), late
 * by up to lag_q16 halves (Q16; audio_ahead's long renders land up to two halves late), polls at 2 kHz on the crystal,
 * an IN token a ms on the host's, which takes the packet the first poll after the last one queued. The frames sent
 * must follow the crystal's I2S frames, not the renders: within the loop's phase band over every 4 s from the start
 * (+-0.39 % for minutes was what a late render did to the old steering), corrected a frame at a time, never two
 * packets in a row (a host that follows an asynchronous device's rate closely, iOS's Camera, filled the 5..6 short
 * packets of the old steering with silence), hardly at all once the pattern's rate has the host's ms; the ring may
 * run dry only while its first renders find how late they land. Time in 1/60 GHz: a ms is 60,000,000, a crystal tick
 * (24 MHz) 2,500 */
static uint32_t pace_rand = 12345u;
static uint32_t pace_rnd(uint32_t n) { pace_rand = pace_rand * 1103515245u + 12345u; return (pace_rand >> 8) % n; }
#if UA_MC || UA_IN_PLAIN
#define UAC_PKT(p) uac_packet(p)
#else
#define UAC_PKT(p) uac_packet((uint8_t *)(p), 0)   /* (the general input: the packet as bytes, 16-bit) */
#endif
static void test_uac_pace(int r48, int32_t ppm, uint32_t lag_q16)
{
    const uint64_t MS = 60000000u, REND = 174080000u + (uint64_t)((int64_t)174080 * ppm / 1000), POLL = REND * 12000u / (HALF_FRAMES * 544u);
    uint64_t t_half = REND / 3u, t_r, t_poll = 0, t_in = MS / 3u, made = 0, sent = 0, t0 = 0, sent0 = 0;
    uint32_t pkts = 0, adj_prev = 0, adjs = 0, adjs_late = 0, runs = 0, lo_n = 99, hi_n = 0, base = r48 ? 48u : 44u;
    uint32_t under0 = 0, over0 = 0, q = 0, n_q = 0, win = 0;
    int64_t worst = 0;
    static int32_t out[2u * HALF_FRAMES];
    static uint32_t pk[(UAC_MAXP + 3u) / 4u];
    if (UA_PRIME + (uint64_t)HALF_FRAMES * lag_q16 / 65536u + HALF_FRAMES + UA_MAXF > UA_N) {
        printf("USB audio pacing, renders up to %.1f halves late: not for a %u-frame ring\n", lag_q16 / 65536.0,
               (unsigned)UA_N);                         /* (FELUCCA_UAC_CH's smallest: FELUCCA_UAC_RING_FRAMES) */
        return;
    }
    memset(&uac, 0, sizeof uac);
    pace_t = 0;
    pace_tick_num = HALF_FRAMES * 544u;                 /* the crystal's ticks a render */
    pace_tick_den = REND;
    usb.config = 1;
    uac.alt = 1;
    uac.flowing = 1;
#if FELUCCA_UAC_48K
    uac.r48 = (uint8_t)r48;
#else
    assert(!r48);
#endif
    ua_w = ua_r = 0;
    t_r = t_half + REND * (uint64_t)pace_rnd(lag_q16 + 1u) / 65536u;
    while (pkts < 61000u) {
        uint64_t t = t_r < t_poll ? t_r : t_poll;
        t = t < t_in ? t : t_in;
        pace_t = t;
        if (t == t_r) {                                 /* the audio interrupt: a render, landing late by its lag */
            uint32_t k;
            uac_render_start();
            for (k = 0; k < 2u * HALF_FRAMES; k++)
                out[k] = 1000 << 8;
            uac_tap(out, HALF_FRAMES);
            made += HALF_FRAMES;
            t_half += REND;
            t_r = t_half + REND * (uint64_t)pace_rnd(lag_q16 + 1u) / 65536u;
            if (t_r <= t)                               /* (one after another) */
                t_r = t + 1u;
        } else if (t == t_in) {                         /* the host's IN token, once a ms: the queued packet */
            if (q) {
                uint32_t n = n_q;
                q = 0;
                if (++pkts == 1000u)                    /* a second to settle, then counted */
                    under0 = uac.underruns, over0 = uac.overruns;
                sent += n;
                if (pkts > 1000u) {
                    lo_n = n < lo_n ? n : lo_n;
                    hi_n = n > hi_n ? n : hi_n;
                }
                if (pkts % 4000u == 0u) {               /* every 4 s: the frames sent against the crystal's */
                    double want = (double)(t - t0) * (double)pace_tick_num / (double)pace_tick_den / 544.0
                                  * (r48 ? 160.0 / 147.0 : 1.0);
                    int64_t d = (int64_t)(sent - sent0) - (int64_t)(want + 0.5);
                    if (win++)
                        worst = d > worst ? d : -d > worst ? -d : worst;
                    t0 = t;
                    sent0 = sent;
                }
            }
            t_in += MS;
        } else {                                        /* a poll (2 kHz on the crystal): queue the next packet */
            if (!q) {
                uint32_t a0 = uac.adj_up + uac.adj_down, adj;
                n_q = UAC_PKT(pk);
                q = 1;
                adj = uac.adj_up + uac.adj_down - a0;
                adjs += adj;
                if (pkts > 40000u)
                    adjs_late += adj;
                runs += adj && adj_prev;
                adj_prev = adj;
            }
            t_poll += POLL;
        }
    }
    assert(uac.overruns == over0);
    assert(uac.underruns - under0 <= (lag_q16 ? 8u : 0u));   /* (a later render than any before: a hold) */
    assert(runs == 0);                                  /* never two corrected packets in a row */
    assert(lo_n >= base - 2u && hi_n <= base + 2u && hi_n <= UA_MAXF);
    assert(worst <= 2 * UA_BAND + 4);                   /* the rate: the crystal's, within the phase band */
    assert(adjs_late <= 8u);                            /* the pattern has the host's ms by then */
    {   /* the frames sent follow the frames made (at 48 kHz, x 160 / 147), within the ring */
        int64_t want = r48 ? (int64_t)(made * 160u / 147u) : (int64_t)made, d = (int64_t)sent - want;
        assert(d < (int64_t)UA_N && d > -(int64_t)UA_N);
    }
    uac.alt = 0;
    usb.config = 0;
    printf("USB audio pacing, %s, crystal %+d ppm, renders up to %.1f halves late: 60 s, %u..%u frames a packet, "
           "%u corrected (%u in the last 20 s), none in a row, the crystal's rate within %d frames every 4 s, %u held (the first second too): OK\n",
           r48 ? "48 kHz" : "44.1 kHz", (int)ppm, lag_q16 / 65536.0, (unsigned)lo_n, (unsigned)hi_n, (unsigned)adjs,
           (unsigned)adjs_late, (int)worst, (unsigned)uac.underruns);
}
#endif
#if FELUCCA_UAC && !UA_MC
/* a ring run dry: the packet holds the last frame and UA_HOLD more (the next packet starts with them), then the
 * frames go on where they stopped: none lost, none repeated but the hold */
static void test_uac_hold(void)
{
    static int32_t out[2u * HALF_FRAMES];
    static uint32_t pk[(UAC_MAXP + 3u) / 4u];
    uint32_t k, got = 0, held = 0, next = 1, i, n, prev = 0;
    memset(&uac, 0, sizeof uac);
    usb.config = 1;
    uac.alt = 1;
    uac.flowing = 1;
    ua_w = ua_r = 0;
    uac_render_start();                                 /* primed: UA_PRIME frames of silence */
    for (k = 0; k < HALF_FRAMES; k++)
        out[2u * k] = (int32_t)(k + 1u) << 8, out[2u * k + 1u] = 0;
    uac_tap(out, HALF_FRAMES);
    for (i = 0; i < 40u; i++) {                         /* the packets: past the ring's end, and two more */
        n = UAC_PKT(pk);
        for (k = 0; k < n; k++) {
            uint32_t v = pk[k] & 0xFFFFu;
            if (!v && next == 1u)
                continue;                               /* the priming's silence */
            if (v == next)
                next++, got++;
            else
                assert(v == prev), held++;              /* a hold: the last frame again */
            prev = v;
        }
    }
    assert(got == HALF_FRAMES && uac.underruns > 0u && held >= UA_HOLD);
    uac_render_start();                                 /* the next render: its frames follow at once */
    for (k = 0; k < HALF_FRAMES; k++)
        out[2u * k] = (int32_t)(HALF_FRAMES + k + 1u) << 8;
    uac_tap(out, HALF_FRAMES);
    for (i = 0; i < 2u; i++) {
        n = UAC_PKT(pk);
        for (k = 0; k < n; k++) {
            uint32_t v = pk[k] & 0xFFFFu;
            assert(v == next || (v == prev && uac.owe + n > k));   /* (the hold's rest, then the frames in order) */
            if (v == next)
                next++;
            prev = v;
        }
    }
    assert(next > HALF_FRAMES + 2u);
    uac.alt = 0;
    usb.config = 0;
    printf("USB audio: a ring run dry holds the last frame, %u frames past it, and goes on where it stopped: OK\n",
           (unsigned)UA_HOLD);
}
#endif
#if UA_MC
/* FELUCCA_UAC_CH: the stream's format and endpoint say the channels; a render's master and the app's channels come out
 * of the packets in order, frame for frame, across the ring's end and the indices' wrap (UA_WRAP) */
static void test_uac_channels(void)
{
    const uint8_t *d = CFG_DESC_PLAIN;
    uint32_t i, at = 0, fmt = 0, ep = 0, term = 0, pass, sent = 1, got = 1;   /* (frame 0 would be silence) */
    while (at < sizeof CFG_DESC_PLAIN) {
        const uint8_t *x = d + at;
        if (x[1] == 0x24 && x[2] == 2 && x[0] == 12 && x[3] == 1)
            term = x[7];
        if (x[1] == 0x24 && x[2] == 2 && x[0] == 11 && !fmt)
            fmt = x[4], assert(x[5] == 2 && x[6] == 16 && x[7] == 1 && (x[8] | x[9] << 8 | x[10] << 16) == 44100u);
        if (x[1] == 5 && x[2] == 0x84)
            ep = (uint32_t)(x[4] | x[5] << 8);
        at += x[0];
    }
    assert(term == FELUCCA_UAC_CH && fmt == FELUCCA_UAC_CH && ep == 46u * 2u * FELUCCA_UAC_CH && ep <= 1023u);
    assert(UA_N % HALF_FRAMES == 0 && UA_WRAP % UA_N == 0);
    usb.config = 1;
    uac.alt = 1;
    uac.flowing = 1;
    uac.go = 0;
    ua_w = ua_r = UA_WRAP - 3u * UA_N - 17u;            /* near the indices' wrap: they pass it below */
    for (pass = 0; pass < 40u; pass++) {
        static int32_t out[2u * HALF_FRAMES];
        static int16_t pk[(UAC_MAXP + 3u) / 2u];
        uint32_t k, run, c;
        uac_render_start();
        assert(uac.feed);
        for (k = 0; k < HALF_FRAMES; k++, sent++) {     /* frame f: master f, -f; channel c: f * c */
            int16_t *p = uac_ch_frame(k, &run);
            if (!run || !p)
                assert(0);
            for (c = 2; c < FELUCCA_UAC_CH; c++)
                p[c - 2u] = (int16_t)(p[c - 2u] + (int16_t)((sent & 0xFFFu) * c));
            out[2u * k] = (int32_t)(sent & 0x7FFFu) << 8;
            out[2u * k + 1u] = -((int32_t)(sent & 0x7FFFu) << 8);
        }
        uac_tap(out, HALF_FRAMES);
        while (ua_fill(ua_w, ua_r) >= 50u) {            /* the packets while the ring holds one */
            uint32_t n = uac_packet((uint32_t *)pk);
            for (i = 0; i < n; i++) {
                const int16_t *f = pk + i * FELUCCA_UAC_CH;
                if (f[0] == 0 && f[1] == 0 && f[2] == 0 && got == 1)
                    continue;                           /* the priming's silence */
                assert(f[0] == (int16_t)(got & 0x7FFFu) && f[1] == (int16_t)-(int32_t)(got & 0x7FFFu));
                for (c = 2; c < FELUCCA_UAC_CH; c++)
                    assert(f[c] == (int16_t)((got & 0xFFFu) * c));
                got++;
            }
        }
    }
    assert(got > 20u * HALF_FRAMES && ua_w < 8192u && !uac.underruns && !uac.overruns);
    uac.alt = 0;
    usb.config = 0;
    printf("USB audio, %u channels: the format, a %u-byte endpoint, %u frames through a %u-frame ring and the wrap: OK\n",
           (unsigned)FELUCCA_UAC_CH, (unsigned)ep, (unsigned)got, (unsigned)UA_N);
}
#endif
int main(void)
{
    test_descriptors();
#if UA_MC
    test_uac_channels();
#endif
#if FELUCCA_UAC
    {
        static const int32_t PPM[3] = {0, 200, -200};
#if !UA_MC
        test_uac_hold();
#endif
        static const uint32_t LAG[3] = {0, 13107u, 117965u};   /* renders on time, up to 0.2 and 1.8 halves late */
        int i, j;
        for (i = 0; i < 3; i++)
            for (j = 0; j < 3; j++) {
                test_uac_pace(0, PPM[i], LAG[j]);
#if FELUCCA_UAC_48K
                test_uac_pace(1, PPM[i], LAG[j]);
#endif
            }
    }
#endif
    usb_start();
    assert(usb.up && !usb.config);
    usb.config = 1;
    assert(midi_out_try(0x643c9009u));
    assert(midi_out_room() == MQ - 1u);
    {   /* a SysEx whose bytes come one a packet (CIN 0xF), as macOS sends some inside a long frame: taken as SysEx
         * (here the update key, F0 22 24 35 7D F7); a note's status alone in CIN 0xF outside a SysEx is not */
        static const uint8_t KEY[6] = {0xF0, 0x22, 0x24, 0x35, 0x7D, 0xF7};
        uint32_t k, w = mi_w;
        midi_in_event(0x0Fu | 0x90u << 8);
        assert(!usb.sx_on && mi_w == w);
        midi_in_event(0x04u | 0xF0u << 8 | 0x22u << 16 | 0x24u << 24);   /* (F0 22 24 in one packet, the rest alone) */
        for (k = 3; k < 6u; k++)
            midi_in_event(0x0Fu | (uint32_t)KEY[k] << 8);
        assert(usb.uboot_req && !usb.sx_on);
        usb.uboot_req = 0;
        for (k = 0; k < 6u; k++)                          /* (every byte alone) */
            midi_in_event(0x0Fu | (uint32_t)KEY[k] << 8);
        assert(usb.uboot_req);
        usb.uboot_req = 0;
    }
    {   /* FELUCCA_SYSEX_BYTE sees every byte of a SysEx, F0 and F7 too, in the order they came */
        static const uint8_t SX[5] = {0xF0, 0x7D, 0x01, 0x02, 0xF7};
        sx_seen_n = 0;
        midi_in_event(0x04u | 0xF0u << 8 | 0x7Du << 16 | 0x01u << 24);
        midi_in_event(0x06u | 0x02u << 8 | 0xF7u << 16);
        assert(sx_seen_n == 5u && memcmp(sx_seen, SX, 5u) == 0);
    }
    {   /* a SETUP that came while the STALL before it was still unserviced: answered in the same pass (felucca-bsp#28;
         * the interrupt that brought the poll was its, and no other comes) */
        static const uint8_t SET_ADDR[8] = {0x00, 0x05, 9, 0, 0, 0, 0, 0};
        uint32_t n = usb.setups;
        memcpy(ep0buf, SET_ADDR, 8);
        usb.e0_tx = 0;
        sie_wr(S_INDEX, 0);
        csr0_rx_kept = 1;
        regs[0][17] = 0x05;                             /* SentStall + RxPktRdy */
        ep0_service();
        csr0_rx_kept = 0;
        assert(usb.setups == n + 1u && regs[0][17] == 0x48 && usb.has_pend_addr && usb.pend_addr == 9);
        usb.has_pend_addr = 0;
        regs[0][17] = 0x04;                             /* SentStall alone: cleared, nothing taken */
        ep0_service();
        assert(usb.setups == n + 1u && !regs[0][17]);
    }
    usb_detach();
    usb_retry(5000u);
    assert(!usb.up);
    puts("USB device-only/loader: startup, MIDI output, the SysEx byte hook, a SETUP behind a STALL and detach: OK");
    return 0;
}
#endif
