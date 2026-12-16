/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 Kerem Kilic (Ellic Studio)
 * Copyright (C) 2026 Adrien Tibi (Recursive Field Instruments)
 * Ported from Melodee; source revisions and MPL permission: see NOTICE. */
/* USB host: what the host reads from an attached device, with no register access (usb_host.c uses it; the host
 * tests include it alone).
 *   uh_parse_midi   a configuration descriptor -> the first MIDI 1.0 streaming alternate setting with usable
 *                   IN and/or OUT endpoints (an output-only synth is usable too)
 *   uh_parse_audio_in / _out   the first usable isochronous audio stream, to the host / from it
 *   uh_midi_ok      one USB-MIDI event packet -> 1 when it is a channel message or a clock / transport byte
 *   uh_parse_msc    a configuration descriptor -> a bulk-only mass-storage interface and its two bulk endpoints
 *                   (FELUCCA_USB_HOST_MSC; after MDJ's, see NOTICE) */
#pragma once
#include <stdint.h>
#ifndef FELUCCA_USB_HOST_MSC
#define FELUCCA_USB_HOST_MSC 0                          /* the mass-storage class (usb_host.c) */
#endif

typedef struct {
    uint8_t found;               /* a usable endpoint of a MIDI streaming interface was found */
    uint8_t cfg;                 /* bConfigurationValue */
    uint8_t iface, alt;          /* its interface and alternate setting */
    uint8_t in_ep;               /* endpoint number (without the direction bit) */
    uint8_t in_type;             /* 2 bulk, 3 interrupt */
    uint8_t in_interval;         /* bInterval (interrupt only) */
    uint16_t in_mps;
    uint8_t out_ep;              /* the OUT endpoint of the same interface, 0 = none */
    uint8_t out_type, out_interval;
    uint16_t out_mps;
} uh_midi_t;

/* d / len: the configuration descriptor as read (possibly cut short: a descriptor that does not fit is ignored) */
static int uh_parse_midi(const uint8_t *d, uint32_t len, uh_midi_t *m)
{
    uint32_t i = 0;
    uint8_t cfg = 0, in_midi = 0;
    *m = (uh_midi_t){0};
    while (i + 2u <= len) {
        uint32_t l = d[i];
        if (l < 2u || i + l > len)
            break;
        if (d[i + 1] == 2u && l >= 9u) {
            cfg = d[i + 5];
        } else if (d[i + 1] == 4u && l >= 9u) {
            if (m->found) break;                        /* never combine interfaces or alternate settings */
            m->cfg = cfg;
            m->iface = d[i + 2];
            m->alt = d[i + 3];
            in_midi = d[i + 5] == 1u && d[i + 6] == 3u && d[i + 7] == 0u;
        } else if (d[i + 1] == 5u && l >= 7u && in_midi) {
            uint8_t ea = d[i + 2], type = d[i + 3] & 3u;
            uint16_t mps = (uint16_t)(d[i + 4] | d[i + 5] << 8);
            /* A bulk endpoint declaring a high-speed size (128..512) at full speed: 64 (the most a full-speed bulk
             * packet holds on the wire). Elektron's Digitone II answers a full-speed host with its high-speed
             * descriptor (512) and stalls the device qualifier: "NO MIDI" before (the user, 2026-11-09) */
            if (type == 2u && (mps == 128u || mps == 256u || mps == 512u))
                mps = 64u;
            /* Full-speed USB-MIDI 1.0 events are four bytes. The buffers hold at most 64 bytes. */
            if ((ea & 15u) && !(ea & 0x70u) && mps >= 4u && mps <= 64u &&
                ((type == 2u && (mps == 8u || mps == 16u || mps == 32u || mps == 64u)) ||
                 (type == 3u && d[i + 6]))) {
                if ((ea & 0x80u) && !m->in_ep) {
                    m->found = 1;
                    m->in_ep = ea & 0x0Fu;
                    m->in_type = type;
                    m->in_interval = d[i + 6];
                    m->in_mps = mps;
                } else if (!(ea & 0x80u) && !m->out_ep) {
                    m->found = 1;
                    m->out_ep = ea & 0x0Fu;
                    m->out_type = type;
                    m->out_interval = d[i + 6];
                    m->out_mps = mps & ~3u;          /* send whole event packets only */
                }
            }
        }
        i += l;
    }
    return m->found;
}

/* an audio streaming interface's alternate setting with an isochronous IN data endpoint (a device's audio to the host:
 * a Digitone II's 0x83 at full speed, 48 kHz, 2 x 32 bit, its IF2 alt 1) */
typedef struct {
    uint8_t found;
    uint8_t iface, alt, ep;      /* the interface, its alternate setting, the endpoint number (no direction bit) */
    uint8_t sub, ch;             /* bytes a sample (2, 3 or 4) and channels (1 or 2) */
    uint16_t mps;
} uh_audio_t;

/* d / len: a configuration descriptor as read; 1 with the first usable alternate setting whose isochronous data
 * endpoint goes the way asked (in: to the host; else from it). UAC 1 or 2; a feedback endpoint, a sample size or
 * channel count it cannot take: not usable */
static int uh_parse_audio(const uint8_t *d, uint32_t len, uh_audio_t *a, int in)
{
    uint32_t i = 0;
    uint8_t as = 0, uac2 = 0, iface = 0, alt = 0, sub = 0, ch = 0;
    *a = (uh_audio_t){0};
    while (i + 2u <= len) {
        uint32_t l = d[i];
        if (l < 2u || i + l > len)
            break;
        if (d[i + 1] == 4u && l >= 9u) {                /* an interface: audio streaming (class 1, subclass 2)? */
            as = d[i + 5] == 1u && d[i + 6] == 2u;
            uac2 = d[i + 7] == 0x20u;
            iface = d[i + 2], alt = d[i + 3], sub = ch = 0;
        } else if (as && d[i + 1] == 0x24u && l >= 6u) {
            if (d[i + 2] == 1u && uac2 && l >= 11u)
                ch = d[i + 10];                         /* UAC2 AS general: bNrChannels */
            else if (d[i + 2] == 2u && uac2)
                sub = d[i + 4];                         /* UAC2 format type I: bSubslotSize */
            else if (d[i + 2] == 2u && l >= 7u)
                ch = d[i + 4], sub = d[i + 5];          /* UAC1 format type I: bNrChannels, bSubframeSize */
        } else if (as && d[i + 1] == 5u && l >= 7u) {
            uint8_t ea = d[i + 2], at = d[i + 3];
            uint16_t mps = (uint16_t)(d[i + 4] | (d[i + 5] & 7u) << 8);
            if (!(ea & 0x80u) == !in && (at & 3u) == 1u && ((at >> 4) & 3u) != 1u && (ea & 15u) && sub >= 2u && sub <= 4u &&
                ch >= 1u && ch <= 2u && mps >= (uint16_t)(sub * ch)) {
                a->found = 1;
                a->iface = iface, a->alt = alt, a->ep = ea & 15u;
                a->sub = sub, a->ch = ch, a->mps = mps;
                return 1;
            }
        }
        i += l;
    }
    return 0;
}

static int uh_parse_audio_in(const uint8_t *d, uint32_t len, uh_audio_t *a) { return uh_parse_audio(d, len, a, 1); }
static int uh_parse_audio_out(const uint8_t *d, uint32_t len, uh_audio_t *a) { return uh_parse_audio(d, len, a, 0); }

/* A USB-MIDI event packet: cable / CIN, then the MIDI bytes. Channel messages (CIN 8..E whose status matches)
 * and the one-byte clock, start, continue and stop are passed on; SysEx and everything else is not: a
 * controller has no business with the SysEx commands (update, editor) that usb.c's own parser answers. The
 * cable number is dropped. Returns the packet to enqueue, or 0. */
static uint32_t uh_midi_ok(uint32_t pkt)
{
    uint32_t cin = pkt & 15u, st = (pkt >> 8) & 0xFFu;
    pkt &= ~0xF0u;
    if (cin == 0xFu)
        return st == 0xF8u || st == 0xFAu || st == 0xFBu || st == 0xFCu ? pkt : 0u;
    if (cin >= 8u && cin <= 0xEu && (st >> 4) == cin && !((pkt >> 16) & 0x80u) &&
        ((cin == 0xCu || cin == 0xDu) || !(pkt & 0x80000000u)))
        return pkt;
    return 0u;
}

#if FELUCCA_USB_HOST_MSC
typedef struct {
    uint8_t found;               /* a bulk-only mass-storage interface with both bulk endpoints */
    uint8_t cfg;                 /* bConfigurationValue */
    uint8_t iface;               /* its interface number (alternate setting 0: BOT has no other) */
    uint8_t in_ep, out_ep;       /* bulk endpoint numbers (without the direction bit) */
} uh_msc_t;

/* A USB stick's or card reader's interface: class 8 (mass storage), subclass 6 (SCSI transparent command set),
 * protocol 0x50 (bulk-only transport), alternate setting 0, a bulk IN and a bulk OUT endpoint of 64 bytes (full
 * speed's bulk packet). Anything else is not found: UAS (protocol 0x62), other command sets, interrupt pairs.
 * d / len: the descriptor as read, possibly cut short (a descriptor that does not fit is ignored). */
static int uh_parse_msc(const uint8_t *d, uint32_t len, uh_msc_t *m)
{
    uint32_t i = 0;
    uint8_t cfg = 0, msc = 0;
    *m = (uh_msc_t){0};
    while (i + 2u <= len) {
        uint32_t l = d[i];
        if (l < 2u || i + l > len)
            break;
        if (d[i + 1] == 2u && l >= 9u) {
            cfg = d[i + 5];
        } else if (d[i + 1] == 4u && l >= 9u) {
            if (m->found)
                break;                                  /* never combine interfaces */
            m->cfg = cfg;
            m->iface = d[i + 2];
            m->in_ep = m->out_ep = 0;
            msc = d[i + 3] == 0u && d[i + 5] == 8u && d[i + 6] == 6u && d[i + 7] == 0x50u;
        } else if (d[i + 1] == 5u && l >= 7u && msc) {
            uint8_t ea = d[i + 2], type = d[i + 3] & 3u;
            uint16_t mps = (uint16_t)(d[i + 4] | d[i + 5] << 8);
            if ((ea & 15u) && !(ea & 0x70u) && type == 2u && mps == 64u) {
                if ((ea & 0x80u) && !m->in_ep)
                    m->in_ep = ea & 0x0Fu;
                else if (!(ea & 0x80u) && !m->out_ep)
                    m->out_ep = ea & 0x0Fu;
                m->found = m->in_ep && m->out_ep;
            }
        }
        i += l;
    }
    return m->found;
}
#endif
