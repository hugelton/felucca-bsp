/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 Kerem Kilic (Ellic Studio)
 * Copyright (C) 2026 Adrien Tibi (Recursive Field Instruments)
 * Ported from Melodee; source revisions and MPL permission: see NOTICE. */
/* USB MIDI host on USB0 (FELUCCA_USB_HOST), included by usb.c after the SIE helpers and ep1_take.
 *
 * The port is either the computer-facing device (usb.c) or, when usb_host_switch(1) is called, the host of a class
 * compliant USB-MIDI controller, alone or behind a hub. The initial state is always device mode, so
 * the update paths always work. Switching happens in the main loop (usb_host_task); usb.up is 0 while the port is a host.
 *
 *   main loop (usb_host_task)   waits for a device, resets the bus, and enumerates it with blocking EP0 transfers
 *                         (hub: powers the ports, resets those with something on them, and tries each device
 *                         until one has a USB-MIDI streaming interface). Failed direct probes wait for unplug;
 *                         idle hubs are polled for downstream connection changes. The ISR does nothing until uh.run.
 *   TIMER5 (uh_poll)      once uh.run is 1 the SIE is the ISR's alone: optional IN and OUT endpoints share host
 *                         EP1 in separate directions. IN is asked for a packet (ReqPkt), read when RxPktRdy, and its channel / clock events
 *                         go to the same ring as USB and TRS MIDI (source 1). A stall or a run of errors sets
 *                         uh.fault; the main loop then resets the bus and looks for a device again.
 *
 * Two devices (FELUCCA_USB_HOST_DEVS 2): device i uses host EP(i + 1). USB0 has one function address (FADDR) for every
 * endpoint, so the devices take TURNS: a turn writes FADDR, sends the device's waiting OUT packet and asks one IN packet;
 * it ends when nothing of it is outstanding (the OUT ACKed, the IN answered or ended by the bulk NAK limit, UH_NAK_LIMIT
 * frames of NAK), and the other device's turn starts. FADDR is written only between turns. With one device running the
 * turns are its own. While a device runs, the main loop keeps polling the hub for the second: it asks the ISR to hold
 * (uh.hold: the turn in progress ends, the ISR leaves the SIE), makes its EP0 transfers, and lets it go (uh.fresh: the
 * next poll starts a turn, rewriting FADDR). A turn that outlives UH_TURN_MS with its IN request still pending (a NAK
 * limit the controller does not keep) is ended by clearing ReqPkt and counted (`stuck`).
 *
 * Register sequences follow the AC79 SDK's USB0 host code (usb_h_sie_init, usb_h_chirp_and_reset, usb0_h_ep_read,
 * usb_ctlXfer): EP0 data moves through ep0buf / EP0_CNT as in the device driver, the target is FADDR (USB0 has no
 * per-endpoint function address), RXMAXP is 0xFF as everywhere in this firmware. Not driven: VBUS (the port
 * needs outside power, e.g. a powered hub), low-speed devices. OUT drains the existing MIDI output queue only
 * after the target ACKs; no SysEx/editor traffic is sent to attached devices.
 * Host OUT has SIE-model coverage; physical validation of this port is pending: see docs/USB_HOST.md.
 *
 * FELUCCA_USB_HOST_MSC=1 (off by default) adds the mass-storage class: a device with no MIDI interface is probed for a
 * bulk-only one (a USB stick, a card reader: uh_parse_msc), configured, and its two bulk endpoints become host EP1's
 * halves (UH_MSG_MSC). That session belongs to the MAIN LOOP: usb_msc_* below send the commands and move the packets,
 * and the 2 kHz poll only watches the cable for it. The class's commands (SCSI) are the caller's. The device detection
 * and the transport after MDJ's (see NOTICE); the packet calls that do not wait (usb_msc_rx_req / _rx_poll) are new. */
#if FELUCCA_USB_HOST
#include "usb_host_desc.h"
#ifndef FELUCCA_USB_HOST_HUB
#define FELUCCA_USB_HOST_HUB 1                          /* 0: no devices behind a hub (its probe and port polling left out) */
#endif
#ifndef FELUCCA_USB_HOST_MIDI
#define FELUCCA_USB_HOST_MIDI 1                         /* 0: no USB-MIDI devices (a firmware that wants only a drive,
                                                         * FELUCCA_USB_HOST_MSC): their probe, endpoints and poll left out */
#endif

enum { S_DEVCTL = 15, S_TXTYPE = 24, S_TXINTERVAL = 25, S_RXTYPE = 26, S_RXINTERVAL = 27 };
enum { UH_MSG_NONE, UH_MSG_ON, UH_MSG_OFF, UH_MSG_MIDI, UH_MSG_NOMIDI, UH_MSG_LOW, UH_MSG_LOST, UH_MSG_MSC };
enum { UH_DEV_NONE, UH_DEV_MIDI, UH_DEV_MSC };           /* what uh_probe found and configured */
/* the kind a hub's scan takes first (usb_host_prefer): one device runs at a time, so with a MIDI device and a drive on
 * one hub, this one; none of it there, the first the host can run. MIDI unless the application says otherwise */
static uint8_t uh_prefer = UH_DEV_MIDI;
#if FELUCCA_USB_HOST_MSC
static void usb_host_prefer(uint32_t cls) { uh_prefer = (uint8_t)cls; }
#endif
#define UH_FIRST_ADDR 1u
#define UH_MAX_ERRORS 16u
#define UH_ROOT_TRIES 5u                                /* resets of a device that does not answer at all (uh_connect) */
#define UH_DEVS FELUCCA_USB_HOST_DEVS
#define UH_NAK_LIMIT 2u                                 /* two devices: a bulk IN ends after this many frames of NAK */
#define UH_TURN_MS 1u                                   /* two devices: a pending IN request is cut after this long (8 ms made
                                                         * a Launchpad beside a Digitone laggy: read every ~16 ms, 2026-12-04) */
#define UH_TXQ 32u                                      /* two devices: a device's own output ring (a power of two) */

/* Raw input (usb_host_raw): the device's USB-MIDI event packets as they come, every cable, SysEx too, for an application
 * that speaks to the device itself (a Launchpad's pads and its Programmer-mode answer); they then do not reach the MIDI
 * input ring. One writer (uh_poll, TIMER5), one reader (the main loop, usb_host_rx): nothing is masked. Empty packets
 * (CIN 0, a device's padding) are left out. A full ring keeps the USB packet in the endpoint until there is room. */
#ifndef FELUCCA_USB_HOST_RAW
#define FELUCCA_USB_HOST_RAW 1                          /* 0: no raw input (its ring's 256 B of RAM per device): usb_host_rx never has a packet */
#endif
#define UH_RAW_N 64u                                    /* a power of two */

typedef struct {                                        /* one device's MIDI endpoints (host EP(i + 1)) */
    uint8_t dev;                                        /* its address */
    volatile uint8_t run;                               /* TIMER5 polls its endpoints */
    uint8_t in_ep, out_mps, tx_count, tx_errors;
    uint8_t in_type;                                    /* its IN's transfer type (RXTYPE's, with in_ep) */
    volatile uint8_t errors;
    uint32_t tx_ms;
    volatile uint32_t pkts, events;
    volatile uint32_t outs, out_retries;                /* OUT packets ACKed; resent after a NAK limit / an error */
    volatile uint32_t ev_on, ev_off, cc_on, cc_off;
    volatile uint32_t rx_empty, rx_zero, rx_data, rx_last_n, rx_last0, rx_last1;
    volatile uint32_t foreign, park_errs;               /* packets taken with FADDR not its address; errors its parked IN
                                                         * left (uh_cut, uh_turn) */   /* in packets: RXCOUNT 0; bytes all
                                                         * CIN 0; with an event; the last one's count and first 8 bytes
                                                         * (cue21: 205 packets from a played Launchpad, 0 events) */     /* in: notes on / off, CCs > 0 / 0 (a pad's press and release:
                                                         * unequal counts after the pads are let go = messages lost) */
#if FELUCCA_USB_HOST_RAW
    volatile uint8_t raw;                               /* 1: the application takes its packets (usb_host_raw); 2: only
                                                         * its SysEx (CIN 4..7), the rest to the MIDI input as before */
    uint32_t raw_q[UH_RAW_N];
    volatile uint32_t raw_w, raw_r;
#endif
#if UH_DEVS > 1
    uint8_t tx_own;                                     /* the packet in flight came from txq, not midi_out_q */
    uint32_t turn_ms;
    volatile uint32_t turns, naks, stuck, late;      /* late: a packet that came in as its turn's IN was cut */
    uint32_t txq[UH_TXQ];
    volatile uint32_t txq_w, txq_r;
#endif
#if FELUCCA_USB_HOST_NAME
    char name[32];
#endif
} uh_dev_t;

static uint8_t uh_rx[UH_DEVS][64 + 4] __attribute__((aligned(4)));
#if UH_DEVS > 1
static uint8_t uh_tx2[64] __attribute__((aligned(4)));  /* device 1's OUT DMA (device 0 uses usb.c's ep1tx) */
#endif
/* a configuration, cut short if longer: 512, the Digitone II's full-speed audio one is 328 B with its MIDI interface
 * last (dn2-wishes usb-fs-audio.md, 0x148); 320 cut its IN endpoint */
static uint8_t uh_cfg[512];
static uh_dev_t uh_d[UH_DEVS];                          /* (a mass-storage session uses device 0's address and EP1) */
static struct {
    uint8_t want;                                       /* requested mode (main loop) */
    uint8_t on;                                         /* the port is a host */
    volatile uint8_t run;                               /* TIMER5 owns the active MIDI endpoints */
    volatile uint8_t fault;                             /* TIMER5 -> main loop: reset the bus and look again */
    uint8_t seen, next_addr, tried;
    uint8_t found, slot;                                /* the probe's result: the address, for device `slot` */
    uint8_t hub_addr, hub_mps, hub_ports, hub_poll_port;
    uint8_t line_idle;
    uint8_t msg;                                        /* one UH_MSG_* for the application */
    uint8_t answered;                                   /* the device on the root port answered its first request (uh_connect) */
#if UH_DEVS > 1
    volatile uint8_t cur;                               /* the device whose turn it is */
    volatile uint8_t hold, held, fresh;                 /* main loop <-> TIMER5: the SIE lent to EP0 (uh_hold) */
    volatile uint8_t midi_to;                           /* the device midi_out_q goes to (usb_host_midi_to) */
    uint8_t hub_left;                                   /* hub ports the first scan found a device on and left (bit p) */
#endif
    uint32_t t_ms, retry_ms;
    uint32_t hub_poll_ms;
#if FELUCCA_USB_HOST_MSC
    volatile uint8_t msc;                               /* run is a mass-storage session: its endpoints are the main loop's */
    uint8_t msc_in, msc_out, msc_if, mps0;              /* its bulk endpoints, interface, EP0 packet size */
    uint8_t *rx_to;                                     /* usb_msc_rx_req's buffer: the packet lands here */
    uint8_t rx_bounce;                                  /* ... through uh_rx (rx_to not uh_dma_ok, or short) */
    uint8_t rx_errors;
    volatile uint8_t x_live;                            /* usb_msc_rx's transfer under way */
    int8_t x_res;                                       /* ... ended: 0, or USB_MSC_* */
    uint32_t rx_ms;                                     /* when the request was made */
    uint32_t msc_gen;                                   /* sessions started (usb_msc_session) */
#endif
} uh;
#if FELUCCA_USB_HOST_MSC
static uint32_t uh_x_left;                              /* usb_msc_rx's transfer: bytes still wanted (they go to rx_to) */
#endif

#if FELUCCA_USB_HOST_AUDIO
#if UH_DEVS > 1
static void uh_turn(uint32_t i);
static int uh_cut(uint32_t i);
static void uh_tx_poll(uh_dev_t *e, uint32_t i);
#endif
#include "usb_host_audio.h"                             /* a hosted device's audio in, on EP4 */
#if UH_DEVS > 1
#define UHA_OWNS() (uha.on && uh_d[0].run && uh_d[1].run)   /* two devices and the audio: its frame schedule switches the
                                                         * turns (uha_shared_turns), the poll never does */
#endif
#else
#define UHA_BUSY() 0
#define UHA_OWNS() 0
#endif
#ifndef UHA_OWNS
#define UHA_OWNS() 0
#endif

#if FELUCCA_USB_HOST_RAW
static void usb_host_raw_dev(uint32_t i, uint32_t on)   /* main loop: 1 raw, 2 its SysEx raw, 0 the MIDI input as
                                                         * before; what waits is dropped */
{
    uh_dev_t *e = &uh_d[i % UH_DEVS];
    if (on) {                                           /* empty the ring first: a packet the poll puts in after is kept */
        e->raw_r = e->raw_w;
        e->raw = on == 2u ? 2u : 1u;
    } else {                                            /* stop the writer first, then drop what waits */
        e->raw = 0u;
        e->raw_r = e->raw_w;
    }
}
static int usb_host_rx_dev(uint32_t i, uint32_t *pkt)   /* main loop: the oldest raw packet; 0 when none */
{
    uh_dev_t *e = &uh_d[i % UH_DEVS];
    uint32_t r = e->raw_r;
    if (r == e->raw_w)
        return 0;
    *pkt = e->raw_q[r % UH_RAW_N];
    RING_PUBLISH();                                     /* the slot read before it is given back (as plat_midi_in) */
    e->raw_r = r + 1u;
    return 1;
}
#else
static void usb_host_raw_dev(uint32_t i, uint32_t on) { (void)i; (void)on; }
static int usb_host_rx_dev(uint32_t i, uint32_t *pkt) { (void)i; (void)pkt; return 0; }
#endif
static void usb_host_raw(uint32_t on) { usb_host_raw_dev(0, on); }
static int usb_host_rx(uint32_t *pkt) { return usb_host_rx_dev(0, pkt); }

/* Main-loop request only. usb_host_task performs the actual mode transition. */
static void usb_host_switch(uint32_t on) { if (!usb.detached) uh.want = on != 0; }
static uint32_t usb_host_active(void) { return uh.on; }
static uint32_t usb_host_connected(void) { return uh.run; }
static uint32_t usb_host_dev_up(uint32_t i) { return i < UH_DEVS && uh.run && uh_d[i].run; }
static uint32_t usb_host_message(void)
{
    uint32_t msg = uh.msg;
    uh.msg = UH_MSG_NONE;
    return msg;
}

#if UH_DEVS > 1
/* main loop: midi_out_q (midi_out_try, the firmware's MIDI output) goes to device i only; the other gets nothing of it */
static void usb_host_midi_to(uint32_t i) { uh.midi_to = (uint8_t)(i % UH_DEVS); }
/* main loop: one event packet for device i alone (its own ring; a SysEx goes whole or not at all: check
 * usb_host_tx_room first). 0 = not running, or the ring full. */
static uint32_t usb_host_tx_room(uint32_t i)
{
    return usb_host_dev_up(i) ? UH_TXQ - (uh_d[i].txq_w - uh_d[i].txq_r) : 0u;
}
static int usb_host_tx_dev(uint32_t i, uint32_t pkt)
{
    uh_dev_t *e;
    if (!usb_host_tx_room(i))
        return 0;
    e = &uh_d[i];
    e->txq[e->txq_w % UH_TXQ] = pkt;
    RING_PUBLISH();
    e->txq_w++;
    return 1;
}
/* the turns' counters for a diagnostic page: turns, NAK limits reached, cut requests, packets in */
static void usb_host_dev_counts(uint32_t i, uint32_t *turns, uint32_t *naks, uint32_t *stuck, uint32_t *pkts)
{
    const uh_dev_t *e = &uh_d[i % UH_DEVS];
    *turns = e->turns;
    *naks = e->naks;
    *stuck = e->stuck;
    *pkts = e->pkts;
}
static uint32_t usb_host_dev_late(uint32_t i) { return uh_d[i % UH_DEVS].late; }
/* device i's OUT: packets ACKed, resent, MIDI events waiting in its own ring (a diagnostic) */
static void usb_host_dev_outs(uint32_t i, uint32_t c[15])
{
    const uh_dev_t *e = &uh_d[i % UH_DEVS];
    c[0] = e->outs, c[1] = e->out_retries, c[2] = e->txq_w - e->txq_r;
    c[3] = e->ev_on, c[4] = e->ev_off, c[5] = e->cc_on, c[6] = e->cc_off;
    c[7] = e->rx_empty, c[8] = e->rx_zero, c[9] = e->rx_data, c[10] = e->rx_last_n, c[11] = e->rx_last0;
    c[12] = e->rx_last1, c[13] = e->foreign, c[14] = e->park_errs;
}
#endif

#if FELUCCA_USB_HOST_NAME
/* The connected device's product string (its iProduct, in the first language it lists), ASCII: other characters
 * become '?', control characters are left out, at most UH_NAME_MAX. Empty when nothing is connected, when the device
 * has no product string or when reading it failed (the connection does not depend on it). Main loop. */
#define UH_NAME_MAX 31u
static const char *usb_host_name_dev(uint32_t i)
{
#if FELUCCA_USB_HOST_MSC
    if (!i && uh.run && uh.msc)                         /* (a drive: device 0) */
        return uh_d[0].name;
#endif
    return usb_host_dev_up(i) ? uh_d[i].name : "";
}
static const char *usb_host_name(void) { return usb_host_name_dev(0); }
#endif

/* ------------------------------------------------ main loop: control --- */
static void uh_wait(uint32_t ms)                        /* main loop only */
{
    uint32_t t = fm1_ms;
    while (fm1_ms - t < ms)
        fm1_wdt_feed();
}

/* CSR0 (host) until want_set bits are all set and want_clr are all clear: >= 0 the CSR0, < 0 a stall / error / timeout */
static int uh_csr0(uint32_t want_set, uint32_t want_clr)
{
    uint32_t t = fm1_ms, v;
    for (;;) {
        v = sie_rd(S_CSR0);
        if (v & 0x04u) {                                /* RxStall */
            sie_wr(S_CSR0, 0);
            return -2;
        }
        if (v & 0x10u) {                                /* Error: no answer */
            sie_wr(S_CSR0, 0);
            return -1;
        }
        if ((v & want_set) == want_set && !(v & want_clr))
            return (int)v;
        if (fm1_ms - t > 500u)
            return -3;
        fm1_wdt_feed();
    }
}

/* One control transfer to `addr`: SETUP, the IN data stage if any, the status stage. Bytes read, or < 0.
 * Only requests without an OUT data stage (every one used here). */
static int uh_ctl(uint8_t addr, uint8_t rt, uint8_t rq, uint16_t val, uint16_t idx, uint16_t len, uint8_t *out,
                  uint8_t mps)
{
    uint32_t got = 0, n, i;
    int r;
    sie_wr(S_FADDR, addr);
    sie_wr(S_INDEX, 0);
    ep0buf[0] = rt;
    ep0buf[1] = rq;
    ep0buf[2] = (uint8_t)val;
    ep0buf[3] = (uint8_t)(val >> 8);
    ep0buf[4] = (uint8_t)idx;
    ep0buf[5] = (uint8_t)(idx >> 8);
    ep0buf[6] = (uint8_t)len;
    ep0buf[7] = (uint8_t)(len >> 8);
    fm1_usb_ep0_send(ep0buf, 8);
    sie_wr(S_CSR0, 0x0Au);                              /* SetupPkt | TxPktRdy */
    r = uh_csr0(0, 0x02u);
    if (r < 0)
        return r;
    if (len && (rt & 0x80u)) {
        while (got < len) {
            sie_wr(S_CSR0, 0x20u);                      /* ReqPkt */
            r = uh_csr0(0x01u, 0);
            if (r < 0)
                return r;
            n = sie_rd(S_COUNT0);
            if (n > 64u)
                n = 64u;
            fm1_usb_rx_sync();
            for (i = 0; i < n && got + i < len; i++)
                out[got + i] = ep0buf[i];
            sie_wr(S_CSR0, 0);                          /* RxPktRdy done */
            got += n;
            if (n < mps)
                break;
        }
        if (got > len)
            got = len;
        sie_wr(S_CSR0, 0x42u);                          /* status: StatusPkt | TxPktRdy (zero-length OUT) */
        r = uh_csr0(0, 0x02u);
    } else {
        sie_wr(S_CSR0, 0x60u);                          /* status: StatusPkt | ReqPkt (zero-length IN) */
        r = uh_csr0(0x01u, 0);
        if (r >= 0)
            sie_wr(S_CSR0, 0);
    }
    return r < 0 ? r : (int)got;
}

#if FELUCCA_USB_HOST_NAME
static void uh_name_read(uint8_t addr, uint8_t mps, char *name)   /* main loop, after SET_CONFIGURATION */
{
    uint8_t b[2u + 2u * UH_NAME_MAX], dd[18];
    uint16_t lang = 0x0409u;
    uint32_t i, n = 0;
    int r;
    name[0] = 0;
    if (uh_ctl(addr, 0x80, 6, 0x0100, 0, 18, dd, mps) < 16 || !dd[15])   /* the device descriptor: iProduct */
        return;
    if (uh_ctl(addr, 0x80, 6, 0x0300, 0, 4, b, mps) >= 4 && b[1] == 3u)   /* string 0: the languages, the first */
        lang = (uint16_t)(b[2] | b[3] << 8);
    r = uh_ctl(addr, 0x80, 6, (uint16_t)(0x0300u | dd[15]), lang, (uint16_t)sizeof b, b, mps);
    if (r < 2 || b[1] != 3u)
        return;
    if ((uint32_t)r > b[0])
        r = b[0];
    for (i = 2; i + 1u < (uint32_t)r && n < UH_NAME_MAX; i += 2) {   /* UTF-16LE */
        uint32_t c = (uint32_t)(b[i] | b[i + 1u] << 8);
        if (c >= 0x20u)
            name[n++] = c < 0x7Fu ? (char)c : '?';
    }
    while (n && name[n - 1u] == ' ')
        n--;
    name[n] = 0;
}
#endif

/* ---------------------------------------------------- enumeration --- */
static int uh_hub_probe(uint8_t addr, uint8_t mps, uint8_t cfgval, uh_midi_t *m);

/* The device at address 0 (just reset): give it an address, read its configuration, and if it has a USB-MIDI
 * streaming interface (or, with FELUCCA_USB_HOST_MSC, a bulk-only mass-storage one) select it (uh.found = its
 * address, for device uh.slot). UH_DEV_MIDI, UH_DEV_MSC, or UH_DEV_NONE (0: including a hub below depth 0 and a
 * device that fails). */
#define UH_ADDR_TRIES 3u                                /* SET_ADDRESS tried again after a reset, at most */
static int uh_probe(uint8_t depth, uh_midi_t *m)
{
    uint8_t d8[8], mps, cls, addr = uh.next_addr++;
    uint32_t total, t;
    int r;
    r = uh_ctl(0, 0x80, 6, 0x0100, 0, 8, d8, 8);        /* GET_DESCRIPTOR(device), first 8 bytes */
    if (r < 8)
        return 0;
    uh.answered = 1;                                    /* (the root's device, or a hub port's: uh_connect, uh_hub_port_probe) */
    mps = d8[7] == 16u || d8[7] == 32u || d8[7] == 64u ? d8[7] : 8u;
    cls = d8[4];
    /* SET_ADDRESS, again after a bus reset if it goes unanswered (a root device; a hub's device: after a wait), as
     * Windows and Linux reset before it: an OXI ONE answers the first descriptor, then not SET_ADDRESS until reset */
    for (t = 0; (r = uh_ctl(0, 0x00, 5, addr, 0, 0, 0, mps)) < 0; t++) {
        if (t == UH_ADDR_TRIES)
            return 0;
        if (depth == 0u) {
            sie_wr(S_POWER, 0x08u);                     /* bus reset */
            uh_wait(50);
            sie_wr(S_POWER, 0);
        }
        uh_wait(40u << t);                              /* (the OXI: 40 ms after its reset) */
    }
    uh_wait(10);                                        /* the device settles to its new address */
    r = uh_ctl(addr, 0x80, 6, 0x0200, 0, 9, uh_cfg, mps);
    if (r < 9)
        return 0;
    total = (uint32_t)(uh_cfg[2] | uh_cfg[3] << 8);
    if (total > sizeof uh_cfg)
        total = sizeof uh_cfg;
    if (total > 9u) {
        r = uh_ctl(addr, 0x80, 6, 0x0200, 0, (uint16_t)total, uh_cfg, mps);
        if (r < 9)
            return 0;
        total = (uint32_t)r;
    }
    if (cls == 9u)                                      /* a hub */
        return FELUCCA_USB_HOST_HUB && depth == 0u ? uh_hub_probe(addr, mps, uh_cfg[5], m) : 0;
    if (!FELUCCA_USB_HOST_MIDI || !uh_parse_midi(uh_cfg, total, m)) {
#if FELUCCA_USB_HOST_MSC
        uh_msc_t ms;
        if (!uh_parse_msc(uh_cfg, total, &ms) || uh_ctl(addr, 0x00, 9, ms.cfg, 0, 0, 0, mps) < 0)
            return UH_DEV_NONE;                         /* (SET_CONFIGURATION refused) */
#if FELUCCA_USB_HOST_NAME
        uh_name_read(addr, mps, uh_d[uh.slot].name);
#endif
        uh.found = addr;
        uh.mps0 = mps;
        uh.msc_in = ms.in_ep;
        uh.msc_out = ms.out_ep;
        uh.msc_if = ms.iface;
        return UH_DEV_MSC;
#else
        return UH_DEV_NONE;
#endif
    }
    if (uh_ctl(addr, 0x00, 9, m->cfg, 0, 0, 0, mps) < 0)   /* SET_CONFIGURATION */
        return 0;
    if (m->alt && uh_ctl(addr, 0x01, 11, m->alt, m->iface, 0, 0, mps) < 0)   /* SET_INTERFACE */
        return 0;
#if FELUCCA_USB_HOST_AUDIO
    /* its audio in, streaming from SET_INTERFACE on, with another device on the bus or not: each USB frame starts with
     * its audio (uha_service), the other device's MIDI has the rest */
    if (!uha.on && uh_parse_audio_in(uh_cfg, total, &uha.pend)) {
        if (uh_ctl(addr, 0x01, 11, uha.pend.alt, uha.pend.iface, 0, 0, mps) < 0)
            uha.pend.found = 0;
        uha.pend_addr = addr;
        uha.pend_mps = mps;
        /* and its playback, if it has one: the FM-1's own sound to it (usb_host_audio_out.h) */
        if (UHO_ON && uha.pend.found && uh_parse_audio_out(uh_cfg, total, &uho.pend) &&
            uh_ctl(addr, 0x01, 11, uho.pend.alt, uho.pend.iface, 0, 0, mps) < 0)
            uho.pend.found = 0;
    }
#endif
#if FELUCCA_USB_HOST_NAME
    uh_name_read(addr, mps, uh_d[uh.slot].name);
#endif
    uh.found = addr;
    return UH_DEV_MIDI;
}

/* Probe only this downstream port; keep the hub and the other devices configured. Each port reuses its
 * address on reconnect, so repeated hot-plugs cannot exhaust the USB address space. */
/* A hub port's device: reset the port, let it recover, enumerate. One that answers nothing is reset again with a longer
 * recovery (20, 100, 200, 400 ms), as on the root port (uh_connect): the Digitone II behind a hub stayed unseen after one
 * 20 ms recovery (2026-12-04); one that answered and failed is not reset again. */
#define UH_PORT_TRIES 4u
static int uh_hub_port_reset(uint8_t p)
{
    uint8_t b[4], addr = uh.hub_addr, mps = uh.hub_mps;
    uint32_t t;
    if (uh_ctl(addr, 0x23, 3, 4, p, 0, 0, mps) < 0)    /* SET_FEATURE(PORT_RESET) */
        return 0;
    t = fm1_ms;
    for (;;) {
        if (uh_ctl(addr, 0xA3, 0, 0, p, 4, b, mps) >= 4 && (b[2] & 0x10u))   /* C_PORT_RESET */
            break;
        if (fm1_ms - t > 500u)
            return 0;
        uh_wait(10);
    }
    uh_ctl(addr, 0x23, 1, 20, p, 0, 0, mps);            /* CLEAR_FEATURE(C_PORT_RESET) */
    return uh_ctl(addr, 0xA3, 0, 0, p, 4, b, mps) >= 4 && (b[0] & 0x02u);   /* enabled? */
}
static int uh_hub_port_probe(uint8_t p, uint32_t st, uh_midi_t *m)
{
    uint32_t t;
    uint8_t root = uh.answered;                         /* (the hub's own answer, uh_connect's: kept) */
    int ok = 0;
    if (!(st & 0x0001u) || (st & 0x0200u))              /* nothing there, or low speed */
        return 0;
    for (t = 0; t < UH_PORT_TRIES && !ok; t++) {
        if (!uh_hub_port_reset(p))
            break;
        uh_wait(t ? 50u << t : 20u);                    /* reset recovery */
        uh.next_addr = (uint8_t)(UH_FIRST_ADDR + p);
        uh.answered = 0;
        ok = uh_probe(1, m);
        if (uh.answered)
            break;
    }
    uh.answered = root;
    return ok;
}

/* Read and acknowledge connection changes, including disconnects and unsupported devices. An unresponsive
 * hub is left alone until root unplug/replug, rather than repeating a blocking control timeout forever. */
static int uh_hub_status(uint8_t p, uint8_t *b)
{
    if (uh_ctl(uh.hub_addr, 0xA3, 0, 0, p, 4, b, uh.hub_mps) < 4 ||
        ((b[2] & 1u) && uh_ctl(uh.hub_addr, 0x23, 1, 16, p, 0, 0, uh.hub_mps) < 0)) {
        uh.hub_addr = 0;
        return 0;
    }
    return 1;
}

/* Configure and power the root hub once. After the initial scan, idle polling uses connection-change bits. */
static int uh_hub_probe(uint8_t addr, uint8_t mps, uint8_t cfgval, uh_midi_t *m)
{
    uint8_t b[16], ports, p;                            /* (the hub descriptor is 9 bytes with <= 7 ports) */
    uint32_t good;
    if (uh_ctl(addr, 0x00, 9, cfgval, 0, 0, 0, mps) < 0)
        return 0;
    if (uh_ctl(addr, 0xA0, 6, 0x2900, 0, 9, b, mps) < 7)   /* hub descriptor */
        return 0;
    ports = b[2] > 7u ? 7u : b[2];
    good = (uint32_t)b[5] * 2u;                         /* bPwrOn2PwrGood, in 2 ms */
    for (p = 1; p <= ports; p++)
        uh_ctl(addr, 0x23, 3, 8, p, 0, 0, mps);         /* SET_FEATURE(PORT_POWER) */
    uh_wait((good < 100u ? 100u : good) + 100u);        /* power good, then the devices announce themselves */
    uh.hub_addr = addr;
    uh.hub_mps = mps;
    uh.hub_ports = ports;
    uh.hub_poll_port = 1;
    uh.hub_poll_ms = fm1_ms;
    {                                                   /* (ports after the one taken keep their change bits: the second
                                                         * device's poll finds them, uh_multi_task; and the ports probed
                                                         * and left, uh.hub_left) */
        uint8_t alt = 0;                                /* the first port with another kind than the one preferred */
#if UH_DEVS > 1
        uh.hub_left = 0;
#endif
        for (p = 1; p <= ports; p++) {
            if (!uh_hub_status(p, b))
                return 0;
            if ((good = (uint32_t)uh_hub_port_probe(p, (uint32_t)(b[0] | b[1] << 8), m)) != 0) {
                if (good == uh_prefer)
                    return (int)good;                   /* (the class found) */
#if UH_DEVS > 1
                uh.hub_left |= (uint8_t)(1u << p);
#endif
                if (!alt)
                    alt = p;
            }
        }
#if UH_DEVS > 1
        uh.hub_left &= (uint8_t)~(1u << alt);
#endif
        if (alt && uh_hub_status(alt, b))               /* (none of the kind preferred: the other, probed again) */
            return uh_hub_port_probe(alt, (uint32_t)(b[0] | b[1] << 8), m);
    }
    return 0;
}

/* Start device `i` (address uh.found) on host EP(i + 1); its endpoints and alternate setting are m's. The main loop owns
 * the SIE here (before uh.run, or with the ISR held). */
static void uh_start_ep(uint32_t i, const uh_midi_t *m)
{
    uh_dev_t *e = &uh_d[i];
    uint32_t ep = i + 1u;
    e->dev = uh.found;
    sie_wr(S_FADDR, e->dev);
    sie_wr(S_INDEX, ep);
    e->in_ep = m->in_ep;
    e->in_type = m->in_type;
    e->out_mps = (uint8_t)m->out_mps;
    e->tx_count = e->tx_errors = 0;
#if FELUCCA_USB_HOST_RAW
    e->raw_r = e->raw_w;
#endif
#if UH_DEVS > 1
    e->txq_r = e->txq_w;
    e->tx_own = 0;
#endif
    uh.line_idle = 0;
    if (m->in_ep) {
        fm1_usb_ep_rxbuf(ep, uh_rx[i]);
        sie_wr(S_RXMAXP, 0xFF);
        sie_wr(S_RXCSR1, 0x90);                         /* clear data toggle, flush */
        sie_wr(S_RXCSR2, 0);
        sie_wr(S_RXTYPE, (uint32_t)(m->in_type << 4 | m->in_ep));
        /* interrupt: the polling interval; bulk: the NAK limit, 0 (none) with one device, UH_NAK_LIMIT with two */
        sie_wr(S_RXINTERVAL, m->in_type == 3u ? m->in_interval : UH_DEVS > 1 ? UH_NAK_LIMIT : 0u);
        if (UH_DEVS == 1)
            sie_wr(S_RXCSR1, 0x20u);                    /* ReqPkt (two devices: the turn asks) */
    }
    if (m->out_ep) {
#if UH_DEVS > 1
        fm1_usb_ep_txbuf(ep, i ? uh_tx2 : ep1tx);
#else
        fm1_usb_ep_txbuf(ep, ep1tx);
#endif
        sie_wr(S_TXMAXP, 0xFF);                         /* AC79 USB0's DMA maximum, as in the device driver */
        sie_wr(S_TXCSR1, 0x48);                         /* ClrDataTog | FlushFIFO, only at endpoint start */
        sie_wr(S_TXCSR2, 0x20);                         /* MODE: TX half of a bidirectional endpoint */
        sie_wr(S_TXTYPE, (uint32_t)(m->out_type << 4 | m->out_ep));
        sie_wr(S_TXINTERVAL, m->out_type == 3u ? m->out_interval : 0u);
    }
    fm1_usb_ep_enable(1u << ep);
    e->errors = 0;
    uh.fault = 0;
    midi_links++;
    e->run = 1;
#if FELUCCA_USB_HOST_AUDIO
    uha_start(i, e->dev);
#endif
#if UH_DEVS > 1
    uh.cur = (uint8_t)i;                                /* its turn first; the poll writes FADDR again (uh.fresh) */
    uh.fresh = 1;
#endif
    RING_PUBLISH();
    uh.run = 1;
}

#if FELUCCA_USB_HOST_MSC
/* A mass-storage session: EP1's halves as the device's bulk endpoints, toggles fresh (bulk-only transport carries them
 * across its phases: cleared only here and by usb_msc_reset). From here the endpoints are the main loop's. The drive is
 * device 0 (its address, EP1) and the only one: with FELUCCA_USB_HOST_DEVS 2 no second device joins it. */
static void uh_msc_start(void)
{
    uh_dev_t *e = &uh_d[0];
    e->dev = uh.found;
    sie_wr(S_FADDR, e->dev);
    sie_wr(S_INDEX, 1);
    fm1_usb_ep_rxbuf(1, uh_rx[0]);
    sie_wr(S_RXMAXP, 0xFF);
    sie_wr(S_RXCSR1, 0x90);                             /* clear data toggle, flush */
    sie_wr(S_RXCSR2, 0);
    sie_wr(S_RXTYPE, (uint32_t)(2u << 4 | uh.msc_in));  /* bulk */
    sie_wr(S_RXINTERVAL, 0);                            /* (no NAK limit: an IN request waits for the device) */
    fm1_usb_ep_txbuf(1, ep1tx);
    sie_wr(S_TXMAXP, 0xFF);
    sie_wr(S_TXCSR1, 0x48);                             /* ClrDataTog | FlushFIFO */
    sie_wr(S_TXCSR2, 0x20);                             /* MODE: TX half of a bidirectional endpoint */
    sie_wr(S_TXTYPE, (uint32_t)(2u << 4 | uh.msc_out));
    sie_wr(S_TXINTERVAL, 0);
    fm1_usb_ep_enable(1u << 1);
    e->in_ep = 0;                                       /* no MIDI endpoint in this session */
    e->out_mps = 0;
    e->errors = 0;
    uh.fault = 0;
    uh.rx_to = 0;
    if (!++uh.msc_gen)
        uh.msc_gen = 1;
    uh.msc = 1;
    RING_PUBLISH();
    uh.run = 1;
}
#endif

/* The device uh_probe configured starts its session as device i, and the application hears which. 1 when one started.
 * A drive starts only as device 0, with nothing else running. */
static int uh_device_up(uint32_t i, int cls, const uh_midi_t *m)
{
#if FELUCCA_USB_HOST_MSC
    if (cls == UH_DEV_MSC && !i && !uh.run) {
        uh_msc_start();
        uh.msg = UH_MSG_MSC;
        return 1;
    }
#endif
    if (FELUCCA_USB_HOST_MIDI && cls == UH_DEV_MIDI) {
        uh_start_ep(i, m);
        uh.msg = UH_MSG_MIDI;
        return 1;
    }
    return 0;
}

/* Stop admitting output before discarding queued notes. The app consumes midi_usb_lost to release USB
 * input owners and arrange output cleanup, including a packet with an uncertain ACK. */
static void uh_session_end(void)
{
    uint32_t i;
    uh.run = 0;
#if FELUCCA_USB_HOST_MSC
    uh.msc = 0;                                         /* its endpoints go with the session */
    uh.rx_to = 0;
    uh.x_live = 0;
#endif
    for (i = 0; i < UH_DEVS; i++) {
        uh_d[i].run = 0;
        uh_d[i].out_mps = 0;
        uh_d[i].tx_count = 0;
#if UH_DEVS > 1
        uh_d[i].txq_r = uh_d[i].txq_w;
#endif
    }
#if UH_DEVS > 1
    uh.hold = uh.held = uh.fresh = 0;
    uh.hub_left = 0;
#endif
    mo_r = mo_w;
    RING_PUBLISH();
    midi_usb_lost = 1;
#if FELUCCA_USB_HOST_AUDIO
    uha_stop();
#endif
}

/* the controller's port as a host with nothing attached yet */
static void uh_host_up(void)
{
    usb.timeouts = 0;
    fm1_usb_reset();
    uh_wait(25);
    fm1_usb_host_attach(ep0buf);
    uh_wait(25);
    sie_wr(S_INTRUSBE, 0);
    sie_wr(S_INTRTX1E, 0);
    sie_wr(S_INTRTX2E, 0);
    sie_wr(S_INTRRX1E, 0);
    sie_wr(S_INTRRX2E, 0);
    fm1_usb_ep_enable(0x1Fu);
    sie_wr(S_FADDR, 0);
    sie_wr(S_DEVCTL, 0x03u);                            /* session + host request */
    uh.seen = 0;
    uh.line_idle = 0;
    uh.hub_addr = 0;
}

/* Frames sent in 3 ms (3: SOFs go out). On the FM-1 none went out after a session's first root reset, and a device
 * with no SOF for 3 ms suspends: it answers its first request, then not the next (an OXI ONE's SET_ADDRESS). From
 * flutter's tests (substatica/flutter-fm1, MPL-2.0 changes to this file). */
static uint32_t uh_frames(void)
{
    uint32_t f0 = sie_rd(S_FRAME1) | (sie_rd(S_FRAME2) & 7u) << 8, f1;
    uh_wait(3);
    f1 = sie_rd(S_FRAME1) | (sie_rd(S_FRAME2) & 7u) << 8;
    return (f1 - f0) & 0x7FFu;
}

/* a device is on the line: reset the bus and find the MIDI endpoint */
static void uh_connect(void)
{
    uh_midi_t m;
    uint32_t t;
    int ok = 0;
    if (sie_rd(S_DEVCTL) & 0x20u) {                     /* low speed (FSDev is bit 6, LSDev bit 5) */
        if (!uh.tried)
            uh.msg = UH_MSG_LOW;                        /* said once per attach, as NO MIDI is */
        uh.tried = 1;
        return;
    }
    /* A root reset of 50 ms (USB 2.0 TDRSTR), then the device's recovery. A device that does not answer its first request
     * at all is reset again with a longer recovery (100, 200, 400, 800, 1600 ms): an Elektron Digitone II answers nothing
     * after 30 ms of reset and 30 ms of recovery. One that answered and failed later is not reset again. (Melodee's
     * 6e615760 does the same for hubs slow to start.) */
    uh.slot = 0;
    for (t = 0; t < UH_ROOT_TRIES; t++) {
        sie_wr(S_POWER, 0x08u);                         /* bus reset */
        uh_wait(50);
        sie_wr(S_POWER, 0);
        uh_wait(100u << t);
        uh.next_addr = UH_FIRST_ADDR;
        uh.answered = 0;
        if (!uh_frames() && t + 1u < UH_ROOT_TRIES)
            continue;                                   /* no frames going out: the device asleep, reset again */
        if ((ok = uh_probe(0, &m)) || uh.answered)
            break;
    }
    if (uh_device_up(0, ok, &m)) {
        uh.tried = 0;
    } else {
        if (!uh.tried)
            uh.msg = UH_MSG_NOMIDI;                     /* said once per attach */
        uh.tried = 1;
    }
}

#if UH_DEVS > 1
/* Main loop, a device running: lend the SIE to EP0 (the turn in progress ends first). 1 = held, 0 = the ISR did not let
 * go in time (the caller tries again later). */
static int uh_hold(void)
{
    uint32_t t = fm1_ms;
    uh.held = 0;
    uh.hold = 1;
    RING_PUBLISH();
    while (!uh.held) {
        if (!uh.run || fm1_ms - t > 30u) {
            uh.hold = 0;
            return 0;
        }
        fm1_wdt_feed();
    }
    return 1;
}
static void uh_release(void)                            /* the next poll starts a turn (FADDR written again) */
{
    uh.fresh = 1;
    RING_PUBLISH();
    uh.held = 0;
    uh.hold = 0;
}

#if FELUCCA_USB_HOST_AUDIO
/* main loop, with the SIE its own (TIMER5 off the bus, or the session over): the audio's device back to its alternate 0
 * and the audio off. Every end of its stream says so to the device: a Digitone left in its capture alternate with the
 * INs simply stopping needed a reboot before a host could set it up again (2026-12-04; dn2-wishes asked for the clean
 * stop to test it). A device that does not answer any more: the request fails, nothing else */
static void uh_audio_quiet(void)
{
    const uint8_t a = uha.pend_addr, f = uha.pend.iface, x = uha.pend_mps, was = uha.on;
    const uint8_t fo = uho.pend.iface, out = uho.on;
    uha_stop();                                         /* (its OUT with it) */
    if (was) {
        uha.quiet_sent++;
        if (uh_ctl(a, 0x01, 11, 0, f, 0, 0, x) >= 0)
            uha.quiet_ok++;
        if (out)
            (void)uh_ctl(a, 0x01, 11, 0, fo, 0, 0, x);  /* its playback back to alternate 0 too */
    }
}
#endif

/* Main loop, a MIDI device running behind a hub and the other slot free: one hub port every 100 ms, as an idle hub is
 * polled; a new MIDI device there starts in the free slot. A port the first scan found a device on and left
 * (uh.hub_left: its change bit already read) is looked at first. A drive's session (FELUCCA_USB_HOST_MSC) has no
 * second device. */
static void uh_multi_task(uint32_t now)
{
    uint8_t b[4], p, left = 0;
    uint32_t slot;
    uh_midi_t m;
#if FELUCCA_USB_HOST_AUDIO
    const uint32_t every = uha.on ? 10000u : 100u;     /* (a port's status holds the bus a few ms, no audio then: at 1 s
                                                         * the Digitone's stream had 2 % missing, cue10 2026-12-04, the
                                                         * hold the guess; a device plugged in is found within 10 s) */
#else
    const uint32_t every = 100u;
#endif
    if (!FELUCCA_USB_HOST_HUB || !FELUCCA_USB_HOST_MIDI || !uh.hub_addr || !uh.hub_ports || (uint32_t)(now - uh.hub_poll_ms) < every)
        return;
#if FELUCCA_USB_HOST_MSC
    if (uh.msc)
        return;
#endif
    for (slot = 0; slot < UH_DEVS && uh_d[slot].run; slot++)
        ;
    if (slot == UH_DEVS)
        return;
    uh.hub_poll_ms = now;
    if (uh.hub_left) {
        for (p = 1; !(uh.hub_left & 1u << p); p++)
            ;
        left = 1;
    } else {
        p = uh.hub_poll_port;
        uh.hub_poll_port = p == uh.hub_ports ? 1u : (uint8_t)(p + 1u);
    }
    if (!uh_hold())
        return;
    uh.hub_left &= (uint8_t)~(1u << p);
    if (uh_hub_status(p, b) && (left || (b[2] & 1u)) && (b[0] & 1u) && !(b[1] & 2u)) {
        if (!left) {
            uh_release();                               /* the device settles with the other one running */
            uh_wait(100);
            if (!uh_hold())
                return;
        }
        uh.slot = (uint8_t)slot;
        if (uh_hub_status(p, b))
            (void)uh_device_up(slot, uh_hub_port_probe(p, (uint32_t)(b[0] | b[1] << 8), &m), &m);   /* (a MIDI
                                                         * device only; its turn first: uh_start_ep sets uh.fresh) */
    }
    uh_release();
}
#endif

/* Main loop. usb_host_switch requests the mode; this finds and keeps a controller. */
static void usb_host_task(uint32_t now)
{
    if (usb.detached)
        return;
    if (uh.want != uh.on) {
        usb.up = 0;                                     /* TIMER5 leaves the SIE to this context */
        RING_PUBLISH();
        usb.config = 0;
        usb.suspended = 0;
#if FELUCCA_USB_HOST_AUDIO
        if (uh.on && uh.run && uh_hold()) {             /* (leaving host mode: the audio stopped cleanly first) */
            uh.run = 0;
            uh_audio_quiet();
        }
#endif
        uh_session_end();
        uh.fault = 0;
        uh.tried = 0;
        if (uh.want) {
#if FELUCCA_UAC
            uac_stream(0);
#endif
#if FELUCCA_UAC_OUT
            uo_stream(0);
#endif
#if FELUCCA_CDC
            cdc.dtr = cdc.e0_rx = cdc.rx_pend = 0;
#endif
#if FELUCCA_OTA
            so_r = so_w;
            sx_collect = sx_busy = 0;
            sx_taken = sx_made;                         /* (the frames waiting: dropped) */
#endif
#if FELUCCA_MIRROR
            mr_r = mr_w;
            tx_mid = 0;
#endif
            usb.sx_on = 0;
            fm1_usb_off();
            uh.on = 1;
            RING_PUBLISH();
            uh_host_up();
            uh.retry_ms = now;
            uh.msg = UH_MSG_ON;
        } else {
            uh.on = 0;
            RING_PUBLISH();
            fm1_usb_off();
            usb_retry_ms = now - 1000u;                 /* usb_retry makes the port a device again at once */
            uh.msg = UH_MSG_OFF;
        }
        return;
    }
    if (!uh.on)
        return;
    if (uh.fault) {                                     /* stall, or the controller stopped answering (TIMER5 cleared run) */
#if FELUCCA_USB_HOST_AUDIO
        uh_audio_quiet();                               /* (TIMER5 is off the bus: run is 0) */
#endif
        uh_session_end();
        uh.fault = 0;
        uh_host_up();
        uh.retry_ms = now + 500u;
        uh.msg = UH_MSG_LOST;
        return;
    }
    if (uh.run) {
#if UH_DEVS > 1
        uh_multi_task(now);
#endif
        return;
    }
    if ((int32_t)(now - uh.t_ms) < 20 || (int32_t)(now - uh.retry_ms) < 0)
        return;
    uh.t_ms = now;
    if (!fm1_usb_line()) {
        uh.seen = 0;
        if (uh.line_idle < 5u) uh.line_idle++;
        if (uh.line_idle >= 5u) {                       /* debounce root disconnect while idle too */
            uh.tried = 0;
            uh.hub_addr = 0;
        }
        return;
    }
    uh.line_idle = 0;
    if (uh.tried) {
        if (FELUCCA_USB_HOST_HUB && uh.hub_addr && uh.hub_ports && (uint32_t)(now - uh.hub_poll_ms) >= 100u) {
            uint8_t b[4], p = uh.hub_poll_port;
            uh_midi_t m;
            uh.hub_poll_ms = now;
            uh.hub_poll_port = p == uh.hub_ports ? 1u : (uint8_t)(p + 1u);
            if (uh_hub_status(p, b) && (b[2] & 1u) && (b[0] & 1u) && !(b[1] & 2u)) {
                uh_wait(100);                          /* newly attached device settles before port reset */
                uh.slot = 0;
                if (uh_hub_status(p, b) && uh_device_up(0, uh_hub_port_probe(p, (uint32_t)(b[0] | b[1] << 8), &m), &m))
                    uh.tried = 0;
            }
        }
        return;                                        /* direct failures wait for root unplug/replug */
    }
    if (uh.seen < 5u) {                                 /* 100 ms of a steady line before the bus reset */
        uh.seen++;
        return;
    }
    uh.seen = 0;
    uh_connect();
}

/* ------------------------------------------------------ TIMER5 ISR --- */
/* why sessions ended (usb_host_fail_counts, a diagnostic): an OUT stalled or unanswered 500 ms, an OUT's errors, an IN
 * stalled, an IN's errors, the line idle 8 ms */
enum { UH_WHY_TX_STALL, UH_WHY_TX_ERR, UH_WHY_RX_STALL, UH_WHY_RX_ERR, UH_WHY_LINE, UH_WHYS };
static volatile uint32_t uh_why[UH_WHYS];
static volatile uint32_t uh_in_err_csr, uh_in_errs;      /* an IN's last error (its RXCSR1) and the errors in all */
static void uh_fail(void)                               /* (a drive's transfer gone, FELUCCA_USB_HOST_MSC: not counted) */
{
    uh.run = 0;
    uh.fault = 1;
}
static void uh_fail_why(uint32_t why)
{
    uh_why[why]++;
    uh_fail();
}
static void usb_host_fail_counts(uint32_t c[UH_WHYS + 2u])
{
    uint32_t k;
    c[UH_WHYS] = uh_in_errs;
    c[UH_WHYS + 1u] = uh_in_err_csr;
    for (k = 0; k < UH_WHYS; k++)
        c[k] = uh_why[k];
}

/* Retain ring slots and the DMA buffer until ACK. A NAK or transient error retries the same data toggle;
 * a stall, repeated errors or 500 ms without completion hands recovery to the main loop. Never wait here.
 * Two devices: a device's own ring (usb_host_tx_dev) first, then midi_out_q if it is the one midi_out_q goes to;
 * one USB packet takes from one of them only. */
static void uh_tx_poll(uh_dev_t *e, uint32_t i)
{
    uint32_t csr = sie_rd(S_TXCSR1), n = 0;
    uint8_t *buf = ep1tx;
    (void)i;
    if (e->tx_count) {
        if ((csr & 0x20u) || fm1_ms - e->tx_ms >= 500u) {
            uh_fail_why(UH_WHY_TX_STALL);
            return;
        }
        if (csr & 0x84u) {                              /* Error / NAK timeout */
            if ((csr & 4u) && ++e->tx_errors >= UH_MAX_ERRORS) {
                uh_fail_why(UH_WHY_TX_ERR);
                return;
            }
            sie_wr(S_TXCSR1, 0x01u);                    /* retry retained FIFO, preserving data toggle */
            e->out_retries++;
            return;
        }
        if (csr & 0x03u) return;                        /* TxPktRdy / FIFONotEmpty: no ACK yet */
        RING_PUBLISH();
#if UH_DEVS > 1
        if (e->tx_own)
            e->txq_r += e->tx_count;
        else
#endif
            mo_r += e->tx_count;
        e->tx_count = e->tx_errors = 0;
        e->outs++;
    }
#if UH_DEVS > 1
    if (i)
        buf = uh_tx2;
    e->tx_own = 1;
    while (e->txq_r + n / 4u != e->txq_w && n + 4u <= e->out_mps) {
        uint32_t p = e->txq[(e->txq_r + n / 4u) % UH_TXQ];
        buf[n] = (uint8_t)p;
        buf[n + 1] = (uint8_t)(p >> 8);
        buf[n + 2] = (uint8_t)(p >> 16);
        buf[n + 3] = (uint8_t)(p >> 24);
        n += 4u;
    }
    if (!n && uh.midi_to == i) {
        e->tx_own = 0;
#endif
        while (mo_r + n / 4u != mo_w && n + 4u <= e->out_mps) {
            uint32_t p = midi_out_q[(mo_r + n / 4u) % MQ];
            buf[n] = (uint8_t)p;
            buf[n + 1] = (uint8_t)(p >> 8);
            buf[n + 2] = (uint8_t)(p >> 16);
            buf[n + 3] = (uint8_t)(p >> 24);
            n += 4u;
        }
#if UH_DEVS > 1
    }
#endif
    if (!n) return;
#if FELUCCA_USB_HOST_AUDIO && UH_DEVS > 1
    if (UHA_OWNS() && i != uha.i && uha_back && uha.tick + 2u > uha_back)
        return;                                         /* too late in its part of the frame to be ACKed before the audio's
                                                         * take-back (cue19: the audio waited 4,368 times in 12 min, a frame
                                                         * lost each); built again in its next part */
#endif
    e->tx_count = (uint8_t)(n / 4u);
    e->tx_ms = fm1_ms;
    fm1_usb_ep_send(i + 1u, buf, n);
    sie_wr(S_TXCSR1, 0x01u);
}

static void uh_count_in(uh_dev_t *e, uint32_t q)      /* (the press / release counters) */
{
    if ((q & 15u) == 9u && (q >> 24))
        e->ev_on++;
    else if ((q & 15u) == 8u || (q & 15u) == 9u)
        e->ev_off++;
    else if ((q & 15u) == 0xBu)
        *((q >> 24) ? &e->cc_on : &e->cc_off) += 1u;
}

/* A packet is in uh_rx[i]: to the application's ring (raw) or the MIDI input ring. 0 = no room: it stays in the endpoint. */
static int uh_rx_take(uh_dev_t *e, uint32_t i)
{
    const uint8_t *rx = uh_rx[i];
    uint32_t n = sie_rd(S_RXCOUNT1) | (sie_rd(S_RXCOUNT2) << 8), k;
    if (n > 64u)
        n = 64u;
    fm1_usb_rx_sync();
#if UH_DEVS > 1
    if ((uint8_t)sie_rd(S_FADDR) != e->dev)
        e->foreign++;
#endif
    {                                                   /* (the in packets' measure) */
        uint32_t ev = 0;
        for (k = 0; k + 3u < n; k += 4u)
            ev += (rx[k] & 15u) != 0u;
        if (!n)
            e->rx_empty++;
        else if (!ev)
            e->rx_zero++;
        else
            e->rx_data++;
        e->rx_last_n = n;
        e->rx_last0 = (uint32_t)rx[0] | (uint32_t)rx[1] << 8 | (uint32_t)rx[2] << 16 | (uint32_t)rx[3] << 24;
        e->rx_last1 = (uint32_t)rx[4] | (uint32_t)rx[5] << 8 | (uint32_t)rx[6] << 16 | (uint32_t)rx[7] << 24;
    }
#if FELUCCA_USB_HOST_RAW
    if (e->raw == 1u) {                                 /* the application's: every packet as it came (usb_host_raw) */
        if (UH_RAW_N - (e->raw_w - e->raw_r) < 16u)
            return 0;                                   /* its ring too full: the packet stays, retried next poll */
        for (k = 0; k + 3u < n; k += 4u) {
            uint32_t p = (uint32_t)rx[k] | (uint32_t)rx[k + 1] << 8 | (uint32_t)rx[k + 2] << 16 |
                         (uint32_t)rx[k + 3] << 24;
            if (!(p & 15u))
                continue;                               /* (CIN 0: padding) */
            uh_count_in(e, p);
            e->raw_q[e->raw_w % UH_RAW_N] = p;
            RING_PUBLISH();
            e->raw_w++;
            e->events++;
        }
    } else
#endif
    {
#ifndef FELUCCA_LOADER
        if (MQ - (mi_w - mi_r) < EP1_ROOM)
            return 0;                                   /* ring too full: the packet stays, retried next poll */
#endif
#if FELUCCA_USB_HOST_RAW
        if (e->raw && UH_RAW_N - (e->raw_w - e->raw_r) < 16u)
            return 0;                                   /* (its SysEx ring too full: the same) */
#endif
        for (k = 0; k + 3u < n; k += 4u) {
            const uint32_t q = (uint32_t)rx[k] | (uint32_t)rx[k + 1] << 8 | (uint32_t)rx[k + 2] << 16 |
                               (uint32_t)rx[k + 3] << 24;
            uint32_t p;
#if FELUCCA_USB_HOST_RAW
            if (e->raw && (q & 15u) >= 4u && (q & 15u) <= 7u) {   /* SysEx, to the application (raw 2) */
                e->raw_q[e->raw_w % UH_RAW_N] = q;
                RING_PUBLISH();
                e->raw_w++;
                e->events++;
                continue;
            }
#endif
            p = uh_midi_ok(q);
            uh_count_in(e, q);
            if (p) {
                midi_enqueue(p, 1u);
                e->events++;
            }
        }
    }
    e->pkts++;
    e->errors = 0;
    sie_wr(S_RXCSR1, 0x10u);                            /* release the packet */
    return 1;
}

/* Device i's endpoints, INDEX already i + 1: its OUT, then its IN. Returns 1 while one of its transactions is outstanding
 * (two devices: its turn goes on). */
static uint32_t uh_service(uint32_t i)
{
    uh_dev_t *e = &uh_d[i];
    uint32_t csr;
    if (e->out_mps) uh_tx_poll(e, i);
    if (!uh.run || !e->in_ep) return e->tx_count != 0;
    csr = sie_rd(S_RXCSR1);
    if (csr & 0x40u) {                                  /* RxStall: the endpoint is gone */
        uh_fail_why(UH_WHY_RX_STALL);
        return 0;
    }
#if UH_DEVS > 1
    if ((csr & 0x0Cu) == 0x08u) {                       /* NAK timeout (the bulk NAK limit): nothing this turn */
        e->naks++;
        sie_wr(S_RXCSR1, e->tx_count || UHA_OWNS() ? 0x20u : 0u);   /* clears it (and ReqPkt; the data toggle stays);
                                                         * while its OUT waits for an ACK (or the audio's schedule sets the
                                                         * turn's end) the turn goes on, so the IN is asked again */
        return e->tx_count != 0;
    }
#endif
    if (csr & 0x0Cu) {                                  /* Error / DataError: no usable answer */
        uh_in_err_csr = csr | i << 8;
        uh_in_errs++;
        if (++e->errors >= UH_MAX_ERRORS) {
            uh_fail_why(UH_WHY_RX_ERR);
            return 0;
        }
        sie_wr(S_RXCSR1, 0x20u);                        /* the flags clear (written 0) and the request goes again; the
                                                         * data toggle stays: it is reset when the endpoint starts only */
        return 1;
    }
    if (csr & 0x01u) {                                  /* a packet is in uh_rx[i] */
        if (uh_rx_take(e, i) && (UH_DEVS == 1 || e->tx_count || UHA_OWNS()))
            sie_wr(S_RXCSR1, 0x20u);                    /* and ask for the next (two devices: at its next turn, unless
                                                         * its OUT keeps the turn going, or the audio's schedule sets the
                                                         * turn's end) */
        return e->tx_count != 0;
    }
    if (!(csr & 0x20u)) {                               /* nothing pending */
        if (UH_DEVS == 1 || e->tx_count || UHA_OWNS())
            sie_wr(S_RXCSR1, 0x20u);                    /* ask */
        return e->tx_count != 0;
    }
    return 1;                                           /* the request is out */
}

#if UH_DEVS > 1
/* Device i's turn ends: its IN request cut (counted); an answer that came in as it was cut is taken now (it would wait
 * for the device's next turn; counted: how often answers land at the cut). 0 = that answer found no room: it stays in the
 * endpoint (its next turn takes it) */
static int uh_cut(uint32_t i)
{
    uint32_t csr;
    sie_wr(S_INDEX, i + 1u);
    if (!uh_d[i].in_ep)
        return 1;
    csr = sie_rd(S_RXCSR1);
    if (csr & 0x01u)                                    /* an answer already in: taken first (the cut's write of 0 would
                                                         * clear RxPktRdy with it: the packet lost, a pad's release a hung
                                                         * note; the model showed it, 2026-12-04) */
        return uh_rx_take(&uh_d[i], i);
    if (csr & 0x20u)
        uh_d[i].stuck++;
    sie_wr(S_RXCSR1, 0);
    /* parked: its IN's target an endpoint no device has (15). A Launchpad X and a Digitone II both have their MIDI IN at
     * 0x81, and an IN request the cut did not stop went on with the next device's FADDR: the Launchpad's slot read the
     * Digitone's SysEx (cue22, 2026-12-04: no press of the Launchpad counted, stuck notes), each read flipping the wrong
     * endpoint's data toggle. uh_turn sets the endpoint back */
    sie_wr(S_RXTYPE, (uint32_t)(uh_d[i].in_type << 4 | 15u));
    if (sie_rd(S_RXCSR1) & 0x01u) {                     /* (one that landed between the read and the write) */
        uh_d[i].late++;
        return uh_rx_take(&uh_d[i], i);
    }
    return 1;
}

static void uh_turn(uint32_t i)                         /* device i's turn: its address, its OUT, one IN request */
{
    uh_dev_t *e = &uh_d[i];
    uh.cur = (uint8_t)i;
    sie_wr(S_FADDR, e->dev);
    sie_wr(S_INDEX, i + 1u);
    e->turns++;
    e->turn_ms = fm1_ms;
    if (e->out_mps) uh_tx_poll(e, i);
    if (uh.run && e->in_ep) {
        const uint32_t csr = sie_rd(S_RXCSR1);
        if ((csr & 0x4Cu) && !(csr & 0x01u)) {          /* what its parked IN left (a stall or error from endpoint 15) */
            e->park_errs++;
            sie_wr(S_RXCSR1, 0);
        }
        sie_wr(S_RXTYPE, (uint32_t)(e->in_type << 4 | e->in_ep));   /* (back from parked, uh_cut) */
        if (!(sie_rd(S_RXCSR1) & 0x21u))                /* (a packet still waiting for room is not asked again) */
            sie_wr(S_RXCSR1, 0x20u);
    }
}
#endif

static void uh_poll(void)
{
#if UH_DEVS > 1
    uint32_t i, j;
#endif
    if (!fm1_usb_line()) {
        /* EOP also drives SE0 briefly. Require 8 ms of idle samples, not one sample during a packet. */
        if (++uh.line_idle >= 16u) uh_fail_why(UH_WHY_LINE);
        return;
    }
    uh.line_idle = 0;
#if FELUCCA_USB_HOST_MSC
    if (uh.msc)
        return;                                         /* a mass-storage session's endpoints are the main loop's: the
                                                         * cable above is all this poll watches for it */
#endif
    if (!FELUCCA_USB_HOST_MIDI)
        return;                                         /* (no MIDI device's endpoints to poll) */
#if UH_DEVS == 1
#if FELUCCA_USB_HOST_AUDIO
    uha_service();
#endif
    sie_wr(S_INDEX, 1);
    (void)uh_service(0);
#else
    if (uh.held)
        return;                                         /* the main loop has the SIE (uh_hold) */
    if (uh.fresh) {
        uh.fresh = 0;
        uh_turn(uh.cur);
        return;
    }
#if FELUCCA_USB_HOST_AUDIO
    uha_service();                                      /* (after the turn: FADDR is a device's again, not the hub's) */
#endif
    i = uh.cur;
    sie_wr(S_INDEX, i + 1u);
    if (uh_d[i].run && uh_service(i)) {
        if (UHA_OWNS() || fm1_ms - uh_d[i].turn_ms < UH_TURN_MS || !uh_d[i].in_ep || !(sie_rd(S_RXCSR1) & 0x20u) || uh_d[i].tx_count ||
            (!uh_d[i ^ 1u].run && !uh.hold))
            return;                                     /* its turn goes on (alone on the bus: its IN is never cut, only
                                                         * for the main loop's hold. Cut every 8 ms, a lone Digitone and a
                                                         * lone Launchpad stopped answering INs, 2026-12-04: a suspect,
                                                         * not proven) */
        if (!uh_cut(i))                                 /* an IN request the NAK limit did not end: cut it */
            return;                                     /* (an answer with no room: it stays, its turn again next) */
    }
    if (!uh.run)
        return;
    if (uh.hold) {
        if (!UHA_BUSY())
            uh.held = 1;                                /* nothing outstanding: the SIE is the main loop's */
        return;
    }
    if (UHA_BUSY() || UHA_OWNS())
        return;                                         /* (the frame's audio still on the bus, or its schedule switches
                                                         * the turns: FADDR stays) */
    j = uh_d[i ^ 1u].run ? i ^ 1u : i;
    if (uh_d[j].run)
        uh_turn(j);
#endif
}

#if FELUCCA_USB_HOST_MSC
/* ------------------------------------------- mass storage: the transport (main loop) --- */
/* Bulk-only transport's wire, for the caller's commands (a 31-byte CBW out, the data phase, a 13-byte CSW in): main
 * loop only, between usb_host_task calls, while usb_msc_ready(). Outgoing packets are waited for until ACKed; an
 * incoming one is asked for (usb_msc_rx_req) and looked at (usb_msc_rx_poll) without waiting, so a caller can do other
 * work while the device fetches its data, or wait (usb_msc_rx). A packet lands straight in the caller's buffer (by
 * DMA) when that is word-aligned in main SRAM (uh_dma_ok) with UH_RX_ROOM bytes of room, else in uh_rx and is copied (an
 * outgoing one through ep1tx). A stall is the protocol's (USB_MSC_STALL: the caller clears it, usb_msc_clear, and reads the CSW); 16 errors in a row or 500 ms without an
 * ACK end the session (USB_MSC_GONE: usb_host_task looks for the device again), as the cable pulled does. */
enum { USB_MSC_ERR = -1, USB_MSC_STALL = -2, USB_MSC_GONE = -3 };

static uint32_t usb_msc_ready(void) { return uh.msc && !uh.fault; }
/* the controller's DMA reaches main SRAM only: a buffer elsewhere (the data cache's ways as RAM, 0x01F28000; a
 * constant in the flash) is a bus error (DBG_MSG bit 5, raised on whichever core takes it), so it goes through
 * uh_rx / ep1tx and is copied */
#ifndef UH_DMA_RAM
#define UH_DMA_RAM(a) ((a) >= 0x01C00000u && (a) < 0x01C80000u)   /* (the host tests model their own) */
#endif
/* a full packet's room: the DMA writes past its 64 bytes, up to 4 more (why every receive buffer here is 64 + 4). So a
 * transfer's last full packet goes through uh_rx: straight in, it damaged what follows the caller's buffer */
#define UH_RX_ROOM (64u + 4u)
static int uh_dma_ok(const void *p)
{
    const uintptr_t a = (uintptr_t)p;
    return !(a & 3u) && UH_DMA_RAM(a);
}
static const uint8_t *usb_msc_rx_buf(void) { return uh_rx[0]; }   /* a packet asked for into 0 (usb_msc_rx_req) */
/* this session's number (0: none): another number is another session, perhaps another drive */
static uint32_t usb_msc_session(void) { return usb_msc_ready() ? uh.msc_gen : 0u; }

static int uh_msc_gone(void)
{
    uh.rx_to = 0;
    if (uh.msc && !uh.fault)
        uh_fail();
    return USB_MSC_GONE;
}

static int usb_msc_out(const void *p, uint32_t n)       /* n bytes from p, 64 a packet (the last may be shorter) */
{
    const uint8_t *b = (const uint8_t *)p;
    uint32_t k, i, t, csr, errors;
    if (!usb_msc_ready())
        return USB_MSC_GONE;
    sie_wr(S_FADDR, uh_d[0].dev);
    sie_wr(S_INDEX, 1);
    while (n) {
        k = n > 64u ? 64u : n;
        if (!uh_dma_ok(b)) {
            for (i = 0; i < k; i++)
                ep1tx[i] = b[i];
            fm1_usb_ep_send(1, ep1tx, k);
        } else {
            fm1_usb_ep_send(1, (void *)(uintptr_t)b, k);   /* (straight from the caller's buffer) */
        }
        sie_wr(S_TXCSR1, 0x01u);                        /* TxPktRdy */
        t = fm1_ms;
        errors = 0;
        for (;;) {
            csr = sie_rd(S_TXCSR1);
            if (csr & 0x20u) {                          /* RxStall: the endpoint halted */
                sie_wr(S_TXCSR1, 0);
                return USB_MSC_STALL;
            }
            if (csr & 0x84u) {                          /* Error / NAK timeout: the same packet again */
                if ((csr & 0x04u) && ++errors >= UH_MAX_ERRORS)
                    return uh_msc_gone();
                sie_wr(S_TXCSR1, 0x01u);
            } else if (!(csr & 0x03u)) {
                break;                                  /* TxPktRdy and FIFONotEmpty clear: ACKed */
            }
            if (fm1_ms - t > 500u || !usb_msc_ready())
                return uh_msc_gone();
            fm1_wdt_feed();
        }
        b += k;
        n -= k;
    }
    return 0;
}

/* ask for the next IN packet, into p (room bytes there); p 0: it stays in usb_msc_rx_buf() (64 bytes) */
static void usb_msc_rx_req(void *p, uint32_t room)
{
    if (!p) {
        p = uh_rx[0];
        room = 64u;
    }
    uh.rx_to = (uint8_t *)p;
    uh.rx_bounce = !uh_dma_ok(p) || room < UH_RX_ROOM;
    uh.rx_errors = 0;
    uh.rx_ms = fm1_ms;
    sie_wr(S_FADDR, uh_d[0].dev);
    sie_wr(S_INDEX, 1);
    fm1_usb_ep_rxbuf(1, uh.rx_bounce ? uh_rx[0] : p);
    sie_wr(S_RXCSR1, 0x20u);                            /* ReqPkt: the controller asks until the device answers */
}

/* the asked-for packet: its length (> 0: it is in the buffer; a zero-length packet reads 0 with *done set too),
 * 0 not yet, < 0 USB_MSC_*. room: as given to usb_msc_rx_req (what a bounced packet copies at most) */
static int usb_msc_rx_poll(uint32_t room, uint32_t *done)
{
    uint32_t csr, n, i;
    *done = 0;
    if (!uh.rx_to)
        return USB_MSC_ERR;
    if (!usb_msc_ready())
        return uh_msc_gone();
    sie_wr(S_INDEX, 1);
    csr = sie_rd(S_RXCSR1);
    if (csr & 0x40u) {                                  /* RxStall */
        sie_wr(S_RXCSR1, 0);
        uh.rx_to = 0;
        return USB_MSC_STALL;
    }
    if (csr & 0x0Cu) {                                  /* Error / DataError: asked again, the toggle kept */
        if (++uh.rx_errors >= UH_MAX_ERRORS)
            return uh_msc_gone();
        sie_wr(S_RXCSR1, 0x20u);
        return 0;
    }
    if (!(csr & 0x01u))
        return 0;
    n = sie_rd(S_RXCOUNT1) | (sie_rd(S_RXCOUNT2) << 8);
    if (n > 64u)
        n = 64u;
    fm1_usb_rx_sync();
    if (uh.rx_bounce)
        for (i = 0; i < n && i < room; i++)
            uh.rx_to[i] = uh_rx[0][i];
    sie_wr(S_RXCSR1, 0x10u);                            /* the packet released */
    uh.rx_to = 0;
    *done = 1;
    return (int)n;
}

/* An IN transfer of up to n bytes into p (usb_msc_rx): moved packet by packet by its caller's wait and by usb_msc_tick
 * (the 10 kHz tick, nested in the audio render too). The render holds the main loop for milliseconds at a time; with
 * the main loop alone asking for each packet the bus sat idle meanwhile (a chord on the FM-1: 250 us a packet instead
 * of 77, 2026-12-12). Each look (uh_x_step) runs with the interrupts off, so the tick and the caller never meet in the
 * SIE; outside a transfer the tick does nothing. A short packet ends it (the device's data phase, or a CSW). Its
 * state: rx_to, uh_x_left, x_live, x_res. */

static void uh_x_ask(void)                              /* the next packet asked for (interrupts off) */
{
    uh.rx_bounce = !uh_dma_ok(uh.rx_to) || uh_x_left < UH_RX_ROOM;
    sie_wr(S_FADDR, uh_d[0].dev);
    sie_wr(S_INDEX, 1);
    fm1_usb_ep_rxbuf(1, uh.rx_bounce ? uh_rx[0] : uh.rx_to);
    sie_wr(S_RXCSR1, 0x20u);                            /* ReqPkt */
}

static void uh_x_end(int res)
{
    uh.x_res = (int8_t)res;
    uh.x_live = 0;
}

static void uh_x_step(void)                             /* one look at the transfer (interrupts off) */
{
    uint32_t csr, n, i;
    if (!uh.x_live)
        return;
    if (!usb_msc_ready()) {
        uh_x_end(USB_MSC_GONE);
        return;
    }
    sie_wr(S_INDEX, 1);
    csr = sie_rd(S_RXCSR1);
    if (csr & 0x40u) {                                  /* RxStall */
        sie_wr(S_RXCSR1, 0);
        uh_x_end(USB_MSC_STALL);
        return;
    }
    if (csr & 0x0Cu) {                                  /* Error / DataError: asked again, the toggle kept */
        if (++uh.rx_errors >= UH_MAX_ERRORS)
            uh_x_end(USB_MSC_GONE);
        else
            sie_wr(S_RXCSR1, 0x20u);
        return;
    }
    if (!(csr & 0x01u))
        return;
    n = sie_rd(S_RXCOUNT1) | (sie_rd(S_RXCOUNT2) << 8);
    if (n > 64u)
        n = 64u;
    fm1_usb_rx_sync();
    if (uh.rx_bounce)
        for (i = 0; i < n && i < uh_x_left; i++)
            uh.rx_to[i] = uh_rx[0][i];
    sie_wr(S_RXCSR1, 0x10u);                            /* the packet released */
    uh.rx_errors = 0;
    uh.rx_ms = fm1_ms;                                  /* (the deadline is a packet's) */
    i = n < uh_x_left ? n : uh_x_left;
    uh.rx_to += i;
    uh_x_left -= i;
    if (n < 64u || !uh_x_left)
        uh_x_end(0);
    else
        uh_x_ask();
}

static void usb_msc_tick(void)                          /* TIMER5, every tick, nested in the render or not */
{
    if (uh.x_live) {
        const uint32_t f = irq_save();
        uh_x_step();
        irq_restore(f);
    }
}

/* the transfer, waited for (ms per packet): the bytes, < 0 USB_MSC_* */
static int usb_msc_rx(void *p, uint32_t n, uint32_t ms)
{
    uint32_t f;
    if (!usb_msc_ready())
        return uh_msc_gone();
    if (!n)
        return 0;
    f = irq_save();
    uh.rx_errors = 0;
    uh.rx_ms = fm1_ms;
    uh.rx_to = (uint8_t *)p;
    uh_x_left = n;
    uh_x_ask();
    uh.x_live = 1;
    irq_restore(f);
    for (;;) {
        f = irq_save();
        uh_x_step();
        irq_restore(f);
        if (!uh.x_live)
            break;
        if (fm1_ms - uh.rx_ms > ms) {
            f = irq_save();
            uh.x_live = 0;
            irq_restore(f);
            return uh_msc_gone();
        }
        fm1_wdt_feed();
    }
    uh.rx_to = 0;
    if (uh.x_res == USB_MSC_GONE)
        return uh_msc_gone();
    return uh.x_res ? uh.x_res : (int)(n - uh_x_left);
}

/* CLEAR_FEATURE(ENDPOINT_HALT) on the bulk IN (in 1) or OUT endpoint, its data toggle started over */
static int usb_msc_clear(uint32_t in)
{
    int r;
    if (!usb_msc_ready())
        return USB_MSC_GONE;
    r = uh_ctl(uh_d[0].dev, 0x02, 1, 0, (uint16_t)(in ? 0x80u | uh.msc_in : uh.msc_out), 0, 0, uh.mps0);
    sie_wr(S_FADDR, uh_d[0].dev);
    sie_wr(S_INDEX, 1);
    sie_wr(in ? S_RXCSR1 : S_TXCSR1, in ? 0x90u : 0x48u);   /* clear data toggle, flush */
    return r < 0 ? USB_MSC_ERR : 0;
}

/* bulk-only transport's reset recovery (BOT 1.0 5.3.4): the class reset, then both endpoints' halts cleared */
static int usb_msc_reset(void)
{
    int r;
    if (!usb_msc_ready())
        return USB_MSC_GONE;
    r = uh_ctl(uh_d[0].dev, 0x21, 0xFF, 0, uh.msc_if, 0, 0, uh.mps0);   /* BULK-ONLY MASS STORAGE RESET */
    if (usb_msc_clear(1) || usb_msc_clear(0) || r < 0)
        return usb_msc_ready() ? USB_MSC_ERR : USB_MSC_GONE;
    return 0;
}
#endif /* FELUCCA_USB_HOST_MSC */
#endif /* FELUCCA_USB_HOST */
