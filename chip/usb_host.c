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

static uint8_t uh_rx[64 + 4] __attribute__((aligned(4)));
static uint8_t uh_cfg[320];                                  /* a configuration, cut short if longer */
static struct {
    uint8_t want;                                       /* requested mode (main loop) */
    uint8_t on;                                         /* the port is a host */
    volatile uint8_t run;                               /* TIMER5 owns the active MIDI endpoints */
    volatile uint8_t fault;                             /* TIMER5 -> main loop: reset the bus and look again */
    uint8_t seen, next_addr, dev, tried;
    uint8_t hub_addr, hub_mps, hub_ports, hub_poll_port;
    uint8_t in_ep, out_mps, tx_count, tx_errors, line_idle;
    uint8_t msg;                                        /* one UH_MSG_* for the application */
    uint8_t answered;                                   /* the device on the root port answered its first request (uh_connect) */
    volatile uint8_t errors;
    uint32_t t_ms, retry_ms;
    uint32_t tx_ms, hub_poll_ms;
    volatile uint32_t pkts, events;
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

/* Raw input (usb_host_raw): the device's USB-MIDI event packets as they come, every cable, SysEx too, for an application
 * that speaks to the device itself (a Launchpad's pads and its Programmer-mode answer); they then do not reach the MIDI
 * input ring. One writer (uh_poll, TIMER5), one reader (the main loop, usb_host_rx): nothing is masked. Empty packets
 * (CIN 0, a device's padding) are left out. A full ring keeps the USB packet in the endpoint until there is room. */
#ifndef FELUCCA_USB_HOST_RAW
#define FELUCCA_USB_HOST_RAW 1                          /* 0: no raw input (its ring's 256 B of RAM): usb_host_rx never has a packet */
#endif
#if FELUCCA_USB_HOST_RAW
#define UH_RAW_N 64u                                    /* a power of two */
static uint32_t uh_raw_q[UH_RAW_N];
static volatile uint32_t uh_raw_w, uh_raw_r;
static volatile uint8_t uh_raw;                         /* the application takes the packets (main loop sets it) */
static void usb_host_raw(uint32_t on)                   /* main loop: 1 raw, 0 the MIDI input as before; what waits is dropped */
{
    if (on) {                                           /* empty the ring first: a packet the poll puts in after is kept */
        uh_raw_r = uh_raw_w;
        uh_raw = 1u;
    } else {                                            /* stop the writer first, then drop what waits */
        uh_raw = 0u;
        uh_raw_r = uh_raw_w;
    }
}
static int usb_host_rx(uint32_t *pkt)                   /* main loop: the oldest raw packet; 0 when none */
{
    uint32_t r = uh_raw_r;
    if (r == uh_raw_w)
        return 0;
    *pkt = uh_raw_q[r % UH_RAW_N];
    RING_PUBLISH();                                     /* the slot read before it is given back (as plat_midi_in) */
    uh_raw_r = r + 1u;
    return 1;
}
#else
static void usb_host_raw(uint32_t on) { (void)on; }
static int usb_host_rx(uint32_t *pkt) { (void)pkt; return 0; }
#endif

/* Main-loop request only. usb_host_task performs the actual mode transition. */
static void usb_host_switch(uint32_t on) { if (!usb.detached) uh.want = on != 0; }
static uint32_t usb_host_active(void) { return uh.on; }
static uint32_t usb_host_connected(void) { return uh.run; }
static uint32_t usb_host_message(void)
{
    uint32_t msg = uh.msg;
    uh.msg = UH_MSG_NONE;
    return msg;
}

#if FELUCCA_USB_HOST_NAME
/* The connected device's product string (its iProduct, in the first language it lists), ASCII: other characters
 * become '?', control characters are left out, at most UH_NAME_MAX. Empty when nothing is connected, when the device
 * has no product string or when reading it failed (the connection does not depend on it). Main loop. */
#define UH_NAME_MAX 31u
static char uh_name[UH_NAME_MAX + 1u];
static const char *usb_host_name(void) { return uh.run ? uh_name : ""; }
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
static void uh_name_read(uint8_t addr, uint8_t mps)     /* main loop, after SET_CONFIGURATION */
{
    uint8_t b[2u + 2u * UH_NAME_MAX], dd[18];
    uint16_t lang = 0x0409u;
    uint32_t i, n = 0;
    int r;
    uh_name[0] = 0;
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
            uh_name[n++] = c < 0x7Fu ? (char)c : '?';
    }
    while (n && uh_name[n - 1u] == ' ')
        n--;
    uh_name[n] = 0;
}
#endif

/* ---------------------------------------------------- enumeration --- */
static int uh_hub_probe(uint8_t addr, uint8_t mps, uint8_t cfgval, uh_midi_t *m);

/* The device at address 0 (just reset): give it an address, read its configuration, and if it has a USB-MIDI
 * streaming interface (or, with FELUCCA_USB_HOST_MSC, a bulk-only mass-storage one) select it. UH_DEV_MIDI,
 * UH_DEV_MSC, or UH_DEV_NONE (0: including a hub below depth 0 and a device that fails). */
static int uh_probe(uint8_t depth, uh_midi_t *m)
{
    uint8_t d8[8], mps, cls, addr = uh.next_addr++;
    uint32_t total;
    int r;
    r = uh_ctl(0, 0x80, 6, 0x0100, 0, 8, d8, 8);        /* GET_DESCRIPTOR(device), first 8 bytes */
    if (r < 8)
        return 0;
    if (!depth)
        uh.answered = 1;
    mps = d8[7] == 16u || d8[7] == 32u || d8[7] == 64u ? d8[7] : 8u;
    cls = d8[4];
    if (uh_ctl(0, 0x00, 5, addr, 0, 0, 0, mps) < 0)     /* SET_ADDRESS */
        return 0;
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
        uh_name_read(addr, mps);
#endif
        uh.dev = addr;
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
#if FELUCCA_USB_HOST_NAME
    uh_name_read(addr, mps);
#endif
    uh.dev = addr;
    return UH_DEV_MIDI;
}

/* Probe only this downstream port; keep the hub and the other devices configured. Each port reuses its
 * address on reconnect, so repeated hot-plugs cannot exhaust the USB address space. */
static int uh_hub_port_probe(uint8_t p, uint32_t st, uh_midi_t *m)
{
    uint8_t b[4], addr = uh.hub_addr, mps = uh.hub_mps;
    uint32_t t;
    if (!(st & 0x0001u) || (st & 0x0200u))              /* nothing there, or low speed */
        return 0;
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
    if (uh_ctl(addr, 0xA3, 0, 0, p, 4, b, mps) < 4 || !(b[0] & 0x02u))   /* enabled? */
        return 0;
    uh_wait(20);                                        /* reset recovery */
    uh.next_addr = (uint8_t)(UH_FIRST_ADDR + p);
    return uh_probe(1, m);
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
    {
        uint8_t alt = 0;                                /* the first port with another kind than the one preferred */
        for (p = 1; p <= ports; p++) {
            if (!uh_hub_status(p, b))
                return 0;
            if ((good = (uint32_t)uh_hub_port_probe(p, (uint32_t)(b[0] | b[1] << 8), m)) != 0) {
                if (good == uh_prefer)
                    return (int)good;                   /* (the class found) */
                if (!alt)
                    alt = p;
            }
        }
        if (alt && uh_hub_status(alt, b))               /* (none of the kind preferred: the other, probed again) */
            return uh_hub_port_probe(alt, (uint32_t)(b[0] | b[1] << 8), m);
    }
    return 0;
}

/* Host EP1 has independent RX/TX DMA slots. Both target endpoints belong to this device and alternate setting. */
static void uh_start_ep(const uh_midi_t *m)
{
    sie_wr(S_FADDR, uh.dev);
    sie_wr(S_INDEX, 1);
    uh.in_ep = m->in_ep;
    uh.out_mps = (uint8_t)m->out_mps;
    uh.tx_count = uh.tx_errors = 0;
    uh.line_idle = 0;
    if (m->in_ep) {
        fm1_usb_ep_rxbuf(1, uh_rx);
        sie_wr(S_RXMAXP, 0xFF);
        sie_wr(S_RXCSR1, 0x90);                         /* clear data toggle, flush */
        sie_wr(S_RXCSR2, 0);
        sie_wr(S_RXTYPE, (uint32_t)(m->in_type << 4 | m->in_ep));
        sie_wr(S_RXINTERVAL, m->in_type == 3u ? m->in_interval : 0u);
        sie_wr(S_RXCSR1, 0x20u);                        /* ReqPkt */
    }
    if (m->out_ep) {
        fm1_usb_ep_txbuf(1, ep1tx);
        sie_wr(S_TXMAXP, 0xFF);                         /* AC79 USB0's DMA maximum, as in the device driver */
        sie_wr(S_TXCSR1, 0x48);                         /* ClrDataTog | FlushFIFO, only at endpoint start */
        sie_wr(S_TXCSR2, 0x20);                         /* MODE: TX half of a bidirectional endpoint */
        sie_wr(S_TXTYPE, (uint32_t)(m->out_type << 4 | m->out_ep));
        sie_wr(S_TXINTERVAL, m->out_type == 3u ? m->out_interval : 0u);
    }
    fm1_usb_ep_enable(1u << 1);
    uh.errors = 0;
    uh.fault = 0;
    midi_links++;
    RING_PUBLISH();
    uh.run = 1;
}

#if FELUCCA_USB_HOST_MSC
/* A mass-storage session: EP1's halves as the device's bulk endpoints, toggles fresh (bulk-only transport carries them
 * across its phases: cleared only here and by usb_msc_reset). From here the endpoints are the main loop's. */
static void uh_msc_start(void)
{
    sie_wr(S_FADDR, uh.dev);
    sie_wr(S_INDEX, 1);
    fm1_usb_ep_rxbuf(1, uh_rx);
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
    uh.in_ep = 0;                                       /* no MIDI endpoint in this session */
    uh.out_mps = 0;
    uh.errors = 0;
    uh.fault = 0;
    uh.rx_to = 0;
    if (!++uh.msc_gen)
        uh.msc_gen = 1;
    uh.msc = 1;
    RING_PUBLISH();
    uh.run = 1;
}
#endif

/* The device uh_probe configured starts its session, and the application hears which. 1 when one started. */
static int uh_device_up(int cls, const uh_midi_t *m)
{
#if FELUCCA_USB_HOST_MSC
    if (cls == UH_DEV_MSC) {
        uh_msc_start();
        uh.msg = UH_MSG_MSC;
        return 1;
    }
#endif
    if (FELUCCA_USB_HOST_MIDI && cls == UH_DEV_MIDI) {
        uh_start_ep(m);
        uh.msg = UH_MSG_MIDI;
        return 1;
    }
    return 0;
}

/* Stop admitting output before discarding queued notes. The app consumes midi_usb_lost to release USB
 * input owners and arrange output cleanup, including a packet with an uncertain ACK. */
static void uh_session_end(void)
{
    uh.run = 0;
#if FELUCCA_USB_HOST_MSC
    uh.msc = 0;                                         /* its endpoints go with the session */
    uh.rx_to = 0;
    uh.x_live = 0;
#endif
    uh.out_mps = 0;
    uh.tx_count = 0;
    mo_r = mo_w;
    RING_PUBLISH();
    midi_usb_lost = 1;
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
    for (t = 0; t < UH_ROOT_TRIES; t++) {
        sie_wr(S_POWER, 0x08u);                         /* bus reset */
        uh_wait(50);
        sie_wr(S_POWER, 0);
        uh_wait(100u << t);
        uh.next_addr = UH_FIRST_ADDR;
        uh.answered = 0;
        if ((ok = uh_probe(0, &m)) || uh.answered)
            break;
    }
    if (uh_device_up(ok, &m)) {
        uh.tried = 0;
    } else {
        if (!uh.tried)
            uh.msg = UH_MSG_NOMIDI;                     /* said once per attach */
        uh.tried = 1;
    }
}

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
        uh_session_end();
        uh.fault = 0;
        uh_host_up();
        uh.retry_ms = now + 500u;
        uh.msg = UH_MSG_LOST;
        return;
    }
    if (uh.run)
        return;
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
                if (uh_hub_status(p, b) && uh_device_up(uh_hub_port_probe(p, (uint32_t)(b[0] | b[1] << 8), &m), &m))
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
static void uh_fail(void)
{
    uh.run = 0;
    uh.fault = 1;
}

/* Retain ring slots and the DMA buffer until ACK. A NAK or transient error retries the same data toggle;
 * a stall, repeated errors or 500 ms without completion hands recovery to the main loop. Never wait here. */
static void uh_tx_poll(void)
{
    uint32_t csr = sie_rd(S_TXCSR1), n = 0;
    if (uh.tx_count) {
        if ((csr & 0x20u) || fm1_ms - uh.tx_ms >= 500u) {
            uh_fail();
            return;
        }
        if (csr & 0x84u) {                              /* Error / NAK timeout */
            if ((csr & 4u) && ++uh.tx_errors >= UH_MAX_ERRORS) {
                uh_fail();
                return;
            }
            sie_wr(S_TXCSR1, 0x01u);                    /* retry retained FIFO, preserving data toggle */
            return;
        }
        if (csr & 0x03u) return;                        /* TxPktRdy / FIFONotEmpty: no ACK yet */
        RING_PUBLISH();
        mo_r += uh.tx_count;
        uh.tx_count = uh.tx_errors = 0;
    }
    while (mo_r + n / 4u != mo_w && n + 4u <= uh.out_mps) {
        uint32_t p = midi_out_q[(mo_r + n / 4u) % MQ];
        ep1tx[n] = (uint8_t)p;
        ep1tx[n + 1] = (uint8_t)(p >> 8);
        ep1tx[n + 2] = (uint8_t)(p >> 16);
        ep1tx[n + 3] = (uint8_t)(p >> 24);
        n += 4u;
    }
    if (!n) return;
    uh.tx_count = (uint8_t)(n / 4u);
    uh.tx_ms = fm1_ms;
    fm1_usb_ep_send(1, ep1tx, n);
    sie_wr(S_TXCSR1, 0x01u);
}

static void uh_poll(void)
{
    uint32_t csr, n, i;
    if (!fm1_usb_line()) {
        /* EOP also drives SE0 briefly. Require 8 ms of idle samples, not one sample during a packet. */
        if (++uh.line_idle >= 16u) uh_fail();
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
    sie_wr(S_INDEX, 1);
    if (uh.out_mps) uh_tx_poll();
    if (!uh.run || !uh.in_ep) return;
    csr = sie_rd(S_RXCSR1);
    if (csr & 0x40u) {                                  /* RxStall: the endpoint is gone */
        uh_fail();
        return;
    }
    if (csr & 0x0Cu) {                                  /* Error / DataError: no usable answer */
        if (++uh.errors >= UH_MAX_ERRORS) {
            uh_fail();
            return;
        }
        sie_wr(S_RXCSR1, 0x20u);                        /* the flags clear (written 0) and the request goes again; the
                                                         * data toggle stays: it is reset when the endpoint starts only */
        return;
    }
    if (csr & 0x01u) {                                  /* a packet is in uh_rx */
        n = sie_rd(S_RXCOUNT1) | (sie_rd(S_RXCOUNT2) << 8);
        if (n > 64u)
            n = 64u;
        fm1_usb_rx_sync();
#if FELUCCA_USB_HOST_RAW
        if (uh_raw) {                                   /* the application's: every packet as it came (usb_host_raw) */
            if (UH_RAW_N - (uh_raw_w - uh_raw_r) < 16u)
                return;                                 /* its ring too full: the packet stays, retried next poll */
            for (i = 0; i + 3u < n; i += 4u) {
                uint32_t p = (uint32_t)uh_rx[i] | (uint32_t)uh_rx[i + 1] << 8 | (uint32_t)uh_rx[i + 2] << 16 |
                             (uint32_t)uh_rx[i + 3] << 24;
                if (!(p & 15u))
                    continue;                           /* (CIN 0: padding) */
                uh_raw_q[uh_raw_w % UH_RAW_N] = p;
                RING_PUBLISH();
                uh_raw_w++;
                uh.events++;
            }
            uh.pkts++;
            uh.errors = 0;
            sie_wr(S_RXCSR1, 0x10u);
            sie_wr(S_RXCSR1, 0x20u);
            return;
        }
#endif
#ifndef FELUCCA_LOADER
        if (MQ - (mi_w - mi_r) < EP1_ROOM)
            return;                                     /* ring too full: the packet stays, retried next poll */
#endif
        for (i = 0; i + 3u < n; i += 4u) {
            uint32_t p = uh_midi_ok((uint32_t)uh_rx[i] | (uint32_t)uh_rx[i + 1] << 8 |
                                    (uint32_t)uh_rx[i + 2] << 16 | (uint32_t)uh_rx[i + 3] << 24);
            if (p) {
                midi_enqueue(p, 1u);
                uh.events++;
            }
        }
        uh.pkts++;
        uh.errors = 0;
        sie_wr(S_RXCSR1, 0x10u);                        /* release the packet */
        sie_wr(S_RXCSR1, 0x20u);                        /* and ask for the next */
        return;
    }
    if (!(csr & 0x20u))                                 /* nothing pending: ask */
        sie_wr(S_RXCSR1, 0x20u);
}

#if FELUCCA_USB_HOST_MSC
/* ------------------------------------------- mass storage: the transport (main loop) --- */
/* Bulk-only transport's wire, for the caller's commands (a 31-byte CBW out, the data phase, a 13-byte CSW in): main
 * loop only, between usb_host_task calls, while usb_msc_ready(). Outgoing packets are waited for until ACKed; an
 * incoming one is asked for (usb_msc_rx_req) and looked at (usb_msc_rx_poll) without waiting, so a caller can do other
 * work while the device fetches its data, or wait (usb_msc_rx). A packet lands straight in the caller's buffer (by
 * DMA) when that is word-aligned in main SRAM with 64 bytes of room (uh_dma_ok), else in uh_rx and is copied (an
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
static int uh_dma_ok(const void *p)
{
    const uintptr_t a = (uintptr_t)p;
    return !(a & 3u) && UH_DMA_RAM(a);
}
static const uint8_t *usb_msc_rx_buf(void) { return uh_rx; }   /* a packet asked for into 0 (usb_msc_rx_req) */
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
    sie_wr(S_FADDR, uh.dev);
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
        p = uh_rx;
        room = 64u;
    }
    uh.rx_to = (uint8_t *)p;
    uh.rx_bounce = !uh_dma_ok(p) || room < 64u;
    uh.rx_errors = 0;
    uh.rx_ms = fm1_ms;
    sie_wr(S_FADDR, uh.dev);
    sie_wr(S_INDEX, 1);
    fm1_usb_ep_rxbuf(1, uh.rx_bounce ? uh_rx : p);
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
            uh.rx_to[i] = uh_rx[i];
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
    uh.rx_bounce = !uh_dma_ok(uh.rx_to) || uh_x_left < 64u;
    sie_wr(S_FADDR, uh.dev);
    sie_wr(S_INDEX, 1);
    fm1_usb_ep_rxbuf(1, uh.rx_bounce ? uh_rx : uh.rx_to);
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
            uh.rx_to[i] = uh_rx[i];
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
    r = uh_ctl(uh.dev, 0x02, 1, 0, (uint16_t)(in ? 0x80u | uh.msc_in : uh.msc_out), 0, 0, uh.mps0);
    sie_wr(S_FADDR, uh.dev);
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
    r = uh_ctl(uh.dev, 0x21, 0xFF, 0, uh.msc_if, 0, 0, uh.mps0);   /* BULK-ONLY MASS STORAGE RESET */
    if (usb_msc_clear(1) || usb_msc_clear(0) || r < 0)
        return usb_msc_ready() ? USB_MSC_ERR : USB_MSC_GONE;
    return 0;
}
#endif /* FELUCCA_USB_HOST_MSC */
#endif /* FELUCCA_USB_HOST */
