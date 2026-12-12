/*
 * USB mass-storage device (bulk-only transport, SCSI) for the PIC24FJ128GB106 USB module.
 * Polled, no interrupts, one buffer per endpoint (no ping-pong). The driver core is the one
 * tested on the board.
 * EP0 control, EP1 bulk IN + OUT.
 */
#include <xc.h>
#include <stdbool.h>
#include <string.h>
#include "board.h"
#include "disk.h"
#include "usb_msd.h"

#define BD_UOWN   0x8000u
#define BD_DTS    0x4000u
#define BD_DTSEN  0x0800u
#define BD_BSTALL 0x0400u
#define BD_PID(s) (((s) >> 10) & 0xFu)
#define PID_SETUP 0xDu

typedef struct { volatile uint16_t stat; volatile uint16_t adr; } bd_t;
static bd_t bdt[2][2] __attribute__((aligned(512)));    /* [endpoint][0 = OUT, 1 = IN] */
static uint8_t ep0_out[64], ep0_in[64], ep1_out[64], ep1_in[64];

static const uint8_t dev_desc[18] = {
    18, 1, 0x00, 0x02, 0x00, 0x00, 0x00, 64,
    0xD8, 0x04, 0x09, 0x00, 0x00, 0x01, 1, 2, 3, 1      /* 04D8:0009, as the PIC32 CutcutGo bootloader */
};
static const uint8_t cfg_desc[32] = {
    9, 2, 32, 0, 1, 1, 0, 0x80, 50,
    9, 4, 0, 0, 2, 0x08, 0x06, 0x50, 0,                 /* mass storage, SCSI, bulk-only */
    7, 5, 0x81, 0x02, 64, 0, 0,
    7, 5, 0x01, 0x02, 64, 0, 0
};
static const uint8_t str0[4] = { 4, 3, 0x09, 0x04 };
static const char str1[] = "CutcutGo";
static const char str2[] = "Explore Air 2 bootloader";
static const char str3[] = "EA2BL0000001";            /* mass storage needs a serial number */

/* ---------- EP0 ---------- */
static const uint8_t *ctl_ptr;
static uint16_t ctl_left;
static uint8_t  ctl_zlp, ctl_tog, pend_addr, configured;
static uint8_t  str_buf[64];
static bool     sof_have;                           /* clock trim, below: a reference frame is held */

static void ep0_out_arm(void)
{
    bdt[0][0].adr = (uint16_t)ep0_out;
    bdt[0][0].stat = BD_UOWN | 64u;
}

static void ep0_in_next(void)
{
    uint16_t n = (ctl_left > 64u) ? 64u : ctl_left;
    if ((n == 0u) && !ctl_zlp) { ctl_ptr = 0; return; }
    memcpy(ep0_in, ctl_ptr, n);
    ctl_ptr += n;
    ctl_left -= n;
    if (n < 64u) { ctl_zlp = 0; }
    bdt[0][1].adr = (uint16_t)ep0_in;
    bdt[0][1].stat = BD_UOWN | BD_DTSEN | (ctl_tog ? BD_DTS : 0u) | n;
    ctl_tog ^= 1u;
}

static void ep0_send(const uint8_t *p, uint16_t len, uint16_t wlen)
{
    if (len > wlen) { len = wlen; }
    ctl_ptr = p;
    ctl_left = len;
    ctl_zlp = (len < wlen) ? 1u : 0u;
    ctl_tog = 1u;
    ep0_in_next();
}

static void ep0_status_in(void)
{
    bdt[0][1].adr = (uint16_t)ep0_in;
    bdt[0][1].stat = BD_UOWN | BD_DTSEN | BD_DTS | 0u;
    ctl_ptr = 0;
}

static void ep0_stall(void) { bdt[0][1].stat = BD_UOWN | BD_BSTALL; }

static uint8_t make_string(const char *s)
{
    uint8_t n = 0;
    str_buf[1] = 3;
    while (*s && (n < 31u)) { str_buf[2u + 2u * n] = (uint8_t)*s++; str_buf[3u + 2u * n] = 0; n++; }
    str_buf[0] = (uint8_t)(2u + 2u * n);
    return str_buf[0];
}

/* ---------- mass storage ---------- */
enum { MSD_CBW, MSD_DIN, MSD_DOUT, MSD_CSW };
enum { K_BUF, K_READ, K_WRITE, K_DISCARD };
static uint8_t  msd_state, kind, ep1_in_tog, ep1_out_tog;
static uint8_t  sector[512];
static uint16_t sec_pos, sec_len;
static uint32_t tag, host_len, done_len, lba;
static uint16_t nsec;
static uint8_t  csw_status, sense_key, sense_asc;

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}

static void ep1_out_arm(void)
{
    bdt[1][0].adr = (uint16_t)ep1_out;
    /* Toggle checked: a packet the PC repeats because it missed our ACK is dropped, not stored twice. */
    bdt[1][0].stat = BD_UOWN | BD_DTSEN | (ep1_out_tog ? BD_DTS : 0u) | 64u;
}

static void ep1_send(const uint8_t *p, uint16_t n)
{
    memcpy(ep1_in, p, n);
    bdt[1][1].adr = (uint16_t)ep1_in;
    bdt[1][1].stat = BD_UOWN | BD_DTSEN | (ep1_in_tog ? BD_DTS : 0u) | n;
    ep1_in_tog ^= 1u;
}

static void send_csw(void)
{
    uint8_t c[13];
    uint32_t residue = host_len - done_len;
    c[0] = 'U'; c[1] = 'S'; c[2] = 'B'; c[3] = 'S';
    memcpy(c + 4, &tag, 4);                        /* tag back as it came (little-endian) */
    c[8] = (uint8_t)residue; c[9] = (uint8_t)(residue >> 8);
    c[10] = (uint8_t)(residue >> 16); c[11] = (uint8_t)(residue >> 24);
    c[12] = csw_status;
    msd_state = MSD_CSW;
    ep1_send(c, 13);
}

static void din_next(void)                         /* next IN packet of the data phase */
{
    uint16_t n;
    if ((sec_pos >= sec_len) && (kind == K_READ) && (nsec > 0u))
    {
        disk_read(lba++, sector);
        nsec--;
        sec_pos = 0;
        sec_len = 512;
    }
    if ((sec_pos >= sec_len) || (done_len >= host_len)) { send_csw(); return; }
    n = sec_len - sec_pos;
    if (n > 64u) { n = 64u; }
    if ((uint32_t)n > (host_len - done_len)) { n = (uint16_t)(host_len - done_len); }
    ep1_send(sector + sec_pos, n);
    sec_pos += n;
    done_len += n;
}

static void fail(uint8_t key, uint8_t asc) { csw_status = 1; sense_key = key; sense_asc = asc; }

static void respond(uint16_t len)                  /* sector[0..len) is the answer */
{
    kind = K_BUF;
    sec_pos = 0;
    sec_len = len;
    if (host_len == 0u) { send_csw(); return; }
    msd_state = MSD_DIN;
    din_next();
}

static void scsi(const uint8_t *cb, uint8_t dir_in)
{
    csw_status = 0;
    done_len = 0;
    memset(sector, 0, 64);
    switch (cb[0])
    {
    case 0x00: case 0x1E: case 0x1B: case 0x35: case 0x2F:   /* TEST UNIT READY, PREVENT, START, SYNC, VERIFY */
        break;
    case 0x03:                                     /* REQUEST SENSE */
        sector[0] = 0x70; sector[2] = sense_key; sector[7] = 10; sector[12] = sense_asc;
        sense_key = 0; sense_asc = 0;
        respond(18); return;
    case 0x12:                                     /* INQUIRY */
        sector[1] = 0x80; sector[2] = 0x02; sector[3] = 0x02; sector[4] = 31;
        memcpy(sector + 8, "CutcutGo", 8);
        memcpy(sector + 16, "Explore Air 2 BL", 16);
        memcpy(sector + 32, "1.1 ", 4);
        respond(36); return;
    case 0x1A: sector[0] = 3; respond(4); return;  /* MODE SENSE(6) */
    case 0x5A: sector[1] = 6; respond(8); return;  /* MODE SENSE(10) */
    case 0x25:                                     /* READ CAPACITY(10) */
        put_be32(sector, DISK_BLOCKS - 1u); put_be32(sector + 4, 512);
        respond(8); return;
    case 0x23:                                     /* READ FORMAT CAPACITIES */
        sector[3] = 8; put_be32(sector + 4, DISK_BLOCKS); sector[8] = 0x02; sector[10] = 0x02;
        respond(12); return;
    case 0x28:                                     /* READ(10) */
        lba = be32(cb + 2); nsec = (uint16_t)((cb[7] << 8) | cb[8]);
        kind = K_READ; sec_pos = 0; sec_len = 0;
        if (host_len == 0u) { break; }
        msd_state = MSD_DIN; din_next(); return;
    case 0x2A:                                     /* WRITE(10) */
        lba = be32(cb + 2); nsec = (uint16_t)((cb[7] << 8) | cb[8]);
        kind = K_WRITE; sec_pos = 0;
        if (host_len == 0u) { break; }
        msd_state = MSD_DOUT; ep1_out_arm(); return;
    default:
        fail(0x05, 0x20);                          /* ILLEGAL REQUEST, invalid command */
        if (host_len == 0u) { break; }
        if (dir_in)                                /* give the host the zeros it waits for */
        {
            memset(sector, 0, 512);
            respond((host_len > 512u) ? 512u : (uint16_t)host_len); return;
        }
        kind = K_DISCARD; sec_pos = 0;
        msd_state = MSD_DOUT; ep1_out_arm(); return;
    }
    send_csw();
}

static void ep1_out_done(void)
{
    uint16_t n = bdt[1][0].stat & 0x3FFu;
    ep1_out_tog ^= 1u;
    if (msd_state == MSD_CBW)
    {
        if ((n == 31u) && (ep1_out[0] == 'U') && (ep1_out[1] == 'S') && (ep1_out[2] == 'B') && (ep1_out[3] == 'C'))
        {
            memcpy(&tag, ep1_out + 4, 4);
            host_len = (uint32_t)ep1_out[8] | ((uint32_t)ep1_out[9] << 8) |
                       ((uint32_t)ep1_out[10] << 16) | ((uint32_t)ep1_out[11] << 24);
            scsi(ep1_out + 15, (ep1_out[12] & 0x80u) != 0u);
        }
        else { ep1_out_arm(); }
        return;
    }
    if (msd_state != MSD_DOUT) { ep1_out_arm(); return; }
    if (kind == K_WRITE)
    {
        if (n > (512u - sec_pos)) { n = 512u - sec_pos; }
        memcpy(sector + sec_pos, ep1_out, n);
        sec_pos += n;
        if (sec_pos >= 512u)
        {
            if (nsec > 0u) { disk_write(lba++, sector); nsec--; }
            sec_pos = 0;
        }
    }
    done_len += n;
    if (done_len >= host_len) { send_csw(); }
    else { ep1_out_arm(); }
}

static void ep1_in_done(void)
{
    if (msd_state == MSD_DIN) { din_next(); }
    else if (msd_state == MSD_CSW) { msd_state = MSD_CBW; ep1_out_arm(); }
}

static void msd_reset(void)
{
    msd_state = MSD_CBW;
    ep1_in_tog = 0;
    ep1_out_tog = 0;
    bdt[1][1].stat = 0;
    bdt[1][0].stat = 0;
    ep1_out_arm();
}

/* ---------- control requests ---------- */
static void handle_setup(const uint8_t *s)
{
    uint8_t  rt = s[0], rq = s[1];
    uint16_t val = (uint16_t)s[2] | ((uint16_t)s[3] << 8);
    uint16_t idx = (uint16_t)s[4] | ((uint16_t)s[5] << 8);
    uint16_t wlen = (uint16_t)s[6] | ((uint16_t)s[7] << 8);
    static uint8_t two[2];

    if ((rt & 0x60u) == 0x00u)
    {
        switch (rq)
        {
        case 6:
            switch (val >> 8)
            {
            case 1: ep0_send(dev_desc, sizeof dev_desc, wlen); return;
            case 2: ep0_send(cfg_desc, sizeof cfg_desc, wlen); return;
            case 3:
                switch (val & 0xFFu)
                {
                case 0: ep0_send(str0, 4, wlen); return;
                case 1: ep0_send(str_buf, make_string(str1), wlen); return;
                case 2: ep0_send(str_buf, make_string(str2), wlen); return;
                case 3: ep0_send(str_buf, make_string(str3), wlen); return;
                }
                break;
            }
            break;
        case 5: pend_addr = (uint8_t)(val & 0x7Fu); ep0_status_in(); return;
        case 9:
            configured = (uint8_t)(val == 1u);
            U1EP1 = configured ? 0x001D : 0;       /* bulk IN + OUT, handshake */
            if (configured) { msd_reset(); }
            ep0_status_in(); return;
        case 8: two[0] = configured; ep0_send(two, 1, wlen); return;
        case 0: two[0] = 0; two[1] = 0; ep0_send(two, 2, wlen); return;
        case 1:                                    /* CLEAR_FEATURE: endpoint halt -> DATA0 again */
            if (((rt & 0x1Fu) == 2u) && ((idx & 0x0Fu) == 1u))
            {
                if (idx & 0x80u) { ep1_in_tog = 0; }
                else
                {
                    ep1_out_tog = 0;
                    if (bdt[1][0].stat & BD_UOWN) { bdt[1][0].stat = 0; ep1_out_arm(); }
                }
            }
            ep0_status_in(); return;
        case 3: case 11: ep0_status_in(); return;
        case 10: two[0] = 0; ep0_send(two, 1, wlen); return;
        }
    }
    else if ((rt & 0x60u) == 0x20u)                /* class */
    {
        if (rq == 0xFEu) { two[0] = 0; ep0_send(two, 1, wlen); return; }   /* GET MAX LUN: one */
        if (rq == 0xFFu) { msd_reset(); ep0_status_in(); return; }         /* bulk-only reset */
    }
    ep0_stall();
}

static void usb_bus_reset(void)
{
    U1ADDR = 0;
    U1EP0 = 0x000D;
    U1EP1 = 0;
    memset((void *)bdt, 0, sizeof bdt);
    ep0_out_arm();
    configured = 0;
    pend_addr = 0;
    ctl_ptr = 0;
    sof_have = false;
}

/* ---------- FRC trim from start-of-frame (no crystal on this board) ----------
 * Frames are seen by polling, so one seen right after a flash write is seen late. Only frames seen
 * within 30 us are used, and the time between two of them is divided by the frames that went by
 * (frame numbers), so it doesn't matter how many were missed in between. Using late ones made the
 * clock look slow: it was sped up all through an upload until USB failed (Windows error 0x800703EE).
 * Timer2/3 (32 bits) keeps counting while a flash write holds the CPU. */
#define SOF_FRESH   480u                            /* 30 us at Fcy 16 MHz */
static uint32_t sof_poll_t, sof_t0;
static uint16_t sof_f0;
static int8_t   tun;

static uint32_t time_now(void)
{
    uint16_t lo = TMR2;                             /* latches the high half in TMR3HLD */
    return ((uint32_t)TMR3HLD << 16) | lo;
}

static void sof_tick(bool new_frame)                /* every poll */
{
    uint32_t t = time_now(), dt;
    int32_t  err, lim;
    uint16_t f, n;
    bool fresh = (t - sof_poll_t) < SOF_FRESH;
    sof_poll_t = t;
    if (!new_frame || !fresh) { return; }
    f = (uint16_t)(U1FRML | ((uint16_t)U1FRMH << 8)) & 0x7FFu;   /* frame number */
    if (sof_have)
    {
        dt = t - sof_t0;
        n = (f - sof_f0) & 0x7FFu;
        if (dt < 16000000UL)                        /* 1 s: the frame number wraps after 2 */
        {
            if (n < 64u) { return; }
            err = (int32_t)dt - (int32_t)n * 16000L;
            lim = (int32_t)n * 34L;                 /* 0.21 %: just over half a step of 0.375 % */
            if ((err > lim) && (tun > -32)) { tun--; }
            else if ((err < -lim) && (tun < 31)) { tun++; }
            OSCTUN = (uint16_t)tun & 0x3Fu;
        }
    }
    sof_have = true; sof_t0 = t; sof_f0 = f;
}

void usb_msd_init(void)
{
    T2CON = 0; T3CON = 0;                           /* Timer2/3 at Fcy, for the SOF trim */
    PR2 = 0xFFFF; PR3 = 0xFFFF; TMR3HLD = 0; TMR2 = 0;
    T2CON = 0x8008;
    U1PWRCbits.USBPWR = 1;
    U1CNFG1 = 0;
    U1CNFG2 = 0;
    U1OTGCON = 0;
    U1BDTP1 = (uint16_t)((uint16_t)bdt >> 8);
    U1IR = 0xFFFF; U1EIR = 0xFFFF;
    usb_bus_reset();
    U1CONbits.PKTDIS = 0;
    U1CONbits.USBEN = 1;
}

void usb_msd_stop(void)
{
    U1CON = 0;
    U1IE = 0; U1EIE = 0;
    U1IR = 0xFFFF; U1EIR = 0xFFFF;
    U1PWRC = 0;
    T2CON = 0;
}

void usb_msd_poll(void)
{
    uint16_t ir = U1IR;

    sof_tick((ir & 0x0004u) != 0u);
    if (ir & 0x0001u) { usb_bus_reset(); U1IR = 0x0001u; return; }
    if (ir & 0x0002u) { U1EIR = 0xFFFFu; U1IR = 0x0002u; }
    if (ir & 0x0004u) { U1IR = 0x0004u; }
    if (ir & 0x0010u) { U1IR = 0x0010u; }
    if (ir & 0x0020u) { U1IR = 0x0020u; }
    if (ir & 0x0080u) { U1EP0bits.EPSTALL = 0; U1IR = 0x0080u; }

    while (U1IR & 0x0008u)
    {
        uint16_t st = U1STAT;
        uint8_t ep = (uint8_t)((st >> 4) & 0xFu), in = (uint8_t)((st >> 3) & 1u);
        U1IR = 0x0008u;
        if (ep == 0u)
        {
            if (!in)
            {
                if (BD_PID(bdt[0][0].stat) == PID_SETUP)
                {
                    uint8_t setup[8];
                    memcpy(setup, ep0_out, 8);
                    bdt[0][1].stat = 0;
                    ep0_out_arm();
                    handle_setup(setup);
                    U1CONbits.PKTDIS = 0;
                }
                else { ep0_out_arm(); }
            }
            else
            {
                if (pend_addr) { U1ADDR = pend_addr; pend_addr = 0; }
                if (ctl_ptr) { ep0_in_next(); }
            }
        }
        else if (ep == 1u)
        {
            if (in) { ep1_in_done(); } else { ep1_out_done(); }
        }
    }
}
