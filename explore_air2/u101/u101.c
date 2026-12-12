/*
 * U101 replacement firmware for the Cricut Explore Air 2 board (PIC16LF1823, 14-pin).
 *
 * Counts the X and Y quadrature encoders and reports them to the PIC24 over I2C.
 *
 * Wiring (traced on the board, 2026-12-10):
 *   encoder 1: U100 3Y -> RA2 (pin 11), U100 4Y -> RC2 (pin 8)
 *   encoder 2: U100 5Y -> RA5 (pin 2),  U100 6Y -> RA4 (pin 3)
 *   I2C slave: RC0 (pin 10) = SCL <- PIC24 RE6 (pin 2)
 *              RC1 (pin 9)  = SDA <- PIC24 RE7 (pin 3)
 *   Encoder 1 = Y (mat), encoder 2 = X (carriage). RC3, RC4, RC5 drive front-panel LEDs (below).
 *   RA0 (13), RA1 (12): programming pins, otherwise unused.
 *   The PIC24 must hold its RG7 high: it keeps this chip off while low.
 *
 * I2C protocol, 7-bit address 0x30:
 *   read: 14 bytes (or fewer)
 *     [0] 0xA5 (marker)
 *     [1] raw inputs: bit0 RA2, bit1 RC2, bit2 RA5, bit3 RA4, bit4 RA0, bit5 RA1, bit6 RC3, bit7 RC4
 *     [2..5]  encoder 1 count, int32 little endian
 *     [6..9]  encoder 2 count, int32 little endian
 *     [10]    encoder 1 transitions lost for good (CutcutGo adds 2 counts for each), wraps at 255
 *     [11]    encoder 2 transitions lost for good
 *     [12,13] encoder 1, 2: double changes put right here (diagnostics; CutcutGo reads 12 bytes)
 *   write:
 *     0x01                 zero both counts and error counters
 *     0x02 <tris> <lat>    spare pins: bit0 RA0, bit1 RA1, bit2 RC3, bit3 RC4, bit4 RC5;
 *                          tris bit 1 = output (driven to the lat bit), 0 = input
 *     0x03 <leds>          front-panel LEDs: bit0 white power ring (RC3 high), bit1 red power
 *                          (RC4 high; only shows while RC3 is low: white wins), bit2 white Load (RC5).
 *   At power-up (PIC24 RG7 high, e.g. bootloader drive mode) the red LED is on by itself;
 *   the running firmware sends 0x03 0x01 for white.
 *
 * Build: ../../build.sh ea2  (build/cutcutgo_ea2_u101_pic16lf1823.hex)
 *
 * No interrupts: the encoders are looked at continuously and I2C is answered in short pieces with
 * enc() between them (the MSSP holds SCL low until each piece is done, so nothing is missed on the
 * bus). An interrupt that answered I2C in one go lost counts: at 25 mm/s the mat's encoder changed
 * twice in that gap about once in ten counts. The chip runs at 32 MHz (8 MHz x 4 PLL; the LF part
 * needs 2.5 V or more for that, the board has 3.3 V). A double change is counted as two steps in the
 * direction the encoder was last moving. No counts lost up to 50 mm/s on the machine.
 */
#include <xc.h>
#include <stdint.h>

#pragma config FOSC = INTOSC, WDTE = OFF, PWRTE = ON, MCLRE = ON, CP = OFF, CPD = OFF
#pragma config BOREN = OFF, CLKOUTEN = OFF, IESO = OFF, FCMEN = OFF
#pragma config WRT = OFF, PLLEN = OFF, STVREN = ON, BORV = LO, LVP = OFF

#define I2C_ADDR 0x30u
#define NBUF     14u

static int8_t  a1, a2;                  /* counts not yet added to c1 / c2 */
static int8_t  d1, d2;                  /* last direction, 0 = not moved yet */
static uint8_t p1, p2;                  /* previous line states */
static uint8_t e1, e2, f1, f2;          /* lost / repaired double changes */
static int32_t c1, c2;
static uint8_t buf[NBUF];
static uint8_t ridx, widx, wcmd, wtris;

/* One look at both encoders. States: enc1 = RA2 (4) | RC2 (2), enc2 = RA5 (0x20) | RA4 (0x10).
 * Forward order, as in v2's table (state = A << 1 | B): 0 -> 1 -> 3 -> 2 -> 0.
 * With both lines changed, the encoder went two steps on in its last direction. */
static void enc(void)
{
    uint8_t s1 = PORTA, s2, t;
    s2 = s1 & 0x30u;
    s1 &= 4u;
    if (PORTCbits.RC2) { s1 |= 2u; }
    if (s1 != p1)
    {
        t = s1 ^ p1;
        if (t == 6u)
        {
            if (d1 == 0) { e1++; } else { a1 += d1; a1 += d1; f1++; }
        }
        else
        {
            /* forward when B changes with A == B before, or A changes with A != B before */
            uint8_t same = (uint8_t)((p1 == 0u) || (p1 == 6u));
            if (t == 2u) { d1 = same ? 1 : -1; } else { d1 = same ? -1 : 1; }
            a1 += d1;
        }
        p1 = s1;
    }
    if (s2 != p2)
    {
        t = s2 ^ p2;
        if (t == 0x30u)
        {
            if (d2 == 0) { e2++; } else { a2 += d2; a2 += d2; f2++; }
        }
        else
        {
            uint8_t same = (uint8_t)((p2 == 0u) || (p2 == 0x30u));
            if (t == 0x10u) { d2 = same ? 1 : -1; } else { d2 = same ? -1 : 1; }
            a2 += d2;
        }
        p2 = s2;
    }
}

static void spare_set(uint8_t tris, uint8_t lat)
{
    /* outputs first take their level, then their direction */
    LATAbits.LATA0 = lat & 1u;          TRISAbits.TRISA0 = !(tris & 1u);
    enc();
    LATAbits.LATA1 = (lat >> 1) & 1u;   TRISAbits.TRISA1 = !((tris >> 1) & 1u);
    enc();
    LATCbits.LATC3 = (lat >> 2) & 1u;   TRISCbits.TRISC3 = !((tris >> 2) & 1u);
    enc();
    LATCbits.LATC4 = (lat >> 3) & 1u;   TRISCbits.TRISC4 = !((tris >> 3) & 1u);
    enc();
    LATCbits.LATC5 = (lat >> 4) & 1u;   TRISCbits.TRISC5 = !((tris >> 4) & 1u);
}

static void leds(uint8_t m)
{
    if (m & 1u) { LATCbits.LATC3 = 1; } else { LATCbits.LATC3 = 0; }
    if (m & 2u) { LATCbits.LATC4 = 1; } else { LATCbits.LATC4 = 0; }
    if (m & 4u) { LATCbits.LATC5 = 1; } else { LATCbits.LATC5 = 0; }
    TRISCbits.TRISC3 = 0; TRISCbits.TRISC4 = 0; TRISCbits.TRISC5 = 0;
}

static void add1(void) { int8_t a = a1; a1 = 0; c1 += a; }
static void add2(void) { int8_t a = a2; a2 = 0; c2 += a; }

static void snapshot(void)
{
    uint8_t pa, pc, r;
    add1(); enc();
    add2(); enc();
    buf[2] = (uint8_t)c1; buf[3] = (uint8_t)(c1 >> 8); buf[4] = (uint8_t)(c1 >> 16); buf[5] = (uint8_t)(c1 >> 24);
    enc();
    buf[6] = (uint8_t)c2; buf[7] = (uint8_t)(c2 >> 8); buf[8] = (uint8_t)(c2 >> 16); buf[9] = (uint8_t)(c2 >> 24);
    enc();
    buf[0] = 0xA5u; buf[10] = e1; buf[11] = e2; buf[12] = f1; buf[13] = f2;
    enc();
    pa = PORTA; pc = PORTC; r = 0;
    if (pa & 0x04u) { r |= 0x01u; }     /* RA2 */
    if (pc & 0x04u) { r |= 0x02u; }     /* RC2 */
    if (pa & 0x20u) { r |= 0x04u; }     /* RA5 */
    if (pa & 0x10u) { r |= 0x08u; }     /* RA4 */
    enc();
    if (pa & 0x01u) { r |= 0x10u; }     /* RA0 */
    if (pa & 0x02u) { r |= 0x20u; }     /* RA1 */
    if (pc & 0x08u) { r |= 0x40u; }     /* RC3 */
    if (pc & 0x10u) { r |= 0x80u; }     /* RC4 */
    buf[1] = r;
    enc();
}

/* One I2C event. The MSSP keeps SCL low until CKP is set, however long this takes. */
static void i2c_event(void)
{
    uint8_t d;
    PIR1bits.SSP1IF = 0;
    if (SSP1CON1bits.SSPOV) { SSP1CON1bits.SSPOV = 0; d = SSP1BUF; }
    if (SSP1CON1bits.WCOL)  { SSP1CON1bits.WCOL = 0; }
    if (!SSP1STATbits.D_nA)                             /* address byte */
    {
        d = SSP1BUF;
        if (SSP1STATbits.R_nW)                          /* master reads: send byte 0 */
        {
            snapshot();
            ridx = 1;
            SSP1BUF = buf[0];
        }
        else { widx = 0; }
        SSP1CON1bits.CKP = 1;
    }
    else if (SSP1STATbits.R_nW)                         /* master read the last byte */
    {
        if (!SSP1CON2bits.ACKSTAT)                      /* it ACKed: wants another */
        {
            SSP1BUF = (ridx < NBUF) ? buf[ridx] : 0xFFu;
            ridx++;
            SSP1CON1bits.CKP = 1;
        }
    }
    else if (!SSP1STATbits.BF) { SSP1CON1bits.CKP = 1; }  /* end of a read (R/W may be cleared by the NACK) */
    else                                                /* master wrote a data byte */
    {
        d = SSP1BUF;
        enc();
        if (widx == 0u)
        {
            wcmd = d;
            if (d == 0x01u) { a1 = 0; a2 = 0; c1 = 0; c2 = 0; e1 = 0; e2 = 0; f1 = 0; f2 = 0; }
        }
        else if ((wcmd == 0x02u) && (widx == 1u)) { wtris = d; }
        else if ((wcmd == 0x02u) && (widx == 2u)) { spare_set(wtris, d); }
        else if ((wcmd == 0x03u) && (widx == 1u)) { leds(d); }
        if (widx < 255u) { widx++; }
        SSP1CON1bits.CKP = 1;
    }
}

void main(void)
{
    OSCCON = 0xF0;                      /* internal 8 MHz x 4 PLL = 32 MHz (runs slower until locked) */
    ANSELA = 0; ANSELC = 0;
    TRISA = 0xFF; TRISC = 0xFF;         /* everything an input; RC0/RC1 belong to the MSSP */
    LATA = 0; LATC = 0;
    leds(0x02u);                        /* red power LED on until the firmware says otherwise */

    SSP1ADD = (uint8_t)(I2C_ADDR << 1);
    SSP1STAT = 0x80;                    /* slew control off */
    SSP1CON2 = 0x01;                    /* SEN: stretch the clock after every received byte */
    SSP1CON3 = 0x00;
    SSP1CON1 = 0x36;                    /* SSPEN, CKP released, I2C slave 7-bit */
    PIR1bits.SSP1IF = 0;

    p2 = PORTA; p1 = p2 & 4u; p2 &= 0x30u;
    if (PORTCbits.RC2) { p1 |= 2u; }

    for (;;)
    {
        enc();
        if (PIR1bits.SSP1IF) { i2c_event(); }
        else if (a1 != 0)    { add1(); }
        else if (a2 != 0)    { add2(); }
    }
}
