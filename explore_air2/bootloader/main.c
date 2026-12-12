/*
 * CutcutGo bootloader for the Cricut Explore Air 2 (PIC24FJ128GB106), ported from
 * cutcutgo-bl for the PIC32 Cricuts (../../cutcutgo_bl.X, by virtualabs). Same behaviour:
 *  - the chip is powered as soon as the machine is plugged in; it waits, "off", until the power
 *    button has been held for POWER_HOLD_MS;
 *  - then it starts the application, unless there is none or Pause is held: then it shows up as
 *    a USB drive (red power LED + Pause LED); copy a .uf2 onto it to update. While writing, the power
 *    LED is purple and Pause blinks; when done, the drive restarts by itself.
 *  - in the drive mode, holding the power button for RESET_HOLD_MS restarts (switches off).
 * The application can also ask for the drive (board.h, BL_MAGIC*).
 *
 * Clock: no crystal on this board, so the internal 8 MHz FRC feeds the 96 MHz USB PLL; the
 * USB code trims the FRC against the host's 1 ms frames.
 */
#include <xc.h>
#include <stdint.h>
#include <stdbool.h>
#include "board.h"
#include "disk.h"
#include "usb_msd.h"

#pragma config WPFP = WPFP511, WPDIS = WPDIS, WPCFG = WPCFGDIS, WPEND = WPENDMEM
#pragma config POSCMOD = NONE, DISUVREG = OFF, IOL1WAY = OFF, OSCIOFNC = ON, FCKSM = CSECMD
#pragma config FNOSC = FRCPLL, PLL_96MHZ = ON, PLLDIV = DIV2, IESO = OFF
#pragma config WDTPS = PS32768, FWPSA = PR128, WINDIS = OFF, FWDTEN = OFF, ICS = PGx1
#pragma config BKBUG = OFF, GWRP = OFF, GCP = OFF, JTAGEN = OFF

static volatile uint16_t bl_magic[2] __attribute__((persistent, address(BL_MAGIC_ADDR)));
static uint32_t ms;

static void board_init(void)
{
    AD1PCFGL = 0xFFFF;                     /* all digital */
    AD1PCFGH = 0xFFFF;
    LED_RED(0); LED_BLUE(0); LED_PAUSE(0); LED_GO(0);
    TRISGbits.TRISG7 = 0;                  /* red off: the machine looks off until power is pressed */
    TRISCbits.TRISC14 = 0;
    TRISBbits.TRISB10 = 0;
    TRISBbits.TRISB11 = 0;
    /* Carriage scan light: it lights while both home-sensor lines (RB14 pen, RC15 blade) are low,
     * e.g. both holders slid down. Holding RB14 high keeps it off (as if the pen were at the top).
     * The bootloader reads no sensors; the application sets RB14 back to an input. */
    LATBbits.LATB14 = 1; TRISBbits.TRISB14 = 0;
    T1CON = 0; PR1 = 1999; TMR1 = 0; T1CON = 0x8010;   /* 1 ms: Fcy/8 = 2 MHz, /2000 */
}

static bool tick(void)
{
    if (!IFS0bits.T1IF) { return false; }
    IFS0bits.T1IF = 0;
    ms++;
    return true;
}

static bool app_present(void)
{
    TBLPAG = (uint16_t)(APP_BASE >> 16);
    return (__builtin_tblrdl((uint16_t)APP_BASE) != 0xFFFFu) ||
           ((__builtin_tblrdh((uint16_t)APP_BASE) & 0xFFu) != 0xFFu);
}

static void __attribute__((noreturn)) restart(void)
{
    usb_msd_stop();
    LED_RED(0); LED_BLUE(0); LED_PAUSE(0); LED_GO(0);
    __asm__ volatile ("reset");
    for (;;) { }
}

static void __attribute__((noreturn)) launch_app(void)
{
    T1CON = 0;
    IFS0bits.T1IF = 0;
    __asm__ volatile ("goto %0" : : "i" (APP_BASE));
    for (;;) { }
}

static void __attribute__((noreturn)) usb_drive(void)
{
    uint32_t held_since = 0;
    bool held = false;

    LED_RED(1);
    LED_PAUSE(1);
    usb_msd_init();
    for (;;)
    {
        usb_msd_poll();
        if (!tick()) { continue; }
        disk_tick_ms(ms);
        if (disk_upload_finished(ms)) { restart(); }
        if (!disk_upload_started() && BTN_POWER_PRESSED())
        {
            if (!held) { held = true; held_since = ms; }
            if ((ms - held_since) >= RESET_HOLD_MS) { restart(); }
        }
        else { held = false; }
    }
}

int main(void)
{
    uint32_t held_ms = 0;
    bool asked = (bl_magic[0] == BL_MAGIC0) && (bl_magic[1] == BL_MAGIC1) && RCONbits.SWR;

    bl_magic[0] = 0;
    bl_magic[1] = 0;
    CLKDIV = 0;                            /* FRC 8 MHz into the PLL, CPU 32 MHz (Fcy 16 MHz) */
    while (!OSCCONbits.LOCK) { }
    board_init();

    if (asked) { usb_drive(); }

    /* Off until the power button has been held long enough. */
    while (held_ms < POWER_HOLD_MS)
    {
        if (tick()) { held_ms = BTN_POWER_PRESSED() ? (held_ms + 1u) : 0u; }
    }

    if (!app_present() || BTN_PAUSE_PRESSED()) { usb_drive(); }
    launch_app();
}
