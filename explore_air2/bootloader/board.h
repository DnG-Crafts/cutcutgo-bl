/*
 * CutcutGo bootloader, Cricut Explore Air 2 (main board HLM-84-102, PIC24FJ128GB106).
 *
 * Pins found on the bench on 2026-12-06. Buttons are active low with pull-ups on the board; LEDs are active high.
 */
#ifndef BOARD_H
#define BOARD_H

#include <xc.h>

/* Buttons */
#define BTN_POWER_PRESSED()   (PORTFbits.RF3 == 0)    /* pin 33 */
#define BTN_LOAD_PRESSED()    (PORTCbits.RC12 == 0)   /* pin 39 (OSCI, no crystal on this board) */
#define BTN_GO_PRESSED()      (PORTBbits.RB13 == 0)   /* pin 28, the Cricut logo; only ~0.1-0.5 V when pressed */
#define BTN_PAUSE_PRESSED()   (PORTBbits.RB12 == 0)   /* pin 27 */

/* LEDs. Pin 5 RG7 is really the enable for U101 (the PIC16 that drives the power-ring and Load
 * LEDs and counts the encoders): high = U101 runs, which shows red through U101. It has a pull-up. */
#define LED_RED(on)    (LATGbits.LATG7  = (on))       /* pin 5, U101 enable */
#define LED_BLUE(on)   (LATCbits.LATC14 = (on))       /* pin 48, power button blue */
#define LED_PAUSE(on)  (LATBbits.LATB10 = (on))       /* pin 23 */
#define LED_GO(on)     (LATBbits.LATB11 = (on))       /* pin 24, Cricut logo */
#define LED_PAUSE_TOGGLE() (LATBbits.LATB10 ^= 1)
/* Holder home sensors (traced 2026-12-10), inputs only, never drive them:
 *   pin 29 RB14 = pen home sensor (about 3.0 V at the top, 0.2 V below)
 *   pin 40 RC15 = blade home sensor (1 at the top, 0 below) */
#define PEN_AT_TOP()    (PORTBbits.RB14 != 0)
#define BLADE_AT_TOP()  (PORTCbits.RC15 != 0)

/*
 * Flash layout (program-memory addresses, 2 per instruction):
 *   0x000000-0x0001FF  reset vector + interrupt tables (the bootloader's)
 *   0x000200-APP_BASE  bootloader
 *   APP_BASE           application: GOTO to its startup code
 *   APP_BASE+4+4*k     application: GOTO to the handler of interrupt vector k (k = 0..125);
 *                      the bootloader's vector table points every vector here
 *   ..APP_END          application
 *   0x015400-0x0157FF  last page: configuration words, never written by the bootloader
 * In UF2/hex files addresses are bytes: 2 x the program address, 4 bytes per instruction
 * (the 4th, "phantom" byte is ignored).
 */
#define APP_BASE        0x2000UL
#define APP_END         0x15400UL
#define FLASH_PAGE      0x400UL      /* erase page: 512 instructions */
#define FLASH_ROW       0x80UL       /* write row: 64 instructions = one 256-byte UF2 payload */

/* UF2 family accepted. Firmware for the PIC32 Cricuts uses other families and is refused. */
#define UF2_FAMILYID    0x45413250UL /* "EA2P", written as ccg's "MKMC" = 0x4d4b4d43 */

/* How long the power button must be held to switch on, and in the bootloader to restart. */
#define POWER_HOLD_MS   1000UL
#define RESET_HOLD_MS   4000UL

/*
 * The application can ask for the bootloader: write BL_MAGIC0/1 to the two words at
 * BL_MAGIC_ADDR, then execute RESET. The bootloader then starts the USB drive at once.
 */
#define BL_MAGIC_ADDR   0x0800
#define BL_MAGIC0       0xB007u
#define BL_MAGIC1       0x10ADu

#endif
