/*
 * Double-buffered 1-bit VGA driver, 640x480 at about 60 Hz
 * Adapted from Hunter Adams / Bruce Land's vga16_graphics_v3
 *
 * Each row holds 80 bytes; bit 0 is the leftmost pixel in each byte.
 * Pixels drive GPIO 21, giving red on black.
 * Pixel and line drawing treat nonzero colors as lit.
 * Text drawing sets glyph pixels and ignores both color arguments.
 */

#ifndef VGA1_GRAPHICS_H
#define VGA1_GRAPHICS_H

enum vga_pins {HSYNC=16, VSYNC, LO_GRN, HI_GRN, BLUE_PIN, RED_PIN} ;

// Retain the original color names for compatibility.
enum colors {BLACK, DARK_GREEN, MED_GREEN, GREEN,
             DARK_BLUE, BLUE, LIGHT_BLUE, CYAN,
             RED, DARK_ORANGE, ORANGE, YELLOW,
             MAGENTA, PINK, LIGHT_PINK, WHITE} ;

#define VGA_ROW_BYTES 80

// DMA updates this pointer when selecting the next draw buffer.
extern char *current_draw_buffer ;

void initVGA(void) ;
int  draw_start_signal(void) ;
void clearLowFrame(short top, short c) ;
void drawPixel(short x, short y, char color) ;
void drawHLine(int x, int y, int w, char color) ;
int  drawTextAscii(short x, short y, char *str, char color, char bgcolor) ;

#endif