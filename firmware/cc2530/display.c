#include <ioCC2530.h>

#include "Delay.h"
#include "display.h"

typedef unsigned char uint8_t;
#include "OLED_Font.h"

#define OLED_CLOCK P1_2
#define OLED_DATA P1_3
#define OLED_RESET P1_7
#define OLED_DC P0_0
#define OLED_PORT1_MASK 0x8C
#define OLED_PORT0_MASK 0x01
#define OLED_PAGES 8
#define OLED_WIDTH 128
#define GLYPH_WIDTH 8

/* The P6 module has no separate chip-select pin. */
static void writeByte(unsigned char value)
{
  unsigned char bit;
  for (bit = 0; bit < 8; ++bit) {
    OLED_CLOCK = 0;
    OLED_DATA = (value & 0x80) != 0;
    OLED_CLOCK = 1;
    value <<= 1;
  }
}

static void setCursor(unsigned char page, unsigned char column)
{
  /* The original board test starts each page at hardware column 1. */
  ++column;
  OLED_DC = 0;
  writeByte(0xB0 | page);
  writeByte(0x10 | (column >> 4));
  writeByte(column & 0x0F);
  OLED_DC = 1;
}

void OLED_Init(void)
{
  static const unsigned char commands[] = {
    0xAE, 0x00, 0x10, 0x40, 0x81, 0xCF, 0xA1, 0xC8, 0xA6,
    0xA8, 0x3F, 0xD3, 0x00, 0xD5, 0x80, 0xD9, 0xF1,
    0xDA, 0x12, 0xDB, 0x40, 0x20, 0x02, 0x8D, 0x14, 0xA4
  };
  unsigned char i, page, column;

  P1SEL &= ~OLED_PORT1_MASK;
  P0SEL &= ~OLED_PORT0_MASK;
  ADCCFG &= ~OLED_PORT0_MASK;
  OLED_CLOCK = 1;
  OLED_DATA = 0;
  OLED_RESET = 0;
  OLED_DC = 0;
  P1DIR |= OLED_PORT1_MASK;
  P0DIR |= OLED_PORT0_MASK;

  Delay_ms(50);
  OLED_RESET = 1;
  Delay_ms(1);
  for (i = 0; i < sizeof(commands); ++i) writeByte(commands[i]);

  for (page = 0; page < OLED_PAGES; ++page) {
    setCursor(page, 0);
    for (column = 0; column < OLED_WIDTH; ++column) writeByte(0);
  }
  OLED_DC = 0;
  writeByte(0xAF);
}

void OLED_ShowString(unsigned char row, unsigned char column, const char *text)
{
  const char *cursor;
  unsigned char half, cell, glyphIndex, byteIndex;
  unsigned char maxColumns = OLED_WIDTH / GLYPH_WIDTH;

  if (!row || row > OLED_PAGES / 2 || !column || column > maxColumns) return;

  for (half = 0; half < 2; ++half) {
    setCursor((row - 1) * 2 + half, (column - 1) * GLYPH_WIDTH);
    cursor = text;
    for (cell = column; *cursor && cell <= maxColumns; ++cell) {
      glyphIndex = (unsigned char)*cursor++;
      if (glyphIndex < ' ' || glyphIndex > '~') glyphIndex = '?';
      glyphIndex -= ' ';
      for (byteIndex = 0; byteIndex < GLYPH_WIDTH; ++byteIndex) {
        writeByte(OLED_F8x16[glyphIndex][half * GLYPH_WIDTH + byteIndex]);
      }
    }
  }
}

#include "Delay.c"
