// src/modes/af_oled.cpp — SSD1306 128x32 I2C, bit-bang, Core 0.  
#include "af_oled.h"  
#include "../af_config.h"  
#include "../af_dsp.h"  
#include "rtty_rx.h"   // rttydec_f_mark/f_space — центр RTTY в статусе  
#include "rtty_tx.h"   // rttytx_center_hz — центр RTTY TX в статусе  
#include "cw_tx.h"     // cwtx_tone_hz — тон CW TX в статусе  
#include "tt_gen.h"    // tt_gen_f1_hz/f2_hz — частоты двухтональника в статусе    
#include "../af_tx.h"   // af_tx_lo_hz/af_tx_hi_hz — полоса TX в big-режиме  
  
// ---------------------------------------------------------------------------  
// Шрифт 5x7, ASCII 0x20..0x7F (классический SSD1306 font, column-major)  
// ---------------------------------------------------------------------------  
static const uint8_t FONT5x7[][5] = {  
    {0x00,0x00,0x00,0x00,0x00}, // ' '  
    {0x00,0x00,0x5F,0x00,0x00}, // '!'  
    {0x00,0x07,0x00,0x07,0x00}, // '"'  
    {0x14,0x7F,0x14,0x7F,0x14}, // '#'  
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$'  
    {0x23,0x13,0x08,0x64,0x62}, // '%'  
    {0x36,0x49,0x55,0x22,0x50}, // '&'  
    {0x00,0x05,0x03,0x00,0x00}, // '''  
    {0x00,0x1C,0x22,0x41,0x00}, // '('  
    {0x00,0x41,0x22,0x1C,0x00}, // ')'  
    {0x14,0x08,0x3E,0x08,0x14}, // '*'  
    {0x08,0x08,0x3E,0x08,0x08}, // '+'  
    {0x00,0x50,0x30,0x00,0x00}, // ','  
    {0x08,0x08,0x08,0x08,0x08}, // '-'  
    {0x00,0x60,0x60,0x00,0x00}, // '.'  
    {0x20,0x10,0x08,0x04,0x02}, // '/'  
    {0x3E,0x51,0x49,0x45,0x3E}, // '0'  
    {0x00,0x42,0x7F,0x40,0x00}, // '1'  
    {0x42,0x61,0x51,0x49,0x46}, // '2'  
    {0x21,0x41,0x45,0x4B,0x31}, // '3'  
    {0x18,0x14,0x12,0x7F,0x10}, // '4'  
    {0x27,0x45,0x45,0x45,0x39}, // '5'  
    {0x3C,0x4A,0x49,0x49,0x30}, // '6'  
    {0x01,0x71,0x09,0x05,0x03}, // '7'  
    {0x36,0x49,0x49,0x49,0x36}, // '8'  
    {0x06,0x49,0x49,0x29,0x1E}, // '9'  
    {0x00,0x36,0x36,0x00,0x00}, // ':'  
    {0x00,0x56,0x36,0x00,0x00}, // ';'  
    {0x08,0x14,0x22,0x41,0x00}, // '<'  
    {0x14,0x14,0x14,0x14,0x14}, // '='  
    {0x00,0x41,0x22,0x14,0x08}, // '>'  
    {0x02,0x01,0x51,0x09,0x06}, // '?'  
    {0x32,0x49,0x79,0x41,0x3E}, // '@'  
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A'  
    {0x7F,0x49,0x49,0x49,0x36}, // 'B'  
    {0x3E,0x41,0x41,0x41,0x22}, // 'C'  
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D'  
    {0x7F,0x49,0x49,0x49,0x41}, // 'E'  
    {0x7F,0x09,0x09,0x09,0x01}, // 'F'  
    {0x3E,0x41,0x49,0x49,0x7A}, // 'G'  
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H'  
    {0x00,0x41,0x7F,0x41,0x00}, // 'I'  
    {0x20,0x40,0x41,0x3F,0x01}, // 'J'  
    {0x7F,0x08,0x14,0x22,0x41}, // 'K'  
    {0x7F,0x40,0x40,0x40,0x40}, // 'L'  
    {0x7F,0x02,0x0C,0x02,0x7F}, // 'M'  
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N'  
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O'  
    {0x7F,0x09,0x09,0x09,0x06}, // 'P'  
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q'  
    {0x7F,0x09,0x19,0x29,0x46}, // 'R'  
    {0x46,0x49,0x49,0x49,0x31}, // 'S'  
    {0x01,0x01,0x7F,0x01,0x01}, // 'T'  
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U'  
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V'  
    {0x3F,0x40,0x38,0x40,0x3F}, // 'W'  
    {0x63,0x14,0x08,0x14,0x63}, // 'X'  
    {0x07,0x08,0x70,0x08,0x07}, // 'Y'  
    {0x61,0x51,0x49,0x45,0x43}, // 'Z'  
    {0x00,0x7F,0x41,0x41,0x00}, // '['  
    {0x02,0x04,0x08,0x10,0x20}, // '\'  
    {0x00,0x41,0x41,0x7F,0x00}, // ']'  
    {0x04,0x02,0x01,0x02,0x04}, // '^'  
    {0x40,0x40,0x40,0x40,0x40}, // '_'  
    {0x00,0x01,0x02,0x04,0x00}, // '`'  
    {0x20,0x54,0x54,0x54,0x78}, // 'a'  
    {0x7F,0x48,0x44,0x44,0x38}, // 'b'  
    {0x38,0x44,0x44,0x44,0x20}, // 'c'  
    {0x38,0x44,0x44,0x48,0x7F}, // 'd'  
    {0x38,0x54,0x54,0x54,0x18}, // 'e'  
    {0x08,0x7E,0x09,0x01,0x02}, // 'f'  
    {0x0C,0x52,0x52,0x52,0x3E}, // 'g'  
    {0x7F,0x08,0x04,0x04,0x78}, // 'h'  
    {0x00,0x44,0x7D,0x40,0x00}, // 'i'  
    {0x20,0x40,0x44,0x3D,0x00}, // 'j'  
    {0x7F,0x10,0x28,0x44,0x00}, // 'k'  
    {0x00,0x41,0x7F,0x40,0x00}, // 'l'  
    {0x7C,0x04,0x18,0x04,0x78}, // 'm'  
    {0x7C,0x08,0x04,0x04,0x78}, // 'n'  
    {0x38,0x44,0x44,0x44,0x38}, // 'o'  
    {0x7C,0x14,0x14,0x14,0x08}, // 'p'  
    {0x08,0x14,0x14,0x18,0x7C}, // 'q'  
    {0x7C,0x08,0x04,0x04,0x08}, // 'r'  
    {0x48,0x54,0x54,0x54,0x20}, // 's'  
    {0x04,0x3F,0x44,0x40,0x20}, // 't'  
    {0x3C,0x40,0x40,0x20,0x7C}, // 'u'  
    {0x1C,0x20,0x40,0x20,0x1C}, // 'v'  
    {0x3C,0x40,0x30,0x40,0x3C}, // 'w'  
    {0x44,0x28,0x10,0x28,0x44}, // 'x'  
    {0x0C,0x50,0x50,0x50,0x3C}, // 'y'  
    {0x44,0x64,0x54,0x4C,0x44}, // 'z'  
    {0x00,0x08,0x36,0x41,0x00}, // '{'  
    {0x00,0x00,0x7F,0x00,0x00}, // '|'  
    {0x00,0x41,0x36,0x08,0x00}, // '}'  
    {0x10,0x08,0x08,0x10,0x08}, // '~'  
};  

// ---------------------------------------------------------------------------  
// Кириллица 5x7: А..Я (0..31), а..я (32..63), Ё=64, ё=65  
// ---------------------------------------------------------------------------  
static const uint8_t FONT5x7_RU[][5] = {  
    {0x7C,0x12,0x11,0x12,0x7C}, // А  
    {0x7F,0x49,0x49,0x49,0x33}, // Б  
    {0x7F,0x49,0x49,0x49,0x36}, // В  
    {0x7F,0x01,0x01,0x01,0x01}, // Г
    {0x60,0x1E,0x11,0x1F,0x60}, // Д  
    {0x7F,0x49,0x49,0x49,0x41}, // Е  
    {0x77,0x08,0x7F,0x08,0x77}, // Ж  
    {0x22,0x41,0x49,0x49,0x36}, // З  
    {0x7F,0x10,0x08,0x04,0x7F}, // И    
    {0x7F,0x11,0x0A,0x04,0x7F}, // Й — И + галочка (бит0 в col1, бит1 в col2)  
    {0x7F,0x08,0x14,0x22,0x41}, // К  
    {0x20,0x40,0x3F,0x01,0x7F}, // Л  
    {0x7F,0x02,0x0C,0x02,0x7F}, // М  
    {0x7F,0x08,0x08,0x08,0x7F}, // Н  
    {0x3E,0x41,0x41,0x41,0x3E}, // О  
    {0x7F,0x01,0x01,0x01,0x7F}, // П    
    {0x7F,0x09,0x09,0x09,0x06}, // Р  
    {0x3E,0x41,0x41,0x41,0x22}, // С  
    {0x01,0x01,0x7F,0x01,0x01}, // Т  
    {0x47,0x28,0x10,0x08,0x07}, // У  
    {0x1C,0x22,0x7F,0x22,0x1C}, // Ф  
    {0x63,0x14,0x08,0x14,0x63}, // Х  
    {0x7F,0x40,0x40,0x40,0xFF}, // Ц  
    {0x07,0x08,0x08,0x08,0x7F}, // Ч  
    {0x7F,0x40,0x7F,0x40,0x7F}, // Ш  
    {0x7F,0x40,0x7F,0x40,0xFF}, // Щ  
    {0x01,0x7F,0x48,0x48,0x30}, // Ъ  
    {0x7F,0x48,0x48,0x30,0x7F}, // Ы  
    {0x7F,0x48,0x48,0x48,0x30}, // Ь  
    {0x00,0x41,0x49,0x49,0x3F}, // Э
    {0x7F,0x08,0x3E,0x41,0x3E}, // Ю  
    {0x46,0x29,0x19,0x09,0x7F}, // Я  
    {0x20,0x54,0x54,0x54,0x78}, // а  
    {0x38,0x44,0x44,0x44,0x28}, // б  
    {0x38,0x54,0x54,0x54,0x18}, // в  
    {0x7C,0x04,0x04,0x04,0x04}, // г  
    {0x60,0x3C,0x24,0x24,0x3C}, // д  
    {0x38,0x54,0x54,0x54,0x18}, // е  
    {0x6C,0x10,0x7C,0x10,0x6C}, // ж  
    {0x44,0x44,0x54,0x54,0x28}, // з  
    {0x7C,0x20,0x10,0x08,0x7C}, // и  
    {0x7C,0x21,0x10,0x09,0x7C}, // й  
    {0x7C,0x10,0x28,0x44,0x00}, // к  
    {0x20,0x40,0x3C,0x04,0x7C}, // л  
    {0x7C,0x08,0x10,0x08,0x7C}, // м  
    {0x7C,0x10,0x10,0x10,0x7C}, // н  
    {0x38,0x44,0x44,0x44,0x38}, // о  
    {0x7C,0x04,0x04,0x04,0x7C}, // п    
    {0xFC,0x24,0x24,0x24,0x18}, // р  
    {0x38,0x44,0x44,0x44,0x28}, // с  
    {0x04,0x04,0x7C,0x04,0x04}, // т  
    {0x9C,0x50,0x50,0x50,0x3C}, // у  
    {0x30,0x48,0xFE,0x49,0x30}, // ф  
    {0x44,0x28,0x10,0x28,0x44}, // х  
    {0x7C,0x40,0x40,0x40,0xFC}, // ц  
    {0x0C,0x10,0x10,0x10,0x7C}, // ч  
    {0x7C,0x40,0x7C,0x40,0x7C}, // ш  
    {0x7C,0x40,0x7C,0x40,0xFC}, // щ  
    {0x04,0x7C,0x50,0x50,0x20}, // ъ  
    {0x7C,0x50,0x50,0x20,0x7C}, // ы  
    {0x7C,0x50,0x50,0x50,0x20}, // ь  
    {0x28,0x44,0x54,0x54,0x38}, // э  
    {0x7C,0x10,0x38,0x44,0x38}, // ю  
    {0x48,0x54,0x34,0x14,0x7C}, // я  
    {0x7F,0x4B,0x49,0x4B,0x41}, // Ё — Е + две точки сверху  
    {0x38,0x56,0x54,0x56,0x18}, // ё — е + две точки сверху  
};  

// ---------------------------------------------------------------------------  
// Шрифт 16x24: '0'..'9','-' — 11 глифов, [16 колонок][3 страницы].  
// Формат как у GDDRAM: page0 = верхние 8 px, бит0 = верхний пиксель.  
// ---------------------------------------------------------------------------  

static const uint8_t FONT16x24[][16][3] = {
    { // '0'
        {0x00,0x00,0x00}, {0x00,0x7F,0x00}, {0xE0,0xFF,0x03}, {0xF8,0xFF,0x0F},
        {0xFC,0x80,0x1F}, {0x3E,0x00,0x3E}, {0x1E,0x00,0x3C}, {0x0E,0x00,0x38},
        {0x0E,0x00,0x38}, {0x0E,0x00,0x38}, {0x1E,0x00,0x3C}, {0x7C,0x00,0x1F},
        {0xF8,0xFF,0x0F}, {0xF0,0xFF,0x07}, {0x80,0xFF,0x00}, {0x00,0x00,0x00},
    },
    { // '1'
        {0x00,0x00,0x00}, {0x30,0x00,0x10}, {0x78,0x00,0x38}, {0x78,0x00,0x38},
        {0x78,0x00,0x38}, {0x3C,0x00,0x38}, {0x7C,0x00,0x3C}, {0xFE,0xFF,0x3F},
        {0xFE,0xFF,0x3F}, {0xFE,0xFF,0x3F}, {0x00,0x00,0x38}, {0x00,0x00,0x38},
        {0x00,0x00,0x38}, {0x00,0x00,0x38}, {0x00,0x00,0x38}, {0x00,0x00,0x00},
    },
    { // '2'
        {0x00,0x00,0x38}, {0xE0,0x00,0x3C}, {0xF8,0x00,0x3E}, {0xF8,0x00,0x3F},
        {0x3C,0x80,0x3F}, {0x1E,0xC0,0x3F}, {0x0E,0xE0,0x3B}, {0x0E,0xF0,0x39},
        {0x0E,0xF0,0x38}, {0x0E,0x7C,0x38}, {0x1E,0x3E,0x38}, {0x3C,0x1F,0x38},
        {0xF8,0x1F,0x38}, {0xF0,0x07,0x38}, {0xC0,0x01,0x30}, {0x00,0x00,0x00},
    },
    { // '3'
        {0x00,0x00,0x00}, {0x00,0x00,0x0C}, {0x18,0x00,0x1C}, {0x1C,0x00,0x3C},
        {0x1C,0x00,0x38}, {0x0E,0x00,0x38}, {0x0E,0x1C,0x38}, {0x0E,0x1C,0x38},
        {0x0E,0x1C,0x38}, {0x0E,0x1C,0x38}, {0x1E,0x3E,0x38}, {0x3C,0x7F,0x3C},
        {0xF8,0xFF,0x1F}, {0xF8,0xF7,0x0F}, {0xE0,0xE1,0x07}, {0x00,0x80,0x01},
    },
    { // '4'
        {0x00,0x00,0x00}, {0x00,0xC0,0x01}, {0x00,0xF0,0x03}, {0x00,0xFC,0x01},
        {0x00,0xFF,0x01}, {0x80,0xFF,0x01}, {0xE0,0x8F,0x11}, {0xF8,0x83,0x39},
        {0xFE,0xC1,0x39}, {0xFE,0xC0,0x3B}, {0xFE,0xFF,0x3F}, {0xFE,0xFF,0x3F},
        {0xFE,0xFF,0x3F}, {0x00,0xC0,0x39}, {0x00,0x80,0x11}, {0x00,0x00,0x00},
    },
    { // '5'
        {0x00,0x00,0x00}, {0x00,0x00,0x0C}, {0xFE,0x0F,0x1C}, {0xFE,0x1F,0x3C},
        {0xFE,0x1F,0x38}, {0xDE,0x0F,0x38}, {0x0E,0x0E,0x38}, {0x0E,0x0E,0x38},
        {0x0E,0x0E,0x38}, {0x0E,0x0E,0x38}, {0x0E,0x0E,0x38}, {0x0E,0x1E,0x3C},
        {0x0E,0xFC,0x1F}, {0x0E,0xFC,0x0F}, {0x00,0xF0,0x07}, {0x00,0xC0,0x01},
    },
    { // '6'
        {0x00,0x7C,0x00}, {0x00,0xFF,0x01}, {0xC0,0xFF,0x0F}, {0xE0,0xFF,0x1F},
        {0xF0,0xFF,0x3F}, {0x78,0x3C,0x7C}, {0x38,0x1E,0x78}, {0x3C,0x0E,0x70},
        {0x1E,0x0E,0x70}, {0x0E,0x0E,0x70}, {0x0E,0x1E,0x70}, {0x0E,0x3E,0x7C},
        {0x0E,0xFC,0x3F}, {0x0E,0xF8,0x1F}, {0x0E,0xF0,0x0F}, {0x0C,0xE0,0x07},
    },
    { // '7'
        {0x00,0x00,0x00}, {0x1E,0x00,0x00}, {0x3E,0x00,0x00}, {0x1E,0x00,0x00},
        {0x0E,0x00,0x00}, {0x0E,0x00,0x00}, {0x0E,0x00,0x08}, {0x0E,0x00,0x3F},
        {0x0E,0xC0,0x3F}, {0x0E,0xFC,0x0F}, {0x8E,0xFF,0x01}, {0xFE,0x3F,0x00},
        {0xFE,0x07,0x00}, {0xFE,0x00,0x00}, {0x1E,0x00,0x00}, {0x00,0x00,0x00},
    },
    { // '8'
        {0x00,0x00,0x00}, {0x00,0x80,0x03}, {0xF0,0xE3,0x0F}, {0xF8,0xFF,0x0F},
        {0xFC,0x7F,0x1E}, {0x1E,0x3E,0x3C}, {0x0E,0x1C,0x38}, {0x0E,0x1C,0x38},
        {0x0E,0x1C,0x38}, {0x0E,0x1C,0x38}, {0x1E,0x3E,0x38}, {0x3C,0x7F,0x1C},
        {0xF8,0xFF,0x1F}, {0xF8,0xF3,0x0F}, {0xE0,0xC1,0x07}, {0x00,0x00,0x00},
    },
    { // '9'
        {0x80,0x03,0x00}, {0xE0,0x07,0x30}, {0xF8,0x1F,0x70}, {0xFC,0x3F,0x70},
        {0x3E,0x3C,0x70}, {0x1E,0x78,0x70}, {0x0E,0x70,0x70}, {0x0E,0x70,0x78},
        {0x0E,0x70,0x78}, {0x1E,0x78,0x3C}, {0x3E,0x7C,0x1E}, {0x7C,0xFE,0x1F},
        {0xF8,0xFF,0x0F}, {0xF0,0xFF,0x07}, {0xC0,0xFF,0x01}, {0x00,0xFF,0x00},
    },
    { // '-'
        {0x00,0x1C,0x00}, {0x00,0x1C,0x00}, {0x00,0x1C,0x00}, {0x00,0x1C,0x00},
        {0x00,0x1C,0x00}, {0x00,0x1C,0x00}, {0x00,0x1C,0x00}, {0x00,0x1C,0x00},
        {0x00,0x1C,0x00}, {0x00,0x1C,0x00}, {0x00,0x1C,0x00}, {0x00,0x1C,0x00},
        {0x00,0x1C,0x00}, {0x00,0x1C,0x00}, {0x00,0x1C,0x00}, {0x00,0x00,0x00},
    },
};



static uint8_t font16_idx(char c) {          // '0'..'9' -> 0..9, '-' -> 10  
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0');  
    return 10;                               // всё остальное — минус  
}  

// ---------------------------------------------------------------------------  
// Состояние  
// ---------------------------------------------------------------------------  
static bool     oled_ok;                    // модуль ответил на адрес  
static bool     oled_dirty;                 // буфер изменился — нужна перерисовка  
static uint32_t oled_last_ms;               // троттлинг перерисовки  
static char     oled_lines[AF_OLED_ROWS][AF_OLED_COLS + 1];  // текстовый буфер  
static uint8_t  oled_col;                   // позиция в текущей строке скролла    
static uint8_t  oled_utf8_hi;               // первый байт UTF-8 (0xD0/0xD1), 0 = нет    
static char     oled_status_prev[AF_OLED_COLS];   // прошлая строка 0 — для dirty-on-change  
static char     oled_big_prev[12];                // прошлая big-строка ("100-3100")  
static bool     oled_big_mode;                    // текущий режим рендера  
  
// ---------------------------------------------------------------------------  
// Bit-bang I2C (open-drain: 0 = output low, 1 = input с внешней подтяжкой)  
// ---------------------------------------------------------------------------  
static inline void sda_low(void)  { pinMode(AF_OLED_SDA_PIN, OUTPUT); digitalWrite(AF_OLED_SDA_PIN, LOW); }  
static inline void sda_rel(void)  { pinMode(AF_OLED_SDA_PIN, INPUT_PULLUP); }  
static inline void scl_low(void)  { pinMode(AF_OLED_SCL_PIN, OUTPUT); digitalWrite(AF_OLED_SCL_PIN, LOW); }  
static inline void scl_rel(void)  { pinMode(AF_OLED_SCL_PIN, INPUT_PULLUP); }  
static inline bool sda_rd(void)   { return digitalRead(AF_OLED_SDA_PIN); }  
  
static void i2c_start(void) {  
    sda_rel(); scl_rel(); delayMicroseconds(2);  
    sda_low(); delayMicroseconds(2);  
    scl_low(); delayMicroseconds(2);  
}  
static void i2c_stop(void) {  
    sda_low(); delayMicroseconds(2);  
    scl_rel(); delayMicroseconds(2);  
    sda_rel(); delayMicroseconds(2);  
}  
static bool i2c_write(uint8_t b) {          // true = ACK  
    for (int i = 7; i >= 0; i--) {  
        if (b & (1 << i)) sda_rel(); else sda_low();  
        delayMicroseconds(1);  
        scl_rel(); delayMicroseconds(2);  
        scl_low(); delayMicroseconds(1);  
    }  
    sda_rel(); delayMicroseconds(1);  
    scl_rel(); delayMicroseconds(1);  
    bool ack = !sda_rd();  
    scl_low(); delayMicroseconds(1);  
    return ack;  
}  
  
// ---------------------------------------------------------------------------  
// SSD1306 primitives  
// ---------------------------------------------------------------------------  
static bool oled_cmd(uint8_t c) {  
    i2c_start();  
    if (!i2c_write(AF_OLED_ADDR << 1)) { i2c_stop(); return false; }  
    i2c_write(0x00);                        // Co=0, D/C=0 — команда  
    i2c_write(c);  
    i2c_stop();  
    return true;  
}  
  
static void oled_data(const uint8_t* d, uint16_t n) {  
    i2c_start();  
    i2c_write(AF_OLED_ADDR << 1);  
    i2c_write(0x40);                        // Co=0, D/C=1 — данные  
    for (uint16_t i = 0; i < n; i++) i2c_write(d[i]);  
    i2c_stop();  
}  
  
// ---------------------------------------------------------------------------  
// Рендер текстового буфера -> GDDRAM (page mode, 4 страницы по 8 px)  
// ---------------------------------------------------------------------------  
static void oled_render(void) {  
    for (uint8_t page = 0; page < AF_OLED_ROWS; page++) {  
        oled_cmd(0xB0 + page);              // page address  
        oled_cmd(0x00);                     // col low  
        oled_cmd(0x10);                     // col high  
        uint8_t buf[AF_OLED_W];  
        for (uint8_t col = 0; col < AF_OLED_COLS; col++) {  
            uint8_t c = (uint8_t)oled_lines[page][col];    
            const uint8_t* g;    
            if (c >= 0x80 && c < 0x80 + 66)      g = FONT5x7_RU[c - 0x80];   // кириллица    
            else if (c >= 0x20 && c <= 0x7E)     g = FONT5x7[c - 0x20];      // ASCII    
            else                                 g = FONT5x7[0];             // пробел    
            for (uint8_t k = 0; k < 5; k++) buf[col * 6 + k] = g[k];  
            buf[col * 6 + 5] = 0x00;        // межсимвольный зазор  
        }  
        buf[126] = 0; buf[127] = 0;  
        oled_data(buf, AF_OLED_W);  
    }  
}  

// ---------------------------------------------------------------------------  
// Крупная полоса: 8 символов x 16 px на страницах 1..3, страница 0 — статус.  
// ---------------------------------------------------------------------------  
// Страница 0 — текстовый рендер строки статуса (128 байт).    
static void oled_render_page0(void) {    
    oled_cmd(0xB0); oled_cmd(0x00); oled_cmd(0x10);    
    uint8_t buf[AF_OLED_W];    
    for (uint8_t col = 0; col < AF_OLED_COLS; col++) {    
        uint8_t c = (uint8_t)oled_lines[0][col];    
        const uint8_t* g;    
        if (c >= 0x80 && c < 0x80 + 66)  g = FONT5x7_RU[c - 0x80];    
        else if (c >= 0x20 && c <= 0x7E) g = FONT5x7[c - 0x20];    
        else                             g = FONT5x7[0];    
        for (uint8_t k = 0; k < 5; k++) buf[col * 6 + k] = g[k];    
        buf[col * 6 + 5] = 0x00;    
    }    
    buf[126] = 0; buf[127] = 0;    
    oled_data(buf, AF_OLED_W);    
}    
  
// Страницы 1..3 — крупные цифры полосы (384 байта).    
static void oled_render_big_pages(const char* s) {  // s = "100-3100", <= 8 символов    
    for (uint8_t page = 1; page < AF_OLED_ROWS; page++) {    
        oled_cmd(0xB0 + page); oled_cmd(0x00); oled_cmd(0x10);    
        uint8_t buf[AF_OLED_W];    
        for (uint8_t i = 0; i < 8; i++) {    
            char c = s[i] ? s[i] : ' ';    
            const uint8_t (*g)[3] = (c == ' ') ? NULL : FONT16x24[font16_idx(c)];    
            for (uint8_t col = 0; col < 16; col++)    
                buf[i * 16 + col] = g ? g[col][page - 1] : 0x00;    
        }    
        oled_data(buf, AF_OLED_W);    
    }    
}    

// ---------------------------------------------------------------------------  
// API  
// ---------------------------------------------------------------------------  
void af_oled_init(void) {  
    sda_rel(); scl_rel();  
    delay(50);                              // SSD1306 power-up  
    // Проверка присутствия: ACK на адрес  
    i2c_start();  
    oled_ok = i2c_write(AF_OLED_ADDR << 1);  
    i2c_stop();  
    if (!oled_ok) {  
        Serial.printf("# OLED: not found at 0x%02X — disabled\n", AF_OLED_ADDR);  
        return;  
    }  
    // Init-последовательность SSD1306 128x32  
    static const uint8_t init_seq[] = {  
        0xAE,       // display off  
        0xD5, 0x80, // clock div  
        0xA8, 0x1F, // multiplex = 31 (32 строки)  
        0xD3, 0x00, // display offset  
        0x40,       // start line 0  
        0x8D, 0x14, // charge pump on  
        0x20, 0x00, // horizontal addressing  
        0xA1,       // segment remap (flip)  
        0xC8,       // COM scan dec  
        0xDA, 0x02, // COM pins config (128x32)  
        0x81, 0x8F, // contrast  
        0xD9, 0xF1, // precharge  
        0xDB, 0x40, // VCOMH  
        0xA4,       // display from RAM  
        0xA6,       // normal (не инверсия)  
        0xAF,       // display on  
    };  
    for (uint8_t i = 0; i < sizeof(init_seq); i++) oled_cmd(init_seq[i]);    
    memset(oled_status_prev, 0xFF, sizeof(oled_status_prev));  // гарантированный    
    memset(oled_big_prev,    0xFF, sizeof(oled_big_prev));     // первый рендер    
    af_oled_clear();    
    af_oled_status();    
    Serial.printf("# OLED: SSD1306 128x32 @0x%02X ok\n", AF_OLED_ADDR);
}  
  
void af_oled_clear(void) {  
    if (!oled_ok) return;  
    for (uint8_t r = 0; r < AF_OLED_ROWS; r++) {  
        memset(oled_lines[r], ' ', AF_OLED_COLS);  
        oled_lines[r][AF_OLED_COLS] = '\0';  
    }  
    oled_col = 0;  
    if (!oled_big_mode) oled_dirty = true;   // в big-режиме clear скролла не виден  
}  
  
void af_oled_putc(char c) {                 // скролл-вывод в строки 1..3    
    if (!oled_ok) return;    
    uint8_t b = (uint8_t)c;    
    // UTF-8: кириллица = 0xD0 0x90..0xBF (А..п) / 0xD1 0x80..0x8F (р..я),    
    //        Ё = D0 81, ё = D1 91. Кодируем в буфере как 0x80+index.    
    if (oled_utf8_hi) {    
        uint8_t hi = oled_utf8_hi; oled_utf8_hi = 0;    
        if (hi == 0xD0 && b >= 0x90 && b <= 0xBF)      c = (char)(0x80 + (b - 0x90));        // А..п    
        else if (hi == 0xD1 && b >= 0x80 && b <= 0x8F) c = (char)(0x80 + 16 + (b - 0x80));   // р..я    
        else if (hi == 0xD0 && b == 0x81)              c = (char)(0x80 + 64);                // Ё    
        else if (hi == 0xD1 && b == 0x91)              c = (char)(0x80 + 65);                // ё    
        else return;                                   // не кириллица — пропуск    
    } else if (b == 0xD0 || b == 0xD1) {    
        oled_utf8_hi = b; return;                      // ждём второй байт    
    }    
    if (c == '\n' || oled_col >= AF_OLED_COLS) {    
        // скролл вверх: строка 1 <- 2 <- 3  
        memcpy(oled_lines[1], oled_lines[2], AF_OLED_COLS + 1);  
        memcpy(oled_lines[2], oled_lines[3], AF_OLED_COLS + 1);  
        memset(oled_lines[3], ' ', AF_OLED_COLS);  
        oled_lines[3][AF_OLED_COLS] = '\0';  
        oled_col = 0;  
        // В big-режиме строки 1..3 не отображаются — скролл пишется в буфер,  
        // но рендер не будим: иначе любая печать (логи, R|-пуши) гоняла бы  
        // I2C каждые 250 мс — вспышки наводок 4 раза в секунду.  
        if (c == '\n') { if (!oled_big_mode) oled_dirty = true; return; }  
    }  
    oled_lines[3][oled_col++] = c;  
    if (!oled_big_mode) oled_dirty = true;  
}  
  
void af_oled_status(void) {                 // строка 0: режим + полоса + f0    
    if (!oled_ok) return;    
    char tmp[48];    
    if (af_dsp_tt_busy()) {  
        snprintf(tmp, sizeof(tmp), "ПРД TT %lu/%lu",  
                 (unsigned long)tt_gen_f1_hz(),  
                 (unsigned long)tt_gen_f2_hz());  
    } else if (af_dsp_cwtx_busy()) {          
        snprintf(tmp, sizeof(tmp), "ПРД CW %luHz",          
                 (unsigned long)cwtx_tone_hz());          
    } else if (af_dsp_rttytx_busy()) {    
        snprintf(tmp, sizeof(tmp), "ПРД RTTY %luHz",  
                 (unsigned long)rttytx_center_hz());  
    } else if (af_dsp_cw_on()) {       
        snprintf(tmp, sizeof(tmp), "ПРМ CW %luHz",        
                 (unsigned long)af_dsp_cw_freq());        
    } else if (af_dsp_rtty_on()) {          
        snprintf(tmp, sizeof(tmp), "ПРМ RTTY %dHz",          
                 (int)((rttydec_f_mark() + rttydec_f_space()) * 0.5f));           
    } else {         
        snprintf(tmp, sizeof(tmp), "ПРМ %lu-%lu",    
                 (unsigned long)af_dsp_band_lo_hz(),    
                 (unsigned long)af_dsp_band_hi_hz());    
    }    
    // Прогоняем через UTF-8 декодер в строку 0 (временно перенаправляем вывод)    
    memset(oled_lines[0], ' ', AF_OLED_COLS);    
    oled_lines[0][AF_OLED_COLS] = '\0';    
    uint8_t col = 0;    
    uint8_t hi = 0;    
    for (const char* p = tmp; *p && col < AF_OLED_COLS; p++) {    
        uint8_t b = (uint8_t)*p;    
        char c = (char)b;    
        if (hi) {    
            uint8_t h = hi; hi = 0;    
            if (h == 0xD0 && b >= 0x90 && b <= 0xBF)      c = (char)(0x80 + (b - 0x90));    
            else if (h == 0xD1 && b >= 0x80 && b <= 0x8F) c = (char)(0x80 + 16 + (b - 0x80));    
            else if (h == 0xD0 && b == 0x81)              c = (char)(0x80 + 64);    
            else if (h == 0xD1 && b == 0x91)              c = (char)(0x80 + 65);    
            else continue;    
        } else if (b == 0xD0 || b == 0xD1) { hi = b; continue; }    
        oled_lines[0][col++] = c;      
    }      
        // Сравниваем только флаговую часть (ПРМ NR NT NB АРУ: = 17 колонок).  
        // Цифры gain пишутся в буфер, но не вызывают рендер — I2C-трафик  
        // (и наводки на вход) идут только при смене меток/полосы.  
        if (memcmp(oled_lines[0], oled_status_prev, 17) != 0) {  
            memcpy(oled_status_prev, oled_lines[0], AF_OLED_COLS);  
            oled_dirty = true;  
        }  
}      
  
void af_oled_poll(void) {        
    if (!oled_ok) return;        
    // Event-driven: никакого периодического обмена. Каждый вызов только    
    // пересобирает буферы и сравнивает с прошлым состоянием — I2C идёт    
    // исключительно при реальном изменении отображаемого.    
      
    // Idle = нет передачи и нет декодеров RTTY — крупная полоса на весь экран.      
    // В CW-фильтре band_lo/hi = f0±bw/2 — крупно показываем реальную полосу.      
    bool idle = !af_dsp_tt_busy() && !af_dsp_cwtx_busy()      
             && !af_dsp_rttytx_busy() && !af_dsp_rtty_on();      
      
    // В idle строку 0 строит сегментный блок ниже — af_oled_status не вызываем,      
    // иначе она писала бы "ПРМ lo-hi" поверх сегментов и обе перезаписывали      
    // бы друг друга -> dirty каждый цикл (постоянный I2C-трафик).      
    if (!idle)      
        af_oled_status();                 // строка 0 — всегда актуальная          
      
    if (idle) {            
        // Строка 0: метки на фиксированных позициях — горят или погашены.          
        // Раскладка: "ПРМ NR NT NB АРУ:N" — погашенная метка = пробелы.          
        // Кириллица в кодировке буфера (0x80+index):          
        // П=15 Р=16 М=12 Д=4 Н=13 Т=18 Б=1 А=0 У=19.          
        bool tx = af_dsp_tx_on();      
        memset(oled_lines[0], ' ', AF_OLED_COLS);          
        oled_lines[0][AF_OLED_COLS] = '\0';          
        uint8_t col = 0;          
        struct { const char* txt; bool on; } seg[] = {                
            { tx ? "\x8F\x90\x84" : "\x8F\x90\x8C", true },  // ПРД/ПРМ — одна позиция        
            // RX: NR/NT/NB. TX: эти блоки неактивны — вместо них гейт,        
            // компрессор и клиппер TX-тракта (те же позиции).        
            { tx ? "GT" : "NR", tx ? af_tx_gate_on()   : af_dsp_nr_on()    },        
            { tx ? "CP" : "NT", tx ? af_tx_comp_on()   : af_dsp_notch_on() },        
            { tx ? "CL" : "NB", tx ? af_tx_softclip()  : af_dsp_nb_on()    },        
        };                
        for (uint8_t i = 0; i < sizeof(seg)/sizeof(seg[0]); i++) {              
            if (seg[i].on) {              
                for (const char* p = seg[i].txt; *p && col < AF_OLED_COLS; p++)              
                    oled_lines[0][col++] = *p;              
            } else {              
                col += (uint8_t)strlen(seg[i].txt);   // погашена — пропуск позиции              
            }              
            if (col < AF_OLED_COLS) col++;            // пробел между метками              
        }              
        // Последний сегмент: "АРУ:<agc max>" или "РРУ:<gain>".          
        // АРУ — потолок усиления (параметр agc max, в CW — cw agc max),          
        // РРУ — параметр gain. Оба статичны: живое усиление не показываем,          
        // чтобы не гонять I2C и не плодить «хвосты» цифр при перерисовке.          
        {                  
            float g = af_dsp_gain();              
            if (af_dsp_agc_on()) {            
                if (tx)    
                    // TX-АРУ: потолок в x10 (200 = 20x) — показываем множитель.    
                    g = (float)af_tx_agcmax() / 10.0f;    
                else    
                    // RX agc max хранится как множитель (600 = x600) — как есть,    
                    // без *100: иначе 600*100=60000 обрезается до "6000".    
                    g = af_dsp_cw_on() ? af_dsp_cw_agcmax() : af_dsp_agcmax();    
            }                            
            char gbuf[12];                  
            snprintf(gbuf, sizeof(gbuf), "\x80\x90\x93:%u",   // АРУ:N          
                     (unsigned)(g + 0.5f));                  
            if (!af_dsp_agc_on()) gbuf[0] = (char)0x90;       // А->Р: РРУ:N          
            for (const char* p = gbuf; *p && col < AF_OLED_COLS; p++)                  
                oled_lines[0][col++] = (uint8_t)*p;                  
        }                  
        // Событие 1: смена меток — рендерим ТОЛЬКО страницу 0 (128 байт).    
        // Сравнение по 17 колонкам: цифры gain пишутся в буфер, но не    
        // вызывают рендер — живое усиление АРУ не гоняет I2C.    
        bool status_chg = (memcmp(oled_lines[0], oled_status_prev, 17) != 0);    
        if (status_chg)    
            memcpy(oled_status_prev, oled_lines[0], AF_OLED_COLS);    
      
        // Событие 2: смена полосы — рендерим ТОЛЬКО страницы 1..3 (384 байта).    
        char big[12];        
        if (tx)                                   // в TX крупно — полоса TX-тракта      
            snprintf(big, sizeof(big), "%lu-%lu",        
                     (unsigned long)af_tx_lo_hz(),        
                     (unsigned long)af_tx_hi_hz());        
        else      
            snprintf(big, sizeof(big), "%lu-%lu",        
                     (unsigned long)af_dsp_band_lo_hz(),        
                     (unsigned long)af_dsp_band_hi_hz());        
        bool big_chg = (strcmp(big, oled_big_prev) != 0);    
        if (big_chg)    
            memcpy(oled_big_prev, big, sizeof(big));    
      
        if (!oled_big_mode) {               // вход в big — полный рендер    
            oled_big_mode = true;    
            oled_render_page0();    
            oled_render_big_pages(big);    
        } else {    
            if (status_chg) oled_render_page0();        // только метки    
            if (big_chg)    oled_render_big_pages(big); // только цифры    
        }    
        return;      
    }      
    
    if (oled_big_mode) {                  // выход из big — принудительный рендер    
        oled_big_mode = false;    
        oled_big_prev[0] = '\0';    
        oled_dirty = true;    
    }    
    if (!oled_dirty) return;              // (status сам ставит dirty)        
    oled_dirty = false;        
    oled_render();        
}        
  
bool af_oled_present(void) { return oled_ok; }  

// src/modes/af_oled.cpp  
void af_oled_text(const char* s) {      
    while (*s) af_oled_putc(*s++);    
}  