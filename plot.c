/*
 * Copyright (c) 2019-2026, Dmitry (DiSlord) dislordlive@gmail.com
 * All rights reserved.
 *
 * This is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3, or (at your option)
 * any later version.
 *
 * The software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with GNU Radio; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */

#include <string.h>
#include "ch.h"
#include "hal.h"
#include "chprintf.h"
#include "nanovna.h"

static uint16_t redraw_request = 0; // contains REDRAW_XXX flags

static uint16_t area_width  = AREA_WIDTH_NORMAL;
static uint16_t area_height = AREA_HEIGHT_NORMAL;

// Cell render use spi buffer
static pixel_t *cell_buffer;

// indicate dirty cells (not redraw if cell data not changed)
#define MAX_MARKMAP_X    ((LCD_WIDTH+CELLWIDTH-1)/CELLWIDTH)
#define MAX_MARKMAP_Y    ((LCD_HEIGHT+CELLHEIGHT-1)/CELLHEIGHT)
// Define markmap mask size
#if MAX_MARKMAP_X <= 8
typedef uint8_t map_t;
#elif MAX_MARKMAP_X <= 16
typedef uint16_t map_t;
#elif MAX_MARKMAP_X <= 32
typedef uint32_t map_t;
#endif

// Mark cell to update here
static map_t markmap[MAX_MARKMAP_Y];

// Trace data cache, for faster redraw cells
#define TRACE_INDEX_COUNT (TRACES_MAX+STORED_TRACES)

typedef struct {
  uint16_t x;
  uint16_t y;
} index_t;
static index_t trace_index[TRACE_INDEX_COUNT][SWEEP_POINTS_MAX];

#if 1
// All used in plot v > 0
#define float2int(v) ((int)((v)+0.5f))
#else
static int float2int(float v) {
  if (v < 0) return v - 0.5;
  if (v > 0) return v + 0.5;
  return 0;
}
#endif

//**************************************************************************************
// Plot area draw grid functions
//**************************************************************************************
static int polar_grid(int x, int y) {
  uint32_t d = x*x + y*y;
  if (d > P_RADIUS*P_RADIUS + P_RADIUS) return 0;
  if (d > P_RADIUS*P_RADIUS - P_RADIUS) return 1;
  // vertical and horizontal axis
  if (x == 0 || y == 0) return 1;
  if (d < P_RADIUS*P_RADIUS/25 - P_RADIUS/5) return 0;
  if (d < P_RADIUS*P_RADIUS/25 + P_RADIUS/5) return 1;
  if (d < P_RADIUS*P_RADIUS*4/25 - P_RADIUS*2/5) return 0;
  if (d < P_RADIUS*P_RADIUS*4/25 + P_RADIUS*2/5) return 1;
  // cross sloping lines
  if (x == y || x == -y) return 1;
  if (d < P_RADIUS*P_RADIUS*9/25 - P_RADIUS*3/5) return 0;
  if (d < P_RADIUS*P_RADIUS*9/25 + P_RADIUS*3/5) return 1;
  if (d < P_RADIUS*P_RADIUS*16/25 - P_RADIUS*4/5) return 0;
  if (d < P_RADIUS*P_RADIUS*16/25 + P_RADIUS*4/5) return 1;
  return 0;
}

static void cell_polar_grid(int x0, int y0, int w, int h, pixel_t color) {
  int x, y;
  // offset to center
  x0 -= P_CENTER_X;
  y0 -= P_CENTER_Y;
  for (y = 0; y < h; y++)
    for (x = 0; x < w; x++)
      if (polar_grid(x + x0, y + y0)) cell_buffer[y * CELLWIDTH + x] = color;
}

//**************************************************************************************
//                Render Smith grid
//**************************************************************************************
#if 0
static int circle_inout(int x, int y, int r) {
  int d = x*x + y*y - r*r;
  if (d < -3*r) return  1; // in area
  if (d >  3*r) return -1; // out area
  return 0;                 // draw circle area
}

static int smith_grid(int x, int y) {
  int r = P_RADIUS;
  int d = circle_inout(x, y, r);
  if (d <  0) return 0;               // outer area
  if (d == 0) return 1;               // 1 - outer circle
  if (y == 0) return 1;               // 2 - horizontal axis
  if (y < 0) y = -y; // mirror by y axis
  if (x >= 0) {                       // valid only if x >= 0
    if (x >= r/2) {                   //   valid only if x >= P_RADIUS/2
      // 3 - Constant Reactance Circle: 2j : R/2 = P_RADIUS/2 (mirror by y)
      if (circle_inout(x - r, y - r/2, r/2) == 0) return 1;
      // 4 - Constant Resistance Circle: 3 : R/4 = P_RADIUS/4
      d = circle_inout(x - 3*r/4, y, r/4);
      if (d > 0) return 0;
      if (d == 0) return 1;
    }
    // 5 - Constant Reactance Circle: 1j : R = P_RADIUS  (mirror by y)
    d = circle_inout(x - r, y - r, r);
    if (d == 0) return 1;
    // 6 - Constant Resistance Circle: 1 : R/2
    d = circle_inout(x - r/2, y, r/2);
    if (d > 0) return 0;
    if (d == 0) return 1;
  }
  // 7 - Constant Reactance Circle: 1/2j : R*2  (mirror by y)
  if (circle_inout(x - r, y - r*2, r*2) == 0) return 1;
  // 8 - Constant Resistance Circle: 1/3 : R*3/4
  if (circle_inout(x - r/4, y, r*3/4) == 0) return 1;
  return 0;
}
#else
static int smith_grid(int x, int y) {
  uint16_t r = P_RADIUS;
  uint32_t _r = x*x + y*y;
  int32_t d = _r;
  if (d > r*r + r) return 0;            // outer area
  if (d > r*r - r) return 1;            // 1 - outer circle
  if (y == 0)      return 1;            // 2 - horizontal axis
  if (y <  0) y = -y; // mirror by y axis
  uint32_t r_y = r*y;
  if (x >= 0) {                       // valid only if x >= 0
    if (x >= r/2) {                     //    valid only if x >= P_RADIUS/2
      d = _r - 2*r*x - r_y + r*r + r/2;
      if ((uint32_t)d <= r) return 1;   // 3 - Constant Reactance Circle: 2j : R/2 = P_RADIUS/2 (mirror by y)
      d = _r - (3*r/2)*x + r*r/2 + r/4;
      if (d <    0) return 0;
      if (d <= r/2) return 1;           // 4 - Constant Resistance Circle: 3 : R/4 = P_RADIUS/4
    }
    d = _r - 2*r*x - 2*r_y + r*r + r;
    if ((uint32_t)d <= 2*r) return 1;   // 5 - Constant Reactance Circle: 1j : R = P_RADIUS  (mirror by y)
    d = _r - r*x + r/2;
    if (d <  0) return 0;
    if (d <= r) return 1;               // 6 - Constant Resistance Circle: 1 : R/2
  }
  d = _r - 2*r*x - 4*r_y + r*r + r*2;
  if ((uint32_t)d <= r*4) return 1;     // 7 - Constant Reactance Circle: 1/2j : R*2  (mirror by y)
  d = _r - x*(r/2) - r*r/2 + r*3/4;
  if ((uint32_t)d <= r*3/2) return 1;   // 8 - Constant Resistance Circle: 1/3 : R*3/4
  return 0;
}
#endif

static void cell_smith_grid(int x0, int y0, int w, int h, pixel_t color) {
  int x, y;
  // offset to center
  x0-= P_CENTER_X;
  y0-= P_CENTER_Y;
  for (y = 0; y < h; y++)
    for (x = 0; x < w; x++)
      if (smith_grid(x + x0, y + y0)) cell_buffer[y * CELLWIDTH + x] = color;
}

static void cell_admit_grid(int x0, int y0, int w, int h, pixel_t color) {
  int x, y;
  // offset to center
  x0 = P_CENTER_X - x0;
  y0-= P_CENTER_Y;
  for (y = 0; y < h; y++)
    for (x = 0; x < w; x++)
      if (smith_grid(- x + x0, y + y0)) cell_buffer[y * CELLWIDTH + x] = color;
}

#define GRID_BITS  7          // precision = 1 / 128
static uint16_t grid_offset;  // .GRID_BITS fixed point value
static uint16_t grid_width;   // .GRID_BITS fixed point value

void update_grid(freq_t fstart, freq_t fstop) {
  uint32_t k, N = 4;
  freq_t fspan = fstop - fstart;
  if (fspan == 0) {grid_offset = grid_width = 0; return; }
  freq_t dgrid = 1000000000, grid; // Max grid step = pattern * 1GHz grid
  do {                             // Find appropriate grid step (1, 2, 5 pattern)
    grid = dgrid; k = fspan / grid;
    if (k >= N * 5) {grid*= 5; break;}
    if (k >= N * 2) {grid*= 2; break;}
    if (k >= N * 1) {grid*= 1; break;}
  } while(dgrid/= 10);
  // Calculate offset and grid width in pixel (use .GRID_BITS fixed point values)
  grid_offset = ((uint64_t)(fstart % grid) * (WIDTH << GRID_BITS)) / fspan;
  grid_width  = ((uint64_t)          grid  * (WIDTH << GRID_BITS)) / fspan;
    }

static inline int rectangular_grid_x(uint32_t x) {
  x -= CELLOFFSETX;
  if ((uint32_t)x > WIDTH) return 0;
  if (x == 0 || x == WIDTH) return 1;
  return (((x << GRID_BITS) + grid_offset) % grid_width) < (1<<GRID_BITS);
}

static inline int rectangular_grid_y(uint32_t y) {
  if ((uint32_t)y > HEIGHT) return 0;
  return (y % GRIDY) == 0;
}

//**************************************************************************************
// Cell render functions
//**************************************************************************************
#ifdef __VNA_FAST_RENDER__
// Little faster on easy traces, 8x faster if need lot of clipping and draw long lines
// Bitmaps draw, 2x faster, but limit width <= 32
#include "vna_modules/vna_render.c"
#else
// Little slower on easy traces, but slow if need lot of clip and draw long lines
static inline void cell_drawline(int x0, int y0, int x1, int y1, pixel_t c) {
  if (x0 < 0 && x1 < 0) return;
  if (y0 < 0 && y1 < 0) return;
  if (x0 >= CELLWIDTH && x1 >= CELLWIDTH) return;
  if (y0 >= CELLHEIGHT && y1 >= CELLHEIGHT) return;

  // Modified Bresenham's line algorithm, see https://en.wikipedia.org/wiki/Bresenham%27s_line_algorithm
  // Draw from top to bottom (most graph contain vertical lines)
  if (y1 < y0) { SWAP(int, x0, x1); SWAP(int, y0, y1); }
  int dx = (x0 - x1), sx = 1; if (dx > 0) { dx = -dx; sx = -sx; }
  int dy = (y1 - y0);
  int err = ((dy + dx) < 0 ? -dx : -dy) / 2;
  // Fast skip points while y0 < 0
  if (y0 < 0) {
    while(1){
      int e2 = err;
      if (e2 > dx) { err-= dy; x0+=sx;}
      if (e2 < dy) { err-= dx; y0++; if (y0 == 0) break;}
    }
  }
  // align y by CELLWIDTH for faster calculations
  y0*=CELLWIDTH;
  y1*=CELLWIDTH;
  while (1) {
    if ((uint32_t)x0 < CELLWIDTH)
      cell_buffer[y0 + x0] = c;
    if (x0 + y0 == y1 + x1)
      return;
    int e2 = err;
    if (e2 > dx) { err-= dy; x0+=sx;}
    if (e2 < dy) { err-= dx; y0+=CELLWIDTH; if (y0>=CELLHEIGHT*CELLWIDTH) return;} // stop after cell bottom
  }
}

// Universal but slow
static void cell_blit_bitmap(int32_t x, int32_t y, uint32_t w, uint32_t h, const uint8_t *bmp) {
  int32_t x1, y1;
  if ((x1 = x + w) < 0 || (y1 = y + h) < 0) return;
  if (y1 >= CELLHEIGHT) y1 = CELLHEIGHT;           // clip bottom
  if (y < 0) {bmp-= y*((w+7)>>3); y = 0;}          // clip top
  for (uint8_t bits = 0; y < y1; y++) {
    for (uint32_t r = 0; r < w; r++, bits<<=1) {
      if ((r&7)==0) bits = *bmp++;
      if ((0x80 & bits) == 0) continue;            // no pixel
      if ((uint32_t)(x+r) >= CELLWIDTH ) continue; // x+r < 0 || x+r >= CELLWIDTH
      cell_buffer[y*CELLWIDTH + x + r] = foreground_color;
    }
  }
}
#endif

#ifdef _USE_SHADOW_TEXT_
static void cell_blit_bitmap_shadow(int32_t x, int32_t y, uint32_t w, uint32_t h, const uint8_t *bmp) {
  int32_t x1, y1;
  if ((x1 = x + w + 2) < 0 || (y1 = y + h + 2) < 0) return;
  uint32_t bmp_w = (w+7)>>3, bmp_off = 0;  // Bitmap step in bytes
  uint32_t mask = 0xFFFFFFFF << (32 - w);  // Bitmap data mask
  uint32_t sh0, sh1 = 0, sh2 = 0;          // Shadow and image data
  if (x < 0) {bmp_off = -x; x = 0;}        // clip left
  for (; y < y1 && y < CELLHEIGHT; y++, bmp+= bmp_w) {
    sh0 = sh1;
    sh1 = sh2;
    sh2 = (y < y1-2) ? ((bmp[0]<<24) | (bmp[1]<<16) | (bmp[2]<<8) | (bmp[3]<<0)) & mask : 0;
    if (y < 0) continue;
    uint32_t b = sh1>>1;                           // Bitmap data (shift to 0 position)
    sh0|= sh1 | sh2; sh0|= (sh0>>1)|(sh0>>2);      // Create shadow (use OR on -1, 0, 1 rows and -1, 0, 1 columns)
    if (bmp_off) {b<<= bmp_off; sh0<<= bmp_off;}   // Clip left
    pixel_t* p = &cell_buffer[y*CELLWIDTH+x];
    for (int j = CELLWIDTH - x; j && sh0; j--, sh0<<= 1, b<<= 1, p++) {
           if (b   & (1<<31)) *p = foreground_color;
      else if (sh0 & (1<<31)) *p = GET_PALTETTE_COLOR(LCD_TXT_SHADOW_COLOR);
    }
  }
}
#endif

//**************************************************************************************
// Cell printf function
//**************************************************************************************
typedef struct {
  const void *vmt;
  int32_t x, y;
} cellPrintStream;

static int32_t put_normal(int x, int y, uint8_t ch) {
  uint32_t w = FONT_GET_WIDTH(ch);
  uint32_t step = FONT_WIDTH > 8 && w <= 8 ? 9 : w;
#ifdef _USE_SHADOW_TEXT_
  cell_blit_bitmap_shadow(x-1, y-1, step, FONT_GET_HEIGHT, FONT_GET_DATA(ch));
#else
  cell_blit_bitmap(x, y, step, FONT_GET_HEIGHT, FONT_GET_DATA(ch));
#endif
  return w;
}

#if _USE_FONT_ != _USE_SMALL_FONT_
typedef int32_t (*font_put_t)(int x, int y, uint8_t ch);
static font_put_t put_char = put_normal;
static int32_t put_small(int x, int y, uint8_t ch) {
  uint32_t w = sFONT_GET_WIDTH(ch);
  uint32_t step = sFONT_WIDTH > 8 && w <= 8 ? 9 : w;
#ifdef _USE_SHADOW_TEXT_
  cell_blit_bitmap_shadow(x-1, y-1, step, sFONT_GET_HEIGHT, sFONT_GET_DATA(ch));
#else
  cell_blit_bitmap(x, y, step, sFONT_GET_HEIGHT, sFONT_GET_DATA(ch));
#endif
  return w;
}
static inline void cell_set_font(int type) {put_char = type == FONT_SMALL ? put_small : put_normal;}

#else
#define cell_set_font(type) {}
#define put_char  put_normal
#endif

static msg_t cellPut(void *ip, uint8_t ch) {
  cellPrintStream *ps = ip;
  if (ps->x >= CELLWIDTH) return MSG_OK;
  ps->x+= put_char(ps->x, ps->y, ch);
  return MSG_OK;
}

// Simple print in buffer function
static int cell_printf(int32_t x, int32_t y, const char *fmt, ...) {
  static const struct lcd_printStreamVMT {
    _base_sequential_stream_methods
  } cell_vmt = {NULL, NULL, cellPut, NULL};
  // Skip print if not on cell (at top/bottom/right)
  if ((uint32_t)(y+FONT_GET_HEIGHT) >= CELLHEIGHT + FONT_GET_HEIGHT || x >= CELLWIDTH)
    return 0;
  va_list ap;
  // Init small cell print stream
  cellPrintStream ps = {&cell_vmt, x, y};
  // Performing the print operation using the common code.
  va_start(ap, fmt);
  int retval = chvprintf_lcd((BaseSequentialStream *)(void *)&ps, fmt, ap);
  va_end(ap);
  // Return number of bytes that would have been written.
  return retval;
}

//**************************************************************************************
// Cell mark map functions
//**************************************************************************************
static void mark_line(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2) {
  x1/= CELLWIDTH;  x2/= CELLWIDTH;
  y1/= CELLHEIGHT; y2/= CELLHEIGHT;
  if (x1 == x2 && y1 == y2) {
    markmap[y1]|= 1 << x1;
    return;
  }
  if (x1 > x2) SWAP(uint16_t, x1, x2);
  uint32_t mask = ((1 << (x2 - x1 + 1)) - 1) << x1;
  if (y1 > y2) SWAP(uint16_t, y1, y2);
  for (; y1 <= y2; y1++)
    markmap[y1]|= mask;
}

static void mark_set_index(index_t *index, uint16_t i, uint16_t x, uint16_t y) {
  static uint16_t diff;
  static index_t last_erase;
  diff = (diff<<1);
  if (index[i].x != x || index[i].y != y) diff|= 1;
  if ((diff & 3) && i > 0) { // one of points for trace line change (only for > 0 index)
    mark_line(last_erase.x, last_erase.y, index[i].x, index[i].y); // mark old line for erase
    mark_line(index[i-1].x, index[i-1].y, x, y);                   // mark new line for draw
  }
  last_erase = index[i];
  index[i].x = x;
  index[i].y = y;
}

static inline void clear_markmap(void) {
  int n = MAX_MARKMAP_Y - 1;
  do {markmap[n] = (map_t)0;} while(n--);
}

/*
 * Force full screen update
 */
static inline void force_set_markmap(void) {
  int n = MAX_MARKMAP_Y - 1;
  do {markmap[n] = (map_t)-1;} while(n--);
}

/*
 * Force region of screen update
 */
static void invalidate_rect_func(int x0, int y0, int x1, int y1) {
  uint32_t mask = ((1 << (x1 - x0 + 1)) - 1) << x0;
  for (; y0 <= y1; y0++)
    if ((uint32_t)y0 < MAX_MARKMAP_Y)
      markmap[y0]|= mask;
}
#define invalidate_rect(x0, y0, x1, y1) invalidate_rect_func((x0)/CELLWIDTH, (y0)/CELLHEIGHT, (x1)/CELLWIDTH, (y1)/CELLHEIGHT)

//**************************************************************************************
// NanoVNA measures
// This functions used for plot traces, and markers data output
// Also can used in measure calculations
//**************************************************************************************
#ifdef __VNA_Z_RENORMALIZATION__
#define PORT_Z current_props._portz
#else
#define PORT_Z 50.0f
#endif
// Help functions
static float get_l(float re, float im) {return (re*re + im*im);}
static float get_w(int i) {return 2.0f * VNA_PI * getFrequency(i);}
static float get_s11_r(float re, float im, float z) {
  float l = get_l(re, im);
  return (l == 0.0f) ? INFINITY : vna_fabsf(2.0f * z * re / l - z);
}
static float get_s21_r(float re, float im, float z) {
  float l = get_l(re, im);
  return (l == 0.0f) ? INFINITY : (1.0f * z * re / l - z);
}
static float get_s11_x(float re, float im, float z) {
  float l = get_l(re, im);
  return (l == 0.0f) ? 0.0f : (-2.0f * z * im / l);
}
static float get_s21_x(float re, float im, float z) {
  float l = get_l(re, im);
  return (l == 0.0f) ? 0.0f : (-1.0f * z * im / l);
}

//**************************************************************************************
// LINEAR = |S|
//**************************************************************************************
static float linear(int i, const float *v) {
  (void) i;
  return vna_sqrtf(get_l(v[0], v[1]));
}

//**************************************************************************************
// LOGMAG = 20*log10f(|S|)
//**************************************************************************************
static float logmag(int i, const float *v) {
  (void) i;
//  return log10f(get_l(v[0], v[1])) *  10.0f;
//  return vna_logf(get_l(v[0], v[1])) * (10.0f / logf(10.0f));
  return vna_log10f_x_10(get_l(v[0], v[1]));
}

//**************************************************************************************
// PHASE angle in degree = atan2(im, re) * 180 / PI
//**************************************************************************************
static float phase(int i, const float *v) {
  (void) i;
  return vna_atan2f_deg(v[1], v[0]);
}

//**************************************************************************************
// Group delay
//**************************************************************************************
static float groupdelay(const float *v, const float *w, float deltaf) {
  if (deltaf == 0.0f) return 0.0f;
#if 1
  // atan(w)-atan(v) = atan((w-v)/(1+wv)), for complex v and w result q = v / w
  float r = w[0]*v[0] + w[1]*v[1];
  float i = w[0]*v[1] - w[1]*v[0];
  return vna_atan2f_deg(i, r) / (360.0f * deltaf);
#else
  return (vna_atan2f_deg(w[0], w[1]) - vna_atan2f_deg(v[0], v[1])) / (360.0f * deltaf);
#endif
}

//**************************************************************************************
// REAL
//**************************************************************************************
static float real(int i, const float *v) {
  (void) i;
  return v[0];
}

//**************************************************************************************
// IMAG
//**************************************************************************************
static float imag(int i, const float *v) {
  (void) i;
  return v[1];
}

//**************************************************************************************
// SWR = (1 + |S|)/(1 - |S|)
//**************************************************************************************
static float swr(int i, const float *v) {
  (void) i;
  float x = linear(i, v);
  if (x > 0.99f)
    return INFINITY;
  return (1.0f + x)/(1.0f - x);
}

//**************************************************************************************
// Z parameters calculations from complex S
// Z = z0 * (1 + S) / (1 - S) = R + jX
// |Z| = sqrtf(R*R+X*X)
// Resolve this in complex give:
//   let S` = 1 - S  => re` = 1 - re and im` = -im
//       l` = re` * re` + im` * im`
// Z = z0 * (2 - S`) / S` = z0 * 2 / S` - z0
//  R = z0 * 2 * re` / l` - z0
//  X =-z0 * 2 * im` / l`
// |Z| = z0 * sqrt(4 * re / l` + 1)
// Z phase = atan(X, R)
//**************************************************************************************
static float resistance(int i, const float *v) {
  (void) i;
  return get_s11_r(1.0f - v[0], -v[1], PORT_Z);
}

static float reactance(int i, const float *v) {
  (void) i;
  return get_s11_x(1.0f - v[0], -v[1], PORT_Z);
}

static float mod_z(int i, const float *v) {
  (void) i;
  const float z0 = PORT_Z;
  float l = get_l(1.0f - v[0], v[1]);
  if (l == 0.0f)
    return INFINITY;
  return z0 * vna_sqrtf(get_l(1.0f + v[0], v[1]) / l); // always >= 0
}

static float phase_z(int i, const float *v) {
  (void) i;
  const float r = 1.0f - get_l(v[0], v[1]);
  const float x = 2.0f * v[1];
  return vna_atan2f_deg(x, r);
}

//**************************************************************************************
// Use w = 2 * pi * frequency
// Get Series L and C from X
//  C = -1 / (w * X)
//  L =  X / w
//**************************************************************************************
static float series_c(int i, const float *v) {
  const float zi = reactance(i, v);
  const float w = get_w(i);
  if (w == 0.0f || zi == 0.0f)
    return INFINITY;
  return -1.0f / (w * zi);
}

static float series_l(int i, const float *v) {
  const float zi = reactance(i, v);
  const float w = get_w(i);
  if (w == 0.0f)
    return 0.0f;
  return zi / w;
}

//**************************************************************************************
// Q factor = abs(X / R)
// Q = 2 * im / (1 - re * re - im * im)
//**************************************************************************************
static float qualityfactor(int i, const float *v) {
  (void) i;
  const float r = 1.0f - get_l(v[0], v[1]);
  const float x = 2.0f * v[1];
  if (r == 0.0f)
    return (x == 0.0f) ? 0.0f : INFINITY;
  return vna_fabsf(x / r);
}

//**************************************************************************************
// Y parameters (conductance and susceptance) calculations from complex S
// Y = (1 / z0) * (1 - S) / (1 + S) = G + jB
// Resolve this in complex give:
//   let S` = 1 + S  => re` = 1 + re and im` = im
//       l` = re` * re` + im` * im`
//      z0` = (1 / z0)
// Y = z0` * (2 - S`) / S` = 2 * z0` / S` - z0`
//  G =  2 * z0` * re` / l` - z0`
//  B = -2 * z0` * im` / l`
// |Y| = 1 / |Z|
//**************************************************************************************
static float conductance(int i, const float *v) {
  (void) i;
  return get_s11_r(1.0f + v[0], v[1], 1.0f / PORT_Z);
}

static float susceptance(int i, const float *v) {
  (void) i;
  return get_s11_x(1.0f + v[0], v[1], 1.0f / PORT_Z);
}

//**************************************************************************************
// Parallel R and X calculations from Y
// Rp = 1 / G
// Xp =-1 / B
//**************************************************************************************
static float parallel_r(int i, const float *v) {
#if 1
  float g = conductance(i, v);
  if (g == 0.0f)
    return INFINITY;
  if (vna_isinff(g))
    return 0.0f;
  return 1.0f / g;
#else
  (void) i;
  const float re = 1.0f + v[0], im = v[1];
  const float z0 = PORT_Z;
  const float l = get_l(re, im);
  return z0 * l / (2.0f * re - l);
#endif
}

static float parallel_x(int i, const float *v) {
#if 1
  float b = susceptance(i, v);
  if (b == 0.0f)
    return INFINITY;
  return -1.0f / b;
#else
  (void) i;
  const float z0 = PORT_Z;
  return z0 * get_l(1.0f + v[0], v[1]) / (2.0f * v[1]);
#endif
}

//**************************************************************************************
// Use w = 2 * pi * frequency
// Get Parallel L and C from B
//  C =  B / w
//  L = -1 / (w * B) = Xp / w
//**************************************************************************************
static float parallel_c(int i, const float *v) {
  const float yi = susceptance(i, v);
  const float w = get_w(i);
  if (w == 0.0f)
    return 0.0f;
  return yi / w;
}

static float parallel_l(int i, const float *v) {
  const float xp = parallel_x(i, v);
  const float w = get_w(i);
  if (w == 0.0f)
    return 0.0f;
  return xp / w;
}

static float mod_y(int i, const float *v) {
  float z = mod_z(i, v);
  if (z == 0.0f)
    return INFINITY;
  if (vna_isinff(z))
    return 0.0f;
  return 1.0f / z; // always >= 0
}

//**************************************************************************************
// S21 series and shunt
// S21 shunt  Z = 0.5f * z0 * S / (1 - S)
//   replace S` = (1 - S)
// S21 shunt  Z = 0.5f * z0 * (1 - S`) / S`
// S21 series Z = 2.0f * z0 * (1 - S ) / S
// Q21 = im / re
//**************************************************************************************
static float s21shunt_r(int i, const float *v) {
  (void) i;
  return get_s21_r(1.0f - v[0], -v[1], 0.5f * PORT_Z);
}

static float s21shunt_x(int i, const float *v) {
  (void) i;
  return get_s21_x(1.0f - v[0], -v[1], 0.5f * PORT_Z);
}

static float s21shunt_z(int i, const float *v) {
  (void) i;
  float l1 = get_l(v[0], v[1]);
  float l2 = get_l(1.0f - v[0], v[1]);
  if (l2 == 0.0f)
    return INFINITY;
  return 0.5f * PORT_Z * vna_sqrtf(l1 / l2);
}

static float s21series_r(int i, const float *v) {
  (void) i;
  return get_s21_r(v[0], v[1], 2.0f * PORT_Z);
}

static float s21series_x(int i, const float *v) {
  (void) i;
  return get_s21_x(v[0], v[1], 2.0f * PORT_Z);
}

static float s21series_z(int i, const float *v) {
  (void) i;
  float l1 = get_l(v[0], v[1]);
  float l2 = get_l(1.0f - v[0], v[1]);
  if (l1 == 0.0f)
    return INFINITY;
  return 2.0f * PORT_Z * vna_sqrtf(l2 / l1);
}

static float s21_qualityfactor(int i, const float *v) {
  (void) i;
  float d = v[0] - get_l(v[0], v[1]);
  if (d == 0.0f)
    return (v[1] == 0.0f) ? 0.0f : INFINITY;
  return vna_fabsf(v[1] / d);
}

//**************************************************************************************
// Group delay
//**************************************************************************************
float groupdelay_from_array(int i, const float *v) {
  if (sweep_points <= 1) return 0.0f;
  int bottom = (i ==              0) ? 0 : -1; // get prev point
  int top    = (i == sweep_points-1) ? 0 :  1; // get next point
  float deltaf = (float)get_sweep_frequency(ST_SPAN) * (top - bottom) / (sweep_points - 1);
  return groupdelay(&v[2*bottom], &v[2*top], deltaf);
}

static inline void cartesian_scale(const float *v, int16_t *xp, int16_t *yp, float scale) {
  int16_t x = P_CENTER_X + float2int(v[0] * scale);
  int16_t y = P_CENTER_Y - float2int(v[1] * scale);
  if ((uint16_t)(x - CELLOFFSETX) > WIDTH ) x = x < CELLOFFSETX ? CELLOFFSETX : CELLOFFSETX + WIDTH;
  if ((uint16_t)(y -           0) > HEIGHT) y = y <           0 ?           0 :           0 + HEIGHT;
  *xp = x;
  *yp = y;
}

#if MAX_TRACE_TYPE != 30
#error "Redefined trace_type list, need check format_list"
#endif

const trace_info_t trace_info_list[MAX_TRACE_TYPE] = {
// Type          name      format   delta format      symbol         ref   scale  get value
[TRC_LOGMAG] = {"LOGMAG", "%.2f%s", S_DELTA "%.3f%s", S_dB,     NGRIDY-1,  10.0f, logmag               },
[TRC_PHASE]  = {"PHASE",  "%.2f%s", S_DELTA "%.2f%s", S_DEGREE, NGRIDY/2,  90.0f, phase                },
[TRC_DELAY]  = {"DELAY",  "%.4F%s",         "%.4F%s", S_SECOND, NGRIDY/2,  1e-9f, groupdelay_from_array},
[TRC_SMITH]  = {"SMITH",      NULL,             NULL, "",              0,  1.00f, NULL                 }, // Custom
[TRC_POLAR]  = {"POLAR",      NULL,             NULL, "",              0,  1.00f, NULL                 }, // Custom
[TRC_LINEAR] = {"LINEAR", "%.4F%s", S_DELTA "%.4F%s", "",              0, 0.125f, linear               },
[TRC_SWR]    = {"SWR",    "%.3f%s", S_DELTA "%.3f%s", "",              0,  0.25f, swr                  },
[TRC_REAL]   = {"REAL",   "%.6f%s", S_DELTA "%.5f%s", "",       NGRIDY/2,  0.25f, real                 },
[TRC_IMAG]   = {"IMAG",   "%.6fj%s",S_DELTA "%.5fj%s","",       NGRIDY/2,  0.25f, imag                 },
[TRC_R]      = {"R",      "%.3F%s", S_DELTA "%.3F%s", S_OHM,           0, 100.0f, resistance           },
[TRC_X]      = {"X",      "%.3F%s", S_DELTA "%.3F%s", S_OHM,    NGRIDY/2, 100.0f, reactance            },
[TRC_Z]      = {"|Z|",    "%.3F%s", S_DELTA "%.3F%s", S_OHM,           0,  50.0f, mod_z                },
[TRC_ZPHASE] = {"Z phase","%.1f%s", S_DELTA "%.2f%s", S_DEGREE, NGRIDY/2,  90.0f, phase_z              },
[TRC_G]      = {"G",      "%.3F%s", S_DELTA "%.3F%s", S_SIEMENS,       0,  0.01f, conductance          },
[TRC_B]      = {"B",      "%.3F%s", S_DELTA "%.3F%s", S_SIEMENS,NGRIDY/2,  0.01f, susceptance          },
[TRC_Y]      = {"|Y|",    "%.3F%s", S_DELTA "%.3F%s", S_SIEMENS,       0,  0.02f, mod_y                },
[TRC_Rp]     = {"Rp",     "%.3F%s", S_DELTA "%.3F%s", S_OHM,           0, 100.0f, parallel_r           },
[TRC_Xp]     = {"Xp",     "%.3F%s", S_DELTA "%.3F%s", S_OHM,    NGRIDY/2, 100.0f, parallel_x           },
[TRC_Cs]     = {"Cs",     "%.4F%s", S_DELTA "%.4F%s", S_FARAD,  NGRIDY/2,  1e-8f, series_c             },
[TRC_Ls]     = {"Ls" ,    "%.4F%s", S_DELTA "%.4F%s", S_HENRY,  NGRIDY/2,  1e-8f, series_l             },
[TRC_Cp]     = {"Cp",     "%.4F%s", S_DELTA "%.4F%s", S_FARAD,  NGRIDY/2,  1e-8f, parallel_c           },
[TRC_Lp]     = {"Lp" ,    "%.4F%s", S_DELTA "%.4F%s", S_HENRY,  NGRIDY/2,  1e-8f, parallel_l           },
[TRC_Q]      = {"Q",      "%.4f%s", S_DELTA "%.3f%s", "",              0,  10.0f, qualityfactor        },
[TRC_Rser]   = {"Rser",   "%.3F%s", S_DELTA "%.3F%s", S_OHM,    NGRIDY/2, 100.0f, s21series_r          },
[TRC_Xser]   = {"Xser",   "%.3F%s", S_DELTA "%.3F%s", S_OHM,    NGRIDY/2, 100.0f, s21series_x          },
[TRC_Zser]   = {"|Zser|", "%.3F%s", S_DELTA "%.3F%s", S_OHM,    NGRIDY/2, 100.0f, s21series_z          },
[TRC_Rsh]    = {"Rsh",    "%.3F%s", S_DELTA "%.3F%s", S_OHM,    NGRIDY/2, 100.0f, s21shunt_r           },
[TRC_Xsh]    = {"Xsh",    "%.3F%s", S_DELTA "%.3F%s", S_OHM,    NGRIDY/2, 100.0f, s21shunt_x           },
[TRC_Zsh]    = {"|Zsh|",  "%.3F%s", S_DELTA "%.3F%s", S_OHM,    NGRIDY/2, 100.0f, s21shunt_z           },
[TRC_Qs21]   = {"Q",      "%.4f%s", S_DELTA "%.3f%s", "",              0,  10.0f, s21_qualityfactor    },
};

const marker_info_t marker_info_list[MS_END] = {
// Type            name          format                        get real     get imag
[MS_LIN]       = {"LIN",        "%.2f %+.1f" S_DEGREE,         linear,      phase       },
[MS_LOG]       = {"LOG",        "%.1f" S_dB " %+.1f" S_DEGREE, logmag,      phase       },
[MS_REIM]      = {"Re + Im",    "%F%+jF",                      real,        imag        },
[MS_RX]        = {"R + jX",     "%F%+jF" S_OHM,                resistance,  reactance   },
[MS_RLC]       = {"R + L/C",    "%F" S_OHM " %F%c",            resistance,  reactance   }, // use LC calc for imag
[MS_GB]        = {"G + jB",     "%F%+jF" S_SIEMENS,            conductance, susceptance },
[MS_GLC]       = {"G + L/C",    "%F" S_SIEMENS " %F%c",        conductance, parallel_x  }, // use LC calc for imag
[MS_RpXp]      = {"Rp + jXp",   "%F%+jF" S_OHM,                parallel_r,  parallel_x  },
[MS_RpLC]      = {"Rp + L/C",   "%F" S_OHM " %F%c",            parallel_r,  parallel_x  }, // use LC calc for imag
[MS_SHUNT_RX]  = {"R+jX SHUNT", "%F%+jF" S_OHM,                s21shunt_r,  s21shunt_x  },
[MS_SHUNT_RLC] = {"R+L/C SH..",  "%F" S_OHM " %F%c",            s21shunt_r,  s21shunt_x  }, // use LC calc for imag
[MS_SERIES_RX] = {"R+jX SERIES","%F%+jF" S_OHM,                s21series_r, s21series_x },
[MS_SERIES_RLC]= {"R+L/C SER..", "%F" S_OHM " %F%c",            s21series_r, s21series_x }, // use LC calc for imag
};

const char *get_trace_typename(int t, int marker_smith_format) {
  if (t == TRC_SMITH && ADMIT_MARKER_VALUE(marker_smith_format)) return "ADMIT";
  return trace_info_list[t].name;
}

const char *get_smith_format_names(int m) {
  return marker_info_list[m].name;
}

static void format_smith_value(int xpos, int ypos, const float *coeff, uint16_t idx, uint16_t m) {
  char value = 0;
  if (m >= MS_END) return;
  get_value_cb_t re  = marker_info_list[m].get_re_cb;
  get_value_cb_t im  = marker_info_list[m].get_im_cb;
  const char *format = marker_info_list[m].format;
  float zr = re(idx, coeff);
  float zi = im(idx, coeff);
  // Additional convert to L or C from zi for LC markers
  if (LC_MARKER_VALUE(m)) {
    float w = get_w(idx);
    if (zi < 0) {zi =-1.0f / (w * zi); value = S_FARAD[0];} // Capacity
    else        {zi =   zi / (w     ); value = S_HENRY[0];} // Inductive
  }
  cell_printf(xpos, ypos, format, zr, zi, value);
}

static void trace_print_value_string(int xpos, int ypos, int t, int index, int index_ref) {
  // Check correct input
  uint8_t type = trace[t].type;
  if (type >= MAX_TRACE_TYPE) return;
  float (*array)[2] = measured[trace[t].channel];
  float *coeff = array[index];
  const char *format = index_ref >= 0 ? trace_info_list[type].dformat : trace_info_list[type].format; // Format string
  get_value_cb_t c = trace_info_list[type].get_value_cb;
  if (c){                                                               // Run standard get value function from table
    float v = c(index, coeff);                                          // Get value
    if (index_ref >= 0 && !vna_isinff(v)) v-=c(index_ref, array[index_ref]);// Calculate delta value
    cell_printf(xpos, ypos, format, v, trace_info_list[type].symbol);
  }
  else { // Need custom marker format for SMITH / POLAR
    format_smith_value(xpos, ypos, coeff, index, type == TRC_SMITH ? trace[t].smith_format : MS_REIM);
  }
}

static int trace_print_info(int xpos, int ypos, int t) {
  float scale = get_trace_scale(t);
  const char *format;
  int type = trace[t].type;
  int smith = trace[t].smith_format;
  const char *v = trace_info_list[trace[t].type].symbol;
  switch (type) {
    case TRC_SMITH:
    case TRC_POLAR:  format = (scale != 1.0f) ? "%s %0.1fFS" : "%s "; break;
    default:         format = "%s %F%s/"; break;
  }
  return cell_printf(xpos, ypos, format, get_trace_typename(type, smith), scale, v);
}

static float time_of_index(int idx) {
  freq_t span = get_sweep_frequency(ST_SPAN);
  return (idx * (sweep_points-1)) / ((float)FFT_SIZE * span);
}

static float distance_of_index(int idx) {
  return velocity_factor * (SPEED_OF_LIGHT / 200.0f) * time_of_index(idx);
}

//**************************************************************************************
//                   Stored traces
//**************************************************************************************
#if STORED_TRACES > 0
static uint8_t enabled_store_trace = 0;
static uint16_t stored_traces_points[TRACE_INDEX_COUNT - TRACES_MAX] = {0};
void toogleStoredTrace(int t) {
  uint32_t mask = 1<<t;
  if (enabled_store_trace & mask) {
    enabled_store_trace&= ~mask;
    request_to_redraw(REDRAW_AREA);
    return;
  }
  if (current_trace == TRACE_INVALID || sweep_capture_unavailable()) return;
  stored_traces_points[t] = sweep_points;
  memcpy(trace_index[TRACES_MAX + t], trace_index[current_trace], sizeof(trace_index[0]));
  enabled_store_trace|= mask;
}

uint8_t getStoredTraces(void) {
  return enabled_store_trace;
}

static int getTracesPoints(int t) {
  if (t < TRACES_MAX)
    return trace[t].enabled ? sweep_points - 1 : 0;
  if (t < TRACE_INDEX_COUNT)
    return (enabled_store_trace & (1<<(t-TRACES_MAX))) ? stored_traces_points[t-TRACES_MAX] - 1 : 0;
  return 0;
}

void plot_debug_data(int t, int point, int y) {
  trace_index[TRACES_MAX + t][point].x = CELLOFFSETX + (sweep_points > 1 ? (point-1) * WIDTH / (sweep_points-1) : 0);
  trace_index[TRACES_MAX + t][point].y = y;
  redraw_request|= REDRAW_AREA;
}

#else
static int getTracesPoints(int t) {
  return trace[t].enabled ? sweep_points - 1 : 0;
}
#endif

//**************************************************************************************
// Give a little speedup then draw rectangular plot
// Write more difficult algorithm for search indexes not give speedup
//**************************************************************************************
static void search_index_range_x(int x1, int x2, index_t *index, int *i0, int *i1) {
  int lo = *i0, hi = *i1, mid;
  do { // search first index[hi].x >= x2
    mid = (lo + hi) >> 1;
    if (index[mid].x >= x2) hi = mid;
    else                    lo = mid;
  } while (lo + 1 < hi);
  *i1 = hi;
  lo = *i0;
  do { // search last index[lo].x < x1
    mid = (lo + hi) >> 1;
    if (index[mid].x < x1) lo = mid;
    else                   hi = mid;
  } while (lo + 1 < hi);
  *i0 = lo;
}

//**************************************************************************************
//                  Marker text/marker plate functions
//**************************************************************************************
// Icons bitmap
#include "icons_marker.c"

void request_to_draw_marker(uint16_t mk_idx) {
  for (int t = 0; t < TRACES_MAX; t++) {
    if (!trace[t].enabled)
      continue;
    index_t *index = trace_index[t];
    int x = index[mk_idx].x - X_MARKER_OFFSET;
    int y = index[mk_idx].y + ((index[mk_idx].y < MARKER_HEIGHT * 2) ? 1 : -Y_MARKER_OFFSET);
    invalidate_rect(x, y, x+MARKER_WIDTH-1, y+MARKER_HEIGHT-1);
  }
}

// Calculate marker area size depend from trace/marker count and options
static int marker_area_max(void) {
  int t_count = 0, m_count = 0, i;
  for (i = 0; i < TRACES_MAX; i++) if (trace[i].enabled) t_count++;
  for (i = 0; i < MARKERS_MAX; i++) if (markers[i].enabled) m_count++;
  int cnt = t_count > m_count ? t_count : m_count;
  int extra = 0;
  if (get_electrical_delay() != 0.0f) extra+= 2;
  if (s21_offset != 0.0f) extra+= 2;
#ifdef __VNA_Z_RENORMALIZATION__
  if (current_props._portz != 50.0f) extra+= 2;
#endif
  if (extra < 2) extra = 2;
  cnt = (cnt + extra + 1)>>1;
  return cnt * FONT_STR_HEIGHT;
}

static inline void markmap_marker_area(void) {
  // Hardcoded, Text info from upper area
  invalidate_rect(0, 0, AREA_WIDTH_NORMAL, marker_area_max());
}

static void markmap_all_markers(void) {
  int i;
  for (i = 0; i < MARKERS_MAX; i++) {
    if (!markers[i].enabled)
      continue;
    request_to_draw_marker(markers[i].index);
    }
  markmap_marker_area();
  }

//**************************************************************************************
//            Marker search functions
//**************************************************************************************
static bool _greater(int x, int y) { return x > y; }
static bool _lesser(int x, int y) { return x < y; }

void marker_search(void) {
  int i, value;
  int found = 0;
  if (current_trace == TRACE_INVALID || active_marker == MARKER_INVALID || sweep_capture_unavailable())
      return;
  // Select search index table
  index_t *index = trace_index[current_trace];
  // Select compare function (depend from config settings)
  bool (*compare)(int x, int y) = VNA_MODE(VNA_MODE_SEARCH) ? _lesser : _greater;
  for (i = 1, value = index[0].y; i < sweep_points; i++) {
    if ((*compare)(value, index[i].y)) {
      value = index[i].y;
      found = i;
  }
}
  set_marker_index(active_marker, found);
    }

void marker_search_dir(int16_t from, int16_t dir) {
  int i, value;
  int found = -1;
  if (current_trace == TRACE_INVALID || active_marker == MARKER_INVALID || sweep_capture_unavailable())
    return;
  // Select search index table
  index_t *index = trace_index[current_trace];
  // Select compare function (depend from config settings)
  bool (*compare)(int x, int y) = VNA_MODE(VNA_MODE_SEARCH) ? _lesser : _greater;
  // Search next
  for (i = from + dir, value = index[from].y; i >= 0 && i < sweep_points; i+=dir) {
    if ((*compare)(value, index[i].y))
      break;
    value = index[i].y;
  }
  //
  for (; i >= 0 && i < sweep_points; i+=dir) {
    if ((*compare)(index[i].y, value))
      break;
    value = index[i].y;
    found = i;
}
  if (found < 0) return;
  set_marker_index(active_marker, found);
    }

int distance_to_index(int8_t t, uint16_t idx, int16_t x, int16_t y) {
  index_t *index = trace_index[t];
  x-= index[idx].x;
  y-= index[idx].y;
  return x*x + y*y;
  }

int search_nearest_index(int x, int y, int t) {
  int min_i = -1;
  int min_d = MARKER_PICKUP_DISTANCE * MARKER_PICKUP_DISTANCE;
  int i;
  for (i = 0; i < sweep_points; i++) {
    int d = distance_to_index(t, i, x , y);
    if (d >= min_d) continue;
    min_d = d;
    min_i = i;
  }
  return min_i;
}

//**************************************************************************************
//            Reference plate draw and update
//**************************************************************************************
static void markmap_all_refpos(void) {
  // Hardcoded, reference marker plates
  invalidate_rect(0, 0, CELLOFFSETX+1, AREA_HEIGHT_NORMAL);
}

static void cell_draw_all_refpos(int x0, int y0) {
  int x = 0 - x0 + CELLOFFSETX - REFERENCE_X_OFFSET;
  if ((uint32_t)(x + REFERENCE_WIDTH) >= CELLWIDTH + REFERENCE_WIDTH) return;
  for (int t = 0; t < TRACES_MAX; t++) {
    // Skip draw reference position for disabled/smith/polar traces
    if (!trace[t].enabled || ((1 << trace[t].type) & (ROUND_GRID_MASK)))
     continue;
    int y = HEIGHT - float2int(get_trace_refpos(t) * GRIDY) - y0 - REFERENCE_Y_OFFSET;
    if ((uint32_t)(y + REFERENCE_HEIGHT) < CELLHEIGHT + REFERENCE_HEIGHT) {
      lcd_set_foreground(LCD_TRACE_1_COLOR + t);
      cell_blit_bitmap(x, y, REFERENCE_WIDTH, REFERENCE_HEIGHT, (const uint8_t*)reference_bitmap);
}
}
}

//**************************************************************************************
//            Update cells behind menu
//**************************************************************************************
void request_to_draw_cells_behind_menu(void) {
  // Values Hardcoded from ui.c
  invalidate_rect(LCD_WIDTH-MENU_BUTTON_WIDTH-OFFSETX, 0, LCD_WIDTH-OFFSETX, LCD_HEIGHT-1);
  request_to_redraw(REDRAW_CELLS | REDRAW_FREQUENCY);
}

//**************************************************************************************
//            Measure module draw results and calculations
//**************************************************************************************
#ifdef __VNA_MEASURE_MODULE__
typedef void (*measure_cell_cb_t)(int x0, int y0);
typedef void (*measure_prepare_cb_t)(uint8_t mode, uint8_t update_mask);

static uint8_t data_update = 0;

#define MESAURE_NONE       0
#define MESAURE_S11        1                            // For calculate need only S11 data
#define MESAURE_S21        2                            // For calculate need only S21 data
#define MESAURE_ALL        (MESAURE_S11 | MESAURE_S21)  // For calculate need S11 and S21 data

#define MEASURE_UPD_SWEEP  (1<<0)                       // Recalculate on sweep done
#define MEASURE_UPD_FREQ   (1<<1)                       // Recalculate on marker change position
#define MEASURE_UPD_ALL    (MEASURE_UPD_SWEEP | MEASURE_UPD_FREQ)

// Include measure functions
  #include "measure.c"

static const struct {
  uint8_t option;
  uint8_t update;
  measure_cell_cb_t    measure_cell;
  measure_prepare_cb_t measure_prepare;
} measure[] = {
  [MEASURE_NONE]        = {MESAURE_NONE,                0,               NULL,             NULL },
#ifdef __USE_LC_MATCHING__
  [MEASURE_LC_MATH]     = {MESAURE_NONE,  MEASURE_UPD_ALL,      draw_lc_match, prepare_lc_match },
#endif
#ifdef __S21_MEASURE__
  [MEASURE_SHUNT_LC]    = {MESAURE_S21, MEASURE_UPD_SWEEP, draw_serial_result, prepare_series   },
  [MEASURE_SERIES_LC]   = {MESAURE_S21, MEASURE_UPD_SWEEP, draw_serial_result, prepare_series   },
  [MEASURE_SERIES_XTAL] = {MESAURE_S21, MEASURE_UPD_SWEEP, draw_serial_result, prepare_series   },
  [MEASURE_FILTER]      = {MESAURE_S21, MEASURE_UPD_SWEEP, draw_filter_result, prepare_filter   },
#endif
#ifdef __S11_CABLE_MEASURE__
  [MEASURE_S11_CABLE]   = {MESAURE_S11, MEASURE_UPD_ALL,       draw_s11_cable, prepare_s11_cable},
#endif
#ifdef __S11_RESONANCE_MEASURE__
  [MEASURE_S11_RESONANCE]= {MESAURE_S11, MEASURE_UPD_ALL,  draw_s11_resonance, prepare_s11_resonance},
#endif
};

static inline void measure_set_flag(uint8_t flag) {
  data_update|= flag;
}

static inline bool measure_enable(void) {
  if (current_props._measure >= MEASURE_END) return false;     // Wrong mode
  if ((props_mode & DOMAIN_MODE) == DOMAIN_TIME) return false; // Not in TDR mode
  return true;
}

void plot_set_measure_mode(uint8_t mode) {
  if (mode >= MEASURE_END) return;
  current_props._measure = mode;
  data_update = 0xFF;
  request_to_redraw(REDRAW_AREA);
}

uint16_t plot_get_measure_channels(void) {
  return measure[current_props._measure].option;
}

static void measure_prepare(void) {
  if (!measure_enable()) return;
  measure_prepare_cb_t measure_cb = measure[current_props._measure].measure_prepare;
  // Do measure and cache data only if update flags some
  if (measure_cb && (data_update & measure[current_props._measure].update))
    measure_cb(current_props._measure, data_update);
  data_update = 0;
}

static void cell_draw_measure(int x0, int y0){
  if (!measure_enable()) return;
  measure_cell_cb_t measure_draw_cb = measure[current_props._measure].measure_cell;
  if (measure_draw_cb) {
    lcd_set_colors(LCD_MEASURE_COLOR, LCD_BG_COLOR);
    measure_draw_cb(STR_MEASURE_X - x0, STR_MEASURE_Y - y0);
  }
}
#endif

//**************************************************************************************
//           Calculate and cache point coordinates for trace
//**************************************************************************************
static void trace_into_index(int t) {
  if (sweep_points == 0)
    return;
  uint16_t start = 0, stop = sweep_points - 1, i;
  float (*array)[2] = measured[trace[t].channel];
    index_t *index = trace_index[t];
  uint32_t type    = 1<<trace[t].type;
  get_value_cb_t c = trace_info_list[trace[t].type].get_value_cb; // Get callback for value calculation
  float refpos = HEIGHT - (get_trace_refpos(t))*GRIDY + 0.5f;     // 0.5 for pixel align
  float scale = get_trace_scale(t);
  if (type & RECTANGULAR_GRID_MASK) {                             // Run build for rect grid
    const float dscale = GRIDY / scale;
    if (type & (1<<TRC_SWR)) refpos+= dscale;                     // For SWR need shift value by 1.0 down
    uint32_t dx = (sweep_points > 1) ? (((WIDTH)<<16) / (sweep_points-1)) : 0, x = (CELLOFFSETX<<16) + dx * start + 0x8000;
    int32_t y;
    for (i = start; i <= stop; i++, x+= dx) {
      float v = c ? c(i, array[i]) : 0.0f;       // Get value
      if (vna_isinff(v)) {
        y = 0;
      } else {
        y = refpos - v * dscale;
             if (y <      0) y = 0;
        else if (y > HEIGHT) y = HEIGHT;
  }
      mark_set_index(index, i, (uint16_t)(x>>16), y);
}
    return;
    }
  // Smith/Polar grid
  if (type & ROUND_GRID_MASK) { // Need custom calculations
    const float rscale = P_RADIUS / scale;
    int16_t y, x;
    for (i = start; i <= stop; i++){
      cartesian_scale(array[i], &x, &y, rscale);
      mark_set_index(index, i, x, y);
  }
    return;
  }
  }

//**************************************************************************************
// Build graph data and cache it for output
//**************************************************************************************
static void plot_into_index(void) {
  // Mark old markers for erase
  markmap_all_markers();
//  START_PROFILE;
  // Cache trace data indexes, and mark plot area for update
  for (int t = 0; t < TRACES_MAX; t++)
    if (trace[t].enabled)
      trace_into_index(t);
//  STOP_PROFILE;
  // Marker track on data update
  if (props_mode & TD_MARKER_TRACK)
    marker_search();
#ifdef __VNA_MEASURE_MODULE__
  // Current scan update
  measure_set_flag(MEASURE_UPD_SWEEP);
#endif
  // Mark for update cells, and add markers
  request_to_redraw(REDRAW_MARKER | REDRAW_CELLS);
}

//**************************************************************************************
//            Grid line values
//**************************************************************************************
#ifdef __USE_GRID_VALUES__
static void cell_draw_grid_values(int x0, int y0) {
  // Skip not selected trace
  if (current_trace == TRACE_INVALID) return;
  // Skip for SMITH/POLAR and off trace
  uint32_t trace_type = 1 << trace[current_trace].type;
  if (trace_type & ROUND_GRID_MASK) return;
  cell_set_font(FONT_SMALL);
  // Render at right
  int16_t xpos = GRID_X_TEXT - x0;
  int16_t ypos = 0           - y0 + 2;
  // Get top value
  float scale = get_trace_scale(current_trace);
  float   ref = NGRIDY - get_trace_refpos(current_trace);
  if (trace_type&(1 << TRC_SWR)) ref+= 1.0f / scale;  // For SWR trace, value shift by 1.0
  // Render grid values
  lcd_set_foreground(LCD_TRACE_1_COLOR + current_trace);
  do {
    cell_printf(xpos, ypos, "% 6.3F", ref * scale); ref-= 1.0f;
  }while((ypos+=GRIDY) < CELLHEIGHT);
  cell_set_font(FONT_NORMAL);
}

static void markmap_grid_values(void) {
  if (VNA_MODE(VNA_MODE_SHOW_GRID))
    invalidate_rect(GRID_X_TEXT, 0, LCD_WIDTH-OFFSETX, LCD_HEIGHT-1);
}
#endif

//**************************************************************************************
//                      All markers text render
//**************************************************************************************
// Marker and trace data position
static const struct {uint16_t x, y;} marker_pos[MARKERS_MAX] = {
  { 1 +             CELLOFFSETX, 1                    }, { 1 + (WIDTH/2) + CELLOFFSETX, 1                    },
  { 1 +             CELLOFFSETX, 1 +   FONT_STR_HEIGHT}, { 1 + (WIDTH/2) + CELLOFFSETX, 1 +   FONT_STR_HEIGHT},
  { 1 +             CELLOFFSETX, 1 + 2*FONT_STR_HEIGHT}, { 1 + (WIDTH/2) + CELLOFFSETX, 1 + 2*FONT_STR_HEIGHT},
  { 1 +             CELLOFFSETX, 1 + 3*FONT_STR_HEIGHT}, { 1 + (WIDTH/2) + CELLOFFSETX, 1 + 3*FONT_STR_HEIGHT},
};

#ifdef LCD_320x240
 #if _USE_FONT_ < 1
  #define MARKER_FREQ       "%.6q" S_Hz
 #else
  #define MARKER_FREQ       "%.3q" S_Hz
 #endif
 #define MARKER_FREQ_SIZE        67
#endif
#ifdef LCD_480x320
 #define MARKER_FREQ         "%q" S_Hz
 #define MARKER_FREQ_SIZE       116
#endif

static void cell_draw_marker_info(int x0, int y0) {
  int t, mk, xpos, ypos;
  if (active_marker == MARKER_INVALID || current_trace == TRACE_INVALID) // No markers or no traces
    return;
  int active_marker_idx = markers[active_marker].index;
  int j = 0;
  // Marker (for current selected trace) display mode (selected more then 1 marker)
  if (previous_marker != MARKER_INVALID) {
    t = current_trace;
    for (mk = 0; mk < MARKERS_MAX; mk++) {
      if (!markers[mk].enabled)
        continue;
      xpos = marker_pos[j].x - x0;
      ypos = marker_pos[j].y - y0;
      j++;
      lcd_set_foreground(LCD_TRACE_1_COLOR + t);
      if (mk == active_marker && lever_mode == LM_MARKER)
        cell_printf(xpos, ypos, S_SARROW);
      xpos += FONT_WIDTH;
      cell_printf(xpos, ypos, "M%d", mk+1);
      xpos += 3 * FONT_WIDTH - 2;
      int32_t  delta_index = -1;
      uint32_t mk_index = markers[mk].index;
      freq_t freq = get_marker_frequency(mk);
      if ((props_mode & TD_MARKER_DELTA) && mk != active_marker) {
        freq_t freq1 = get_marker_frequency(active_marker);
        freq_t delta = freq > freq1 ? freq - freq1 : freq1 - freq;
        delta_index = active_marker_idx;
        cell_printf(xpos, ypos, S_DELTA MARKER_FREQ, delta);
      } else {
        cell_printf(xpos, ypos, MARKER_FREQ, freq);
      }
      xpos += MARKER_FREQ_SIZE;
      lcd_set_foreground(LCD_FG_COLOR);
      trace_print_value_string(xpos, ypos, t, mk_index, delta_index);
    }
    // Marker frequency data print
    xpos = 21 + (WIDTH/2) + CELLOFFSETX   - x0;
    ypos =  1 + ((j+1)/2)*FONT_STR_HEIGHT - y0;
    // draw marker delta
    if (!(props_mode & TD_MARKER_DELTA) && active_marker != previous_marker) {
      int previous_marker_idx = markers[previous_marker].index;
      cell_printf(xpos, ypos, S_DELTA "%d-%d:", active_marker+1, previous_marker+1);
      xpos += 5*FONT_WIDTH + 2;
      if ((props_mode & DOMAIN_MODE) == DOMAIN_FREQ) {
        freq_t freq  = get_marker_frequency(active_marker);
        freq_t freq1 = get_marker_frequency(previous_marker);
        freq_t delta = freq >= freq1 ? freq - freq1 : freq1 - freq;
        cell_printf(xpos, ypos, "%c%q" S_Hz, freq >= freq1 ? '+' : '-', delta);
      } else {
        cell_printf(xpos, ypos, "%F" S_SECOND " (%F" S_METRE ")", time_of_index(active_marker_idx) - time_of_index(previous_marker_idx),
                                                                  distance_of_index(active_marker_idx) - distance_of_index(previous_marker_idx));
      }
    }
  } else /*if (active_marker != MARKER_INVALID)*/{ // Trace display mode
    for (t = 0; t < TRACES_MAX; t++) {
      if (!trace[t].enabled)
        continue;
      xpos = marker_pos[j].x - x0;
      ypos = marker_pos[j].y - y0;
      j++;
      lcd_set_foreground(LCD_TRACE_1_COLOR + t);
      if (t == current_trace)
        cell_printf(xpos, ypos, S_SARROW);
      xpos += FONT_WIDTH;
      cell_printf(xpos, ypos, get_trace_chname(t));
      xpos += 4 * FONT_WIDTH - 2;

      int n = trace_print_info(xpos, ypos, t) + 1;
      xpos += n * FONT_WIDTH - 5;
      lcd_set_foreground(LCD_FG_COLOR);
      trace_print_value_string(xpos, ypos, t, active_marker_idx, -1);
    }
    // Marker frequency data print
    xpos = 21 + (WIDTH/2) + CELLOFFSETX   - x0;
    ypos =  1 + ((j+1)/2)*FONT_STR_HEIGHT - y0;
    // draw marker frequency
    if (lever_mode == LM_MARKER) cell_printf(xpos, ypos, S_SARROW);
    xpos += FONT_WIDTH;
    cell_printf(xpos, ypos, "M%d:", active_marker+1);
    xpos += 3*FONT_WIDTH + 4;
    if ((props_mode & DOMAIN_MODE) == DOMAIN_FREQ)
      cell_printf(xpos, ypos, "%q" S_Hz, get_marker_frequency(active_marker));
    else
      cell_printf(xpos, ypos, "%F" S_SECOND " (%F" S_METRE ")", time_of_index(active_marker_idx), distance_of_index(active_marker_idx));
  }

  xpos = 1 + 18 + CELLOFFSETX - x0;
  ypos = 1 + ((j+1)/2)*FONT_STR_HEIGHT - y0;
  float electrical_delay = get_electrical_delay();
  if (electrical_delay != 0.0f) { // draw electrical delay
    char sel = lever_mode == LM_EDELAY ? S_SARROW[0] : ' ';
    cell_printf(xpos, ypos, "%cEdelay: %F" S_SECOND " (%F" S_METRE ")", sel, electrical_delay, electrical_delay * (SPEED_OF_LIGHT / 100.0f) * velocity_factor);
    ypos+= FONT_STR_HEIGHT;
  }
  if (s21_offset != 0.0f) {       // draw s21 offset
    cell_printf(xpos, ypos, "S21 offset: %.3F" S_dB, s21_offset);
    ypos+= FONT_STR_HEIGHT;
  }
#ifdef __VNA_Z_RENORMALIZATION__
  if (current_props._portz != 50.0f) {
    cell_printf(xpos, ypos, "PORT-Z: 50 " S_RARROW " %F" S_OHM, current_props._portz);
    ypos+= FONT_STR_HEIGHT;
  }
#endif
}

static void draw_cell(int x0, int y0) {
  int w = CELLWIDTH;
  int h = CELLHEIGHT;
  int x, y;
  int t;
  pixel_t c;
  // Clip cell by area
  if (w > area_width - x0)
    w = area_width - x0;
  if (h > area_height - y0)
    h = area_height - y0;
  if (w <= 0 || h <= 0)
    return;
  // Get cell buffer
  cell_buffer = lcd_get_cell_buffer();

  // Clear buffer ("0 : height" lines)
  _Static_assert(__alignof__(spi_buffer) >= 4, "spi_buffer must be 4-byte aligned for uint32_t cell clear");
#if CELLWIDTH%8 != 0
#error "CELLWIDTH % 8 should be == 0 for speed, or need rewrite cell cleanup"
#endif
#if LCD_PIXEL_SIZE == 2
  // Set DEFAULT_BG_COLOR for 8 pixels in one cycle
  int count = h*CELLWIDTH / 8;
  uint32_t *p = (uint32_t *)cell_buffer;
  uint32_t clr = GET_PALTETTE_COLOR(LCD_BG_COLOR) | (GET_PALTETTE_COLOR(LCD_BG_COLOR) << 16);
  do {
    p[0] = clr;
    p[1] = clr;
    p[2] = clr;
    p[3] = clr;
    p += 4;
  } while(--count);
#elif  LCD_PIXEL_SIZE == 1
  // Set DEFAULT_BG_COLOR for 16 pixels in one cycle
  int count = h*CELLWIDTH / 16;
  uint32_t *p = (uint32_t *)cell_buffer;
  uint32_t clr = (GET_PALTETTE_COLOR(LCD_BG_COLOR)<< 0)|(GET_PALTETTE_COLOR(LCD_BG_COLOR)<< 8) |
                 (GET_PALTETTE_COLOR(LCD_BG_COLOR)<<16)|(GET_PALTETTE_COLOR(LCD_BG_COLOR)<<24);
  do {
    p[0] = clr;
    p[1] = clr;
    p[2] = clr;
    p[3] = clr;
    p += 4;
  } while(--count);
#else
#error "Write cell fill for different  LCD_PIXEL_SIZE"
#endif

// Draw grid
#if 1
  // Generate grid type list
  uint32_t trace_type = 0;
  for (t = 0; t < TRACES_MAX; t++) {
    if (trace[t].enabled) {
      trace_type |= (1 << trace[t].type);
      if (trace[t].type == TRC_SMITH && !ADMIT_MARKER_VALUE(trace[t].smith_format)) trace_type|= (1U << 31);
    }
  }
  c = GET_PALTETTE_COLOR(LCD_GRID_COLOR);
  // Draw rectangular plot
  if (trace_type & RECTANGULAR_GRID_MASK) {
    const int step = VNA_MODE(VNA_MODE_DOT_GRID) ? 2 : 1;
    for (x = 0; x < w; x++) {
      if (rectangular_grid_x(x + x0)) {
        for (y = 0; y < h*CELLWIDTH; y+=step*CELLWIDTH) cell_buffer[y + x] = c;
      }
    }
    for (y = 0; y < h; y++) {
      if (rectangular_grid_y(y + y0)) {
        for (x = 0; x < w; x+=step)
          if ((uint32_t)(x + x0 - CELLOFFSETX) <= WIDTH)
            cell_buffer[y * CELLWIDTH + x] = c;
      }
    }
  }
  // Smith greed
  if (trace_type & (1 << TRC_SMITH)) {
    if (trace_type & (1U << 31))
      cell_smith_grid(x0, y0, w, h, c);
    else
      cell_admit_grid(x0, y0, w, h, c);
  }
  // Polar greed
  else if (trace_type & (1 << TRC_POLAR))
    cell_polar_grid(x0, y0, w, h, c);
#endif

  // Draw traces
  for (t = TRACE_INDEX_COUNT-1; t >= 0; t--) {
    int i0 = 0, i1 = getTracesPoints(t); // Get points count in trace t
    if (i1 == 0) continue;
    index_t *index = trace_index[t];
    // On draw rectangular plot search index range in cell
    if (t < TRACES_MAX && ((1 << trace[t].type) & RECTANGULAR_GRID_MASK))
      search_index_range_x(x0, x0 + w, index, &i0, &i1);
    c = GET_PALTETTE_COLOR(LCD_TRACE_1_COLOR + t);
    for (int i = i0; i < i1; i++) {
      int x1 = index[i].x - x0;
      int y1 = index[i].y - y0;
      int x2 = index[i + 1].x - x0;
      int y2 = index[i + 1].y - y0;
      cell_drawline(x1, y1, x2, y2, c);
    }
  }

#ifdef __USE_GRID_VALUES__
  // Draw grid values (only right cells)
  if (VNA_MODE(VNA_MODE_SHOW_GRID) && x0 > (GRID_X_TEXT - CELLWIDTH))
    cell_draw_grid_values(x0, y0);
#endif


#if 1
  // draw marker symbols on each trace
  for (int i = 0; i < MARKERS_MAX; i++) {
    if (!markers[i].enabled)
      continue;
    int mk_idx = markers[i].index;
    for (t = 0; t < TRACES_MAX; t++) {
      if (!trace[t].enabled)
        continue;
      index_t *index = trace_index[t];
      const uint8_t *plate, *marker;
      x = index[mk_idx].x - x0 - X_MARKER_OFFSET;
      if (index[mk_idx].y < MARKER_HEIGHT * 2) {
        y = index[mk_idx].y - y0 + 1;
        plate = MARKER_RBITMAP(0);
        marker = MARKER_RBITMAP(i+1);
      } else {
        y = index[mk_idx].y - y0 - Y_MARKER_OFFSET;
        plate = MARKER_BITMAP(0);
        marker = MARKER_BITMAP(i+1);
      }
      // Check marker icon on cell
      if ((uint32_t)(x+MARKER_WIDTH ) < (CELLWIDTH  + MARKER_WIDTH ) &&
          (uint32_t)(y+MARKER_HEIGHT) < (CELLHEIGHT + MARKER_HEIGHT)) {
        // Draw marker plate
        lcd_set_foreground(LCD_TRACE_1_COLOR + t);
        cell_blit_bitmap(x, y, MARKER_WIDTH, MARKER_HEIGHT, plate);
        // Draw marker number
        lcd_set_foreground(LCD_TXT_SHADOW_COLOR);
        cell_blit_bitmap(x, y, MARKER_WIDTH, MARKER_HEIGHT, marker);
      }
    }
  }
#endif

#if 1
  // Draw trace and marker info (on the top)
  if (y0 <= marker_area_max())
    cell_draw_marker_info(x0, y0);
#endif

// Measure data output
#ifdef __VNA_MEASURE_MODULE__
  cell_draw_measure(x0, y0);
#endif

  // Draw reference position
  cell_draw_all_refpos(x0, y0);

#if 1
  // Need right clip cell render
  if (w < CELLWIDTH) {
    pixel_t *src = cell_buffer + CELLWIDTH;
    pixel_t *dst = cell_buffer + w;
    for (y = h; --y; src += CELLWIDTH - w)
      for (x = w; x--;)
        *dst++ = *src++;
  }
#endif
  // Draw cell on LCD
  lcd_bulk_continue(OFFSETX + x0, OFFSETY + y0, w, h);
}

void set_area_size(uint16_t w, uint16_t h) {
  area_width  = w;
  area_height = h;
}

static void draw_all_cells(void) {
  uint16_t m, n;
  uint16_t w = (area_width  + CELLWIDTH  - 1) / CELLWIDTH;
  uint16_t h = (area_height + CELLHEIGHT - 1) / CELLHEIGHT;
#ifdef __VNA_MEASURE_MODULE__
  measure_prepare();
#endif
#if 1
//  START_PROFILE
  for (n = 0; n < h; n++) {
    map_t update_map = markmap[n];
    for (m = 0; update_map && m < w; update_map>>=1, m++)
      if (update_map & 1)
        draw_cell(m * CELLWIDTH, n * CELLHEIGHT);
  }
#else
  START_PROFILE
  for (n = 0; n < h; n++)
    for (m = 0; m < w; m++)
      draw_cell(m * CELLWIDTH, n * CELLHEIGHT);
  lcd_bulk_finish();
  STOP_PROFILE
#endif

#if 0
  lcd_bulk_finish();
  for (m = 0; m < w; m++)
    for (n = 0; n < h; n++) {
      lcd_set_background((markmap[n] & (1 << m)) ? LCD_LOW_BAT_COLOR : LCD_NORMAL_BAT_COLOR);
      lcd_fill(m*CELLWIDTH+OFFSETX, n*CELLHEIGHT, 2, 2);
    }
#endif
  // clear map for next plotting
  clear_markmap();
  // Flush LCD buffer, wait completion (need call after end use lcd_bulk_continue mode)
  lcd_bulk_finish();
//  STOP_PROFILE
}

//
// Call this function then need fast draw marker and marker info
// Used in ui.c for leveler move marker, drag marker and etc.
void redraw_marker(int8_t marker) {
  if (marker == MARKER_INVALID || !markers[marker].enabled)
    return;
#ifdef __VNA_MEASURE_MODULE__
  if (marker == active_marker)
    measure_set_flag(MEASURE_UPD_FREQ);
#endif
  // Mark for update marker and text
  request_to_draw_marker(markers[marker].index);
  markmap_marker_area();
  redraw_request&= ~(REDRAW_MARKER); // reset all marker update
  redraw_request|= REDRAW_CELLS;     // Update cells
  draw_all();
}

static __attribute__((noinline)) void draw_freq_label(int xpos, char lm, const char *lbl, uint16_t st) {
  lcd_printf(xpos, FREQUENCIES_YPOS, "%c%s %15q" S_Hz, lm, lbl, get_sweep_frequency(st));
}

static void draw_frequencies(void) {
  char lm0 = lever_mode == LM_FREQ_0 ? S_SARROW[0] : ' ';
  char lm1 = lever_mode == LM_FREQ_1 ? S_SARROW[0] : ' ';
  // Draw frequency string
  lcd_set_colors(LCD_FG_COLOR, LCD_BG_COLOR);
  lcd_fill(0, HEIGHT + OFFSETY + 1, LCD_WIDTH, LCD_HEIGHT - HEIGHT - OFFSETY - 1);
  lcd_set_font(FONT_SMALL);
  // Prepare text for frequency string
  if ((props_mode & DOMAIN_MODE) == DOMAIN_FREQ) {
    if (FREQ_IS_CW()) {
      draw_freq_label(FREQUENCIES_XPOS1, lm0, "CW", ST_CW);
    } else if (FREQ_IS_STARTSTOP()) {
      draw_freq_label(FREQUENCIES_XPOS1, lm0, "START", ST_START);
      draw_freq_label(FREQUENCIES_XPOS2, lm1, "STOP",  ST_STOP);
    } else if (FREQ_IS_CENTERSPAN()) {
      draw_freq_label(FREQUENCIES_XPOS1, lm0, "CENTER", ST_CENTER);
      draw_freq_label(FREQUENCIES_XPOS2, lm1, "SPAN",   ST_SPAN);
    }
  } else {
    lcd_printf(FREQUENCIES_XPOS1, FREQUENCIES_YPOS, "START 0" S_SECOND "    VF = %d%%", velocity_factor);
    lcd_printf(FREQUENCIES_XPOS2, FREQUENCIES_YPOS, "STOP %F" S_SECOND " (%F" S_METRE ")", time_of_index(sweep_points-1), distance_of_index(sweep_points-1));
  }
  // Draw bandwidth and point count
  lcd_set_foreground(LCD_BW_TEXT_COLOR);
  lcd_printf(FREQUENCIES_XPOS3, FREQUENCIES_YPOS,"BW:%u" S_Hz " %up", get_bandwidth_frequency(config._bandwidth), sweep_points);
  lcd_set_font(FONT_NORMAL);
}

//**************************************************************************************
//            Draw/update calibration status panel
//**************************************************************************************
static void draw_cal_status(void) {
  uint32_t i;
  int x = CALIBRATION_INFO_POSX;
  int y = CALIBRATION_INFO_POSY;
  lcd_set_colors(LCD_DISABLE_CAL_COLOR, LCD_BG_COLOR);
  lcd_fill(x, y, OFFSETX - x, 10*(sFONT_STR_HEIGHT));
  lcd_set_font(FONT_SMALL);
  if (cal_status & CALSTAT_APPLY) {
    // Set 'C' string for slot status
    char c[4] = {'C', '0' + lastsaveid, 0, 0};
    if (lastsaveid == NO_SAVE_SLOT) c[1] = '*';
    if (cal_status & CALSTAT_INTERPOLATED){lcd_set_foreground(LCD_INTERP_CAL_COLOR); c[0] = 'c';}
    else  lcd_set_foreground(LCD_FG_COLOR);
    lcd_drawstring(x, y, c);
    lcd_set_foreground(LCD_FG_COLOR);
  }

  static const struct {char text, zero; uint16_t mask;} calibration_text[]={
    {'O', 0, CALSTAT_OPEN},
    {'S', 0, CALSTAT_SHORT},
    {'D', 0, CALSTAT_ED},
    {'R', 0, CALSTAT_ER},
    {'S', 0, CALSTAT_ES},
    {'T', 0, CALSTAT_ET},
    {'t', 0, CALSTAT_THRU},
    {'X', 0, CALSTAT_EX},
    {'E', 0, CALSTAT_ENHANCED_RESPONSE}
  };
  for (i = 0; i < ARRAY_COUNT(calibration_text); i++)
    if (cal_status & calibration_text[i].mask)
      lcd_drawstring(x, y+=sFONT_STR_HEIGHT, &calibration_text[i].text);

  if ((cal_status & CALSTAT_APPLY) && cal_power != current_props._power)
    lcd_set_foreground(LCD_DISABLE_CAL_COLOR);

  // 2,4,6,8 mA power or auto
  lcd_printf(x, y+=sFONT_STR_HEIGHT, "P%c", current_props._power > 3 ? ('a') : (current_props._power * 2 + '2'));
#ifdef __USE_SMOOTH__
  y+=FONT_STR_HEIGHT;
  uint8_t smooth = get_smooth_factor();
  if (smooth > 0){
    lcd_set_foreground(LCD_FG_COLOR);
    lcd_printf(x, y+=sFONT_STR_HEIGHT, "s%d", smooth);
  }
#endif
  lcd_set_font(FONT_NORMAL);
}

//**************************************************************************************
//            Draw battery level
//**************************************************************************************
#define BATTERY_TOP_LEVEL       4100
#define BATTERY_BOTTOM_LEVEL    3300
#define BATTERY_WARNING_LEVEL   3400
static int16_t last_vbat = 0;

static void draw_battery_status(void) {
  int16_t vbat = adc_vbat_read();
  if (vbat <= 0) {
    last_vbat = 0;
    return;
  }
  last_vbat = vbat;
  uint8_t string_buf[24];
  // Set battery color
  lcd_set_colors(vbat < BATTERY_WARNING_LEVEL ? LCD_LOW_BAT_COLOR : LCD_NORMAL_BAT_COLOR, LCD_BG_COLOR);
//  plot_printf(string_buf, sizeof string_buf, "V:%d", vbat);
//  lcd_drawstringV(string_buf, 1, 60);
  // Prepare battery bitmap image
  // Battery top
  int x = 0;
  string_buf[x++] = 0b00000000;
  string_buf[x++] = 0b00111100;
  string_buf[x++] = 0b00111100;
  string_buf[x++] = 0b11111111;
  // Fill battery status
  for (int power=BATTERY_TOP_LEVEL; power > BATTERY_BOTTOM_LEVEL; ){
    if ((x&3) == 0) {string_buf[x++] = 0b10000001; continue;}
    string_buf[x++] = (power > vbat) ? 0b10000001 : // Empty line
                                       0b10111101;  // Full line
    power-=100;
  }
  // Battery bottom
  string_buf[x++] = 0b10000001;
  string_buf[x++] = 0b11111111;
  // Draw battery
  lcd_blitBitmap(BATTERY_ICON_POSX, BATTERY_ICON_POSY, 8, x, string_buf);
}

//**************************************************************************************
//            Draw all request
//**************************************************************************************
void draw_all(void) {
#ifdef __USE_BACKUP__
  if (redraw_request & REDRAW_BACKUP)
    update_backup_data();
#endif
  bool unavailable = sweep_capture_unavailable();
  if ((redraw_request & REDRAW_PLOT) && !unavailable) plot_into_index();
  if (area_width == 0) {redraw_request = 0; return;}
  if (redraw_request & REDRAW_CLRSCR) {
    lcd_set_background(LCD_BG_COLOR);
    lcd_clear_screen();
  }
  const uint16_t cells = REDRAW_CELLS | REDRAW_MARKER | REDRAW_GRID_VALUE | REDRAW_REFERENCE | REDRAW_AREA;
  if (unavailable) {
    if (redraw_request & (cells | REDRAW_PLOT)) {
      lcd_set_colors(LCD_FG_COLOR, LCD_BG_COLOR);
      lcd_fill(OFFSETX, OFFSETY, area_width, area_height);
      lcd_printf(OFFSETX + CELLOFFSETX, OFFSETY + FONT_STR_HEIGHT, "%s", TRACE_UNAVAILABLE);
    }
  } else {
    if (redraw_request & REDRAW_AREA)
      force_set_markmap();
    else {
      if (redraw_request & REDRAW_MARKER) markmap_all_markers();
      if (redraw_request & REDRAW_REFERENCE) markmap_all_refpos();
#ifdef __USE_GRID_VALUES__
      if (redraw_request & REDRAW_GRID_VALUE) markmap_grid_values();
#endif
    }
    if (redraw_request & cells) draw_all_cells();
  }
  if (redraw_request & REDRAW_FREQUENCY)
    draw_frequencies();
  if (redraw_request & REDRAW_CAL_STATUS)
    draw_cal_status();
  if (redraw_request & (REDRAW_BATTERY | REDRAW_CLRSCR))
    draw_battery_status();
  redraw_request = 0;
}

void request_battery_redraw(void) {
  int16_t vbat = adc_vbat_read();
  if (vbat <= 0)
    last_vbat = 0;
  else if (vbat != last_vbat)
    request_to_redraw(REDRAW_BATTERY);
}

//**************************************************************************************
//            Set update mask for next screen update
//**************************************************************************************
void request_to_redraw(uint16_t mask) {
  redraw_request|= mask;
}

void plot_init(void) {
  request_to_redraw(REDRAW_PLOT | REDRAW_ALL);
  draw_all();
}
