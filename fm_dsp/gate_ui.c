#pragma diag_suppress 1
/**
 * \file  gate_ui.c
 * \brief Implementacion de trama $GATE (binaria 14 B / ASCII 36 B),
 *        formateo de depuracion y OSD VGA en RGB565.
 */
#include <stdio.h>
#include "gate_ui.h"

/******************************************************************************
**              SUPERPOSICION GRAFICA VGA Y OSD (RGB565)
******************************************************************************/
#if LED_VGA_ENABLE
#define RGB565_NEGRO    0x0000u
#define RGB565_ROJO     0xF800u
#define RGB565_VERDE    0x07E0u
#define RGB565_AMARILLO 0xFFE0u
#define RGB565_BLANCO   0xFFFFu
#define RGB565_CIAN     0x07FFu

static void vga_plot(unsigned short *img, int w, int h, int x, int y, unsigned short c)
{
    if (x >= 0 && x < w && y >= 0 && y < h) img[y * w + x] = c;
}

static void vga_fill_rect(unsigned short *img, int w, int h,
                          int x0, int y0, int x1, int y1, unsigned short c)
{
    int x, y;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    for (y = y0; y < y1; y++) {
        unsigned short *row = img + y * w;
        for (x = x0; x < x1; x++) row[x] = c;
    }
}

static void vga_cross(unsigned short *img, int w, int h, int x, int y, int len, unsigned short c)
{
    int i, t;
    for (i = -len; i <= len; i++) {
        for (t = -1; t <= 1; t++) {
            vga_plot(img, w, h, x + i, y + t, c);
            vga_plot(img, w, h, x + t, y + i, c);
        }
    }
}

static void vga_rect(unsigned short *img, int w, int h, int x0, int y0, int x1, int y1, unsigned short c)
{
    int i;
    for (i = x0; i < x1; i++) { vga_plot(img, w, h, i, y0, c); vga_plot(img, w, h, i, y1 - 1, c); }
    for (i = y0; i < y1; i++) { vga_plot(img, w, h, x0, i, c); vga_plot(img, w, h, x1 - 1, i, c); }
}

/* Linea Bresenham entera (~2 px de grosor) para dibujar el marco real rotado */
static void vga_line(unsigned short *img, int w, int h,
                     int x0, int y0, int x1, int y1, unsigned short c)
{
    int dx = x1 - x0;
    int dy = y1 - y0;
    int sx = (dx >= 0) ? 1 : -1;
    int sy = (dy >= 0) ? 1 : -1;
    int err, e2;

    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    err = dx - dy;

    for (;;) {
        vga_plot(img, w, h, x0, y0, c);
        vga_plot(img, w, h, x0 + 1, y0, c);
        vga_plot(img, w, h, x0, y0 + 1, c);
        if (x0 == x1 && y0 == y1) break;
        e2 = err << 1;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 <  dx) { err += dx; y0 += sy; }
    }
}

static const uint8_t *vga_glyph_5x7(char c)
{
    static const uint8_t digits[10][5] = {
        {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
        {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
        {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
        {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
        {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}
    };
    static const uint8_t alpha[26][5] = {
        {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36},
        {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C},
        {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
        {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F},
        {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01},
        {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
        {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F},
        {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
        {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
        {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01},
        {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F},
        {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
        {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}
    };
    static const uint8_t sym_colon[5] = {0x00,0x36,0x36,0x00,0x00};
    static const uint8_t sym_dot[5]   = {0x00,0x60,0x60,0x00,0x00};
    static const uint8_t sym_plus[5]  = {0x08,0x08,0x3E,0x08,0x08};
    static const uint8_t sym_minus[5] = {0x08,0x08,0x08,0x08,0x08};
    static const uint8_t sym_space[5] = {0x00,0x00,0x00,0x00,0x00};

    if (c >= '0' && c <= '9') return digits[c - '0'];
    if (c >= 'A' && c <= 'Z') return alpha[c - 'A'];
    if (c == ':') return sym_colon;
    if (c == '.') return sym_dot;
    if (c == '+') return sym_plus;
    if (c == '-') return sym_minus;
    return sym_space;
}

static void vga_draw_text(unsigned short *img, int w, int h,
                          int x, int y, const char *str, int scale, unsigned short c)
{
    int cx = x;
    while (*str) {
        const uint8_t *g = vga_glyph_5x7(*str++);
        int col, row, sx, sy;
        for (col = 0; col < 5; col++) {
            uint8_t bits = g[col];
            for (row = 0; row < 7; row++) {
                if (bits & (1u << row)) {
                    for (sy = 0; sy < scale; sy++) {
                        for (sx = 0; sx < scale; sx++) {
                            vga_plot(img, w, h, cx + col * scale + sx, y + row * scale + sy, c);
                        }
                    }
                }
            }
        }
        cx += 6 * scale;
    }
}

static void vga_draw_osd(unsigned short *img, int w, int h, const led_result_t *res)
{
    char line_fps[48];
    char line_cmd[48];
    unsigned short cmd_color;
    uint32_t cam_fps = res->cam_fps_x10;
    uint32_t dsp_fps = res->fps_x10;

    if (!led_osd_enable) return;

    vga_fill_rect(img, w, h, 0, 0, w, 22, RGB565_NEGRO);

    sprintf(line_fps, "FPS CAM:%lu.%lu DSP:%lu.%lu",
            (unsigned long)(cam_fps / 10u), (unsigned long)(cam_fps % 10u),
            (unsigned long)(dsp_fps / 10u), (unsigned long)(dsp_fps % 10u));
    vga_draw_text(img, w, h, 8, 4, line_fps, 2, RGB565_CIAN);

    if (res->cmd == CMD_CENTRADO)  cmd_color = RGB565_VERDE;
    else if (res->cmd == CMD_NADA) cmd_color = RGB565_ROJO;
    else                           cmd_color = RGB565_AMARILLO;

    if (res->found) {
        sprintf(line_cmd, "IR:%s X:%+d Y:%+d", led_cmd_name(res->cmd), res->cx, res->cy);
    } else {
        sprintf(line_cmd, "IR:%s", led_cmd_name(res->cmd));
    }
    vga_draw_text(img, w, h, 280, 4, line_cmd, 2, cmd_color);

    /* Barra inferior de calibracion: color medido en la sonda (cuadrado
     * blanco) y contadores de errores de imagen (LCD/VGA/CAM = 0 es lo normal) */
    if (led_probe_enable) {
        char line_probe[48];
        char line_err[48];
        vga_fill_rect(img, w, h, 0, h - 22, w, h, RGB565_NEGRO);
        sprintf(line_probe, "SONDA Y:%d CB:%d CR:%d", res->probe_y, res->probe_cb, res->probe_cr);
        vga_draw_text(img, w, h, 8, h - 18, line_probe, 2, RGB565_BLANCO);
        sprintf(line_err, "LCD:%lu VGA:%lu CAM:%lu",
                (unsigned long)(res->lcd_errors % 100000u),
                (unsigned long)(res->vga_resets % 1000u),
                (unsigned long)(res->vpif_restarts % 1000u));
        vga_draw_text(img, w, h, 330, h - 18, line_err, 2,
                      (res->lcd_errors || res->vga_resets || res->vpif_restarts)
                      ? RGB565_AMARILLO : RGB565_VERDE);
    }
}

void vga_draw_overlay(unsigned short *img, int w, int h, const led_result_t *res)
{
    int j;
    if (!img) return;
    vga_cross(img, w, h, w / 2, h / 2, 6, RGB565_BLANCO);

    /* Cuadrado blanco donde mide la sonda de color (4x4 px) */
    if (led_probe_enable) {
        int px = led_probe_x & ~1, py = led_probe_y;
        vga_rect(img, w, h, px - 3, py - 3, px + 7, py + 7, RGB565_BLANCO);
    }

    /* Caja verde ajustada al tamano real de cada LED detectado */
    for (j = 0; j < res->n_leds; j++) {
        int pad = 2;
        vga_rect(img, w, h,
                 res->led[j].x0 - pad, res->led[j].y0 - pad,
                 res->led[j].x1 + 1 + pad, res->led[j].y1 + 1 + pad,
                 RGB565_VERDE);
    }

    /* Marco cian real (4 aristas en orden ciclico -> sigue la rotacion)
     * + cruz verde dentro de los 4 LEDs del marco + cruz amarilla central */
    if (res->found) {
        for (j = 0; j < LED_N; j++) {
            int nj = (j + 1) & 3;
            vga_line(img, w, h,
                     res->led[j].x,  res->led[j].y,
                     res->led[nj].x, res->led[nj].y,
                     RGB565_CIAN);
            vga_cross(img, w, h,
                      res->led[j].x, res->led[j].y,
                      10, RGB565_VERDE);
        }
        vga_cross(img, w, h, res->img_cx, res->img_cy, 8, RGB565_AMARILLO);
    }

    vga_draw_osd(img, w, h, res);
}
#endif /* LED_VGA_ENABLE */

/******************************************************************************
**              TRAMA $GATE PARA ESP32
******************************************************************************/
static int gate_clamp(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

#if !GATE_BINARY
static char *gate_put_udec(char *p, unsigned int v, int digits)
{
    char *q = p + digits;
    while (q > p) { *--q = (char)('0' + (v % 10u)); v /= 10u; }
    return p + digits;
}

static char *gate_put_sdec(char *p, int v, int digits)
{
    if (v < 0) { *p++ = '-'; v = -v; } else { *p++ = '+'; }
    return gate_put_udec(p, (unsigned int)v, digits);
}
#endif

int gate_build_frame(const led_result_t *res, uint16_t seq, char *out)
{
    int found = res->found ? 1 : 0;
    int cx = found ? gate_clamp(res->cx, -999, 999) : 0;
    int cy = found ? gate_clamp(res->cy, -999, 999) : 0;
    int w  = found ? gate_clamp(res->w,     0, 999) : 0;
    int h  = found ? gate_clamp(res->h,     0, 999) : 0;
    int i;
    uint8_t cs = 0;

#if GATE_BINARY
    uint8_t *b = (uint8_t *)out;
    b[0]  = 0xA5u;                           b[1]  = 0x5Au;
    b[2]  = (uint8_t)(seq & 0xFFu);          b[3]  = (uint8_t)(seq >> 8);
    b[4]  = (uint8_t)found;
    b[5]  = (uint8_t)((uint16_t)cx & 0xFFu); b[6]  = (uint8_t)((uint16_t)cx >> 8);
    b[7]  = (uint8_t)((uint16_t)cy & 0xFFu); b[8]  = (uint8_t)((uint16_t)cy >> 8);
    b[9]  = (uint8_t)(w & 0xFF);             b[10] = (uint8_t)(w >> 8);
    b[11] = (uint8_t)(h & 0xFF);             b[12] = (uint8_t)(h >> 8);
    for (i = 2; i < 13; i++) cs ^= b[i];
    b[13] = cs;
    return GATE_FRAME_LEN;
#else
    static const char hex[] = "0123456789ABCDEF";
    char *p = out;

    *p++ = '$'; *p++ = 'G'; *p++ = 'A'; *p++ = 'T'; *p++ = 'E'; *p++ = ',';
    p = gate_put_udec(p, (unsigned int)seq, 5); *p++ = ',';
    *p++ = (char)('0' + found);                 *p++ = ',';
    p = gate_put_sdec(p, cx, 3);                *p++ = ',';
    p = gate_put_sdec(p, cy, 3);                *p++ = ',';
    p = gate_put_udec(p, (unsigned int)w, 3);   *p++ = ',';
    p = gate_put_udec(p, (unsigned int)h, 3);

    for (i = 1; i < (int)(p - out); i++) cs ^= (uint8_t)out[i];

    *p++ = '*';
    *p++ = hex[cs >> 4];
    *p++ = hex[cs & 0x0F];
    *p++ = '\r';
    *p++ = '\n';
    *p   = '\0';
    return (int)(p - out);
#endif
}

/******************************************************************************
**              FORMATO DE DEPURACION (LABORATORIO)
******************************************************************************/
#if LED_DEBUG_OUT
int gate_debug_format(char *buf, const char *frame, int len, const led_result_t *res)
{
    char *p = buf;
    int i;
#if GATE_BINARY
    const uint8_t *b = (const uint8_t *)frame;
    uint8_t cs = 0;

    p += sprintf(p, "[GATE] f=%lu  ", (unsigned long)res->frame);
    for (i = 0; i < len; i++) p += sprintf(p, "%02X ", (unsigned int)b[i]);
    for (i = 2; i < 13; i++) cs ^= b[i];
    p += sprintf(p, "\r\n       seq=%u found=%u cx=%+d cy=%+d w=%u h=%u cs=%02X %s",
                 (unsigned int)((uint16_t)b[2] | ((uint16_t)b[3] << 8)),
                 (unsigned int)b[4],
                 (int)(int16_t)((uint16_t)b[5] | ((uint16_t)b[6] << 8)),
                 (int)(int16_t)((uint16_t)b[7] | ((uint16_t)b[8] << 8)),
                 (unsigned int)((uint16_t)b[9]  | ((uint16_t)b[10] << 8)),
                 (unsigned int)((uint16_t)b[11] | ((uint16_t)b[12] << 8)),
                 (unsigned int)b[13], (cs == b[13]) ? "OK" : "MAL");
#else
    p += sprintf(p, "[GATE] f=%lu  %.*s", (unsigned long)res->frame,
                 len > 2 ? len - 2 : len, frame);
    (void)i;
#endif
    p += sprintf(p, "\r\n       %s | cam=%lu.%lu dsp=%lu.%lu fps | det=%luus tot=%luus drop=%lu roi=%d",
                 led_cmd_name(res->cmd),
                 (unsigned long)(res->cam_fps_x10 / 10u), (unsigned long)(res->cam_fps_x10 % 10u),
                 (unsigned long)(res->fps_x10 / 10u), (unsigned long)(res->fps_x10 % 10u),
                 (unsigned long)res->t_detect_us, (unsigned long)res->t_total_us,
                 (unsigned long)res->dropped, res->roi_used);
    /* Calibracion (sonda de color) y diagnostico de cuelgues:
     *   lcd = errores del LCDC (FIFO vacia / sincronismo), vga = rearranques
     *   por VGA congelada, vpif = rearranques de captura, perdidos = texto
     *   de depuracion descartado */
    p += sprintf(p, "\r\n       sonda Y=%d Cb=%d Cr=%d | lcd=%lu vga=%lu vpif=%lu perdidos=%lu\r\n\r\n",
                 res->probe_y, res->probe_cb, res->probe_cr,
                 (unsigned long)res->lcd_errors, (unsigned long)res->vga_resets,
                 (unsigned long)res->vpif_restarts, (unsigned long)res->dbg_lost);
    return (int)(p - buf);
}
#endif /* LED_DEBUG_OUT */