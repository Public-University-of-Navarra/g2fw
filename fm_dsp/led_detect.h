/**
 * \file  led_detect.h
 * \brief Deteccion de 4 LEDs rojos en YCbCr 4:2:2, superposicion VGA y
 *        generacion de trama ASCII $GATE para el ESP32 (Dron G2).
 */
#ifndef LED_DETECT_H_
#define LED_DETECT_H_

#include <stdio.h>
#include <stdint.h>

/******************************************************************************
**              PARAMETROS CALIBRABLES EN VIVO (CCS -> Expressions)
*******************************************************************************
** Punto intermedio calibrado para camara analogica CVBS (TVP5147):
**   - Mas permisivo que cr=170/ratio=18/cb=126 para no perder rojos reales
**     ni nucleos brillantes de LED.
**   - Sigue rechazando piel humana (ratio ~1.0-1.25), madera/naranja (<1.1)
**     y superficies grandes (led_max_pix / led_max_box).
******************************************************************************/
volatile int led_y_min       = 55;   /* Brillo minimo (55 rojos oscuros; 100+ LEDs fuertes) */
volatile int led_cr_min      = 158;  /* Rojo minimo (original: 150, estricto: 170)          */
volatile int led_cb_max      = 136;  /* Permite nucleo de LED algo rosado; bloquea magenta  */
volatile int led_crcb_min    = 42;   /* Diferencia minima Cr - Cb (orig: 35, estricto: 55)  */
volatile int led_hue_ratio   = 14;   /* 14 => (Cr-128)*10 >= 14*(128-Cb) (1.4x anti-piel)   */
volatile int led_step        = 1;    /* 1 = 100% pixeles (evita parpadeo en puntos chicos)  */
volatile int led_merge_px    = 12;   /* Radio de agrupacion de un mismo LED (px)            */
volatile int led_min_pix     = 6;    /* Pixeles minimos por LED (ajustado a led_step = 1)   */
volatile int led_max_pix     = 1800; /* Pixeles maximos por LED (descarta caras y paredes)  */
volatile int led_max_box     = 80;   /* Lado maximo de cada punto en pantalla (px)          */
volatile int led_deadband    = 20;   /* Zona muerta para diagnostico en consola             */
volatile int led_invert_x    = 0;    /* 1 = invertir signo de cx                            */
volatile int led_invert_y    = 0;    /* 1 = invertir signo de cy                            */
volatile int led_chroma_swap = 0;    /* 1 si el plano de croma viene como Cr Cb             */
volatile int led_show_mask   = 0;    /* 1 = pinta en azul los pixeles aceptados en VGA      */
volatile int led_print_every = 15;   /* Frecuencia de printf en consola CCS                 */

/******************************************************************************
**              TIPOS Y CONSTANTES
******************************************************************************/
#define LED_MAX_CLUSTERS   96
#define LED_N              4
#define GATE_FRAME_MAX     64

#define CMD_ARRIBA         'U'
#define CMD_ABAJO          'D'
#define CMD_IZQUIERDA      'L'
#define CMD_DERECHA        'R'
#define CMD_CENTRADO       'C'
#define CMD_NADA           'N'

typedef struct {
    int32_t sx, sy;
    int32_t n;
    int16_t x0, y0, x1, y1;
} led_cluster_t;

typedef struct {
    int x, y;
    int n;
} led_t;

typedef struct {
    uint32_t frame;          /* Contador total de frames procesados          */
    int      n_red;          /* Pixeles que pasan el filtro de color         */
    int      n_blobs;        /* Manchas validas tras filtro geometrico       */
    int      found;          /* 1 si se detecta el marco de 4 LEDs, 0 si no  */
    int      n_leds;         /* LEDs validos detectados (0..4)               */
    led_t    led[LED_N];     /* Ordenados: sup-izq, sup-der, inf-izq, inf-der*/
    int      img_cx, img_cy; /* Centro en pantalla (0..639, 0..479) para VGA */
    int      cx, cy;         /* Centro respecto al centro de imagen (trama)  */
    int      w, h;           /* Ancho y alto aparentes del marco (px)        */
    char     cmd;            /* Diagnostico local: U, D, L, R, C, N          */
} led_result_t;

led_result_t led_res;

/******************************************************************************
**              DETECCION Y FILTRADO EN YCbCr 4:2:2
******************************************************************************/
static int led_blob_valid(const led_cluster_t *c, int min_pix, int max_pix, int max_box)
{
    int bw = (int)(c->x1 - c->x0) + 1;
    int bh = (int)(c->y1 - c->y0) + 1;

    if (c->n < min_pix || c->n > max_pix)   return 0;
    if (bw > max_box || bh > max_box)       return 0;
    if (bw > 3 * bh + 8 || bh > 3 * bw + 8) return 0;
    return 1;
}

static void led_add(led_cluster_t *cl, int *ncl, int x, int y, int r)
{
    int k;
    for (k = 0; k < *ncl; k++) {
        if (x >= cl[k].x0 - r && x <= cl[k].x1 + r &&
            y >= cl[k].y0 - r && y <= cl[k].y1 + r) {
            cl[k].sx += x;
            cl[k].sy += y;
            cl[k].n++;
            if (x < cl[k].x0) cl[k].x0 = (int16_t)x;
            if (x > cl[k].x1) cl[k].x1 = (int16_t)x;
            if (y < cl[k].y0) cl[k].y0 = (int16_t)y;
            if (y > cl[k].y1) cl[k].y1 = (int16_t)y;
            return;
        }
    }
    if (*ncl < LED_MAX_CLUSTERS) {
        cl[*ncl].sx = x;
        cl[*ncl].sy = y;
        cl[*ncl].n  = 1;
        cl[*ncl].x0 = cl[*ncl].x1 = (int16_t)x;
        cl[*ncl].y0 = cl[*ncl].y1 = (int16_t)y;
        (*ncl)++;
    }
}

static void led_merge(led_cluster_t *cl, int *ncl, int r)
{
    int a, b, merged = 1;
    while (merged) {
        merged = 0;
        for (a = 0; a < *ncl && !merged; a++) {
            for (b = a + 1; b < *ncl; b++) {
                if (cl[b].x0 <= cl[a].x1 + r && cl[b].x1 >= cl[a].x0 - r &&
                    cl[b].y0 <= cl[a].y1 + r && cl[b].y1 >= cl[a].y0 - r) {
                    cl[a].sx += cl[b].sx;
                    cl[a].sy += cl[b].sy;
                    cl[a].n  += cl[b].n;
                    if (cl[b].x0 < cl[a].x0) cl[a].x0 = cl[b].x0;
                    if (cl[b].x1 > cl[a].x1) cl[a].x1 = cl[b].x1;
                    if (cl[b].y0 < cl[a].y0) cl[a].y0 = cl[b].y0;
                    if (cl[b].y1 > cl[a].y1) cl[a].y1 = cl[b].y1;
                    cl[b] = cl[*ncl - 1];
                    (*ncl)--;
                    merged = 1;
                    break;
                }
            }
        }
    }
}

static char led_command(int cx, int cy, int dead)
{
    int ax = cx < 0 ? -cx : cx;
    int ay = cy < 0 ? -cy : cy;
    if (ax <= dead && ay <= dead) return CMD_CENTRADO;
    if (ax >= ay) return cx > 0 ? CMD_DERECHA : CMD_IZQUIERDA;
    return cy > 0 ? CMD_ABAJO : CMD_ARRIBA;
}

static void led_detect(const unsigned char *Y, const unsigned char *C, int stride,
                       int x_off, int y_off, int disp_w, int disp_h,
                       unsigned short *rgb, led_result_t *res)
{
    static led_cluster_t cl[LED_MAX_CLUSTERS];
    int ncl = 0, x, y, k, j;
    int best[LED_N];

    /* Copia local de parametros volatile (1 lectura por frame -> rapido en DSP) */
    int y_min       = led_y_min;
    int cr_min      = led_cr_min;
    int cb_max      = led_cb_max;
    int crcb_min    = led_crcb_min;
    int hue_ratio   = led_hue_ratio;
    int step        = led_step < 1 ? 1 : (led_step > 4 ? 4 : led_step);
    int r           = led_merge_px < 1 ? 1 : led_merge_px;
    int min_pix     = led_min_pix;
    int max_pix     = led_max_pix;
    int max_box     = led_max_box;
    int chroma_swap = led_chroma_swap;
    int show_mask   = (rgb != 0) && (led_show_mask != 0);

    res->n_red   = 0;
    res->n_blobs = 0;
    res->n_leds  = 0;
    res->found   = 0;
    res->img_cx  = res->img_cy = 0;
    res->cx      = res->cy     = 0;
    res->w       = res->h      = 0;
    res->cmd     = CMD_NADA;

    for (y = 0; y < disp_h; y += step) {
        const unsigned char *rowY = Y + (y + y_off) * stride;
        const unsigned char *rowC = C + (y + y_off) * stride;
        unsigned short *rowRgb    = show_mask ? (rgb + y * disp_w) : 0;

        for (x = 0; x < disp_w; x += step) {
            int sx = x + x_off;
            int ci = sx & ~1;
            int yv = (int)rowY[sx];
            int cb, cr, d_cr, d_cb;

            if (yv < y_min) continue;

            if (chroma_swap) { cr = (int)rowC[ci]; cb = (int)rowC[ci + 1]; }
            else             { cb = (int)rowC[ci]; cr = (int)rowC[ci + 1]; }

            if (cr < cr_min)          continue;
            if (cb > cb_max)          continue;
            if ((cr - cb) < crcb_min) continue;

            /* Rechaza tonos piel, madera y naranja (Cb bajo con Cr moderado) */
            d_cr = cr - 128;
            d_cb = 128 - cb;
            if (d_cb > 0 && (d_cr * 10) < (hue_ratio * d_cb))
                continue;

            res->n_red++;
            led_add(cl, &ncl, x, y, r);
            if (rowRgb) rowRgb[x] = 0x001F;
        }
    }
    led_merge(cl, &ncl, r);

    for (k = 0; k < ncl; k++) {
        if (led_blob_valid(&cl[k], min_pix, max_pix, max_box)) res->n_blobs++;
    }

    for (j = 0; j < LED_N; j++) {
        int bi = -1;
        for (k = 0; k < ncl; k++) {
            int used = 0, q;
            if (!led_blob_valid(&cl[k], min_pix, max_pix, max_box)) continue;
            for (q = 0; q < j; q++) if (best[q] == k) used = 1;
            if (!used && (bi < 0 || cl[k].n > cl[bi].n)) bi = k;
        }
        best[j] = bi;
    }

    for (j = 0; j < LED_N; j++) {
        if (best[j] < 0) break;
        res->led[j].x = (int)(cl[best[j]].sx / cl[best[j]].n);
        res->led[j].y = (int)(cl[best[j]].sy / cl[best[j]].n);
        res->led[j].n = (int)cl[best[j]].n;
        res->n_leds++;
    }

    if (res->n_leds < LED_N) return;

    /* Ordenar esquinas: 2 superiores primero, luego izquierda -> derecha */
    for (j = 0; j < LED_N - 1; j++) {
        for (k = j + 1; k < LED_N; k++) {
            if (res->led[k].y < res->led[j].y) {
                led_t t = res->led[j]; res->led[j] = res->led[k]; res->led[k] = t;
            }
        }
    }
    if (res->led[1].x < res->led[0].x) { led_t t = res->led[0]; res->led[0] = res->led[1]; res->led[1] = t; }
    if (res->led[3].x < res->led[2].x) { led_t t = res->led[2]; res->led[2] = res->led[3]; res->led[3] = t; }

    {
        int minx = res->led[0].x, maxx = minx;
        int miny = res->led[0].y, maxy = miny;
        int sx = 0, sy = 0, sw, sh;

        for (j = 0; j < LED_N; j++) {
            sx += res->led[j].x;
            sy += res->led[j].y;
            if (res->led[j].x < minx) minx = res->led[j].x;
            if (res->led[j].x > maxx) maxx = res->led[j].x;
            if (res->led[j].y < miny) miny = res->led[j].y;
            if (res->led[j].y > maxy) maxy = res->led[j].y;
        }

        sw = maxx - minx;
        sh = maxy - miny;

        /* Validacion geometrica del marco */
        if (sw < 8 || sh < 8 || sw > 3 * sh || sh > 3 * sw) return;

        res->found  = 1;
        res->img_cx = sx / LED_N;
        res->img_cy = sy / LED_N;
        res->cx     = res->img_cx - (disp_w / 2);
        res->cy     = res->img_cy - (disp_h / 2);
        if (led_invert_x) res->cx = -res->cx;
        if (led_invert_y) res->cy = -res->cy;
        res->w   = sw;
        res->h   = sh;
        res->cmd = led_command(res->cx, res->cy, led_deadband);
    }
}

/******************************************************************************
**              SUPERPOSICION GRAFICA VGA (RGB565)
******************************************************************************/
#define RGB565_VERDE    0x07E0
#define RGB565_AMARILLO 0xFFE0
#define RGB565_BLANCO   0xFFFF

static void led_plot(unsigned short *img, int w, int h, int x, int y, unsigned short c)
{
    if (x >= 0 && x < w && y >= 0 && y < h) img[y * w + x] = c;
}

static void led_cross(unsigned short *img, int w, int h, int x, int y, int len, unsigned short c)
{
    int i, t;
    for (i = -len; i <= len; i++) {
        for (t = -1; t <= 1; t++) {
            led_plot(img, w, h, x + i, y + t, c);
            led_plot(img, w, h, x + t, y + i, c);
        }
    }
}

static void led_draw(unsigned short *img, int w, int h, const led_result_t *res)
{
    int j;
    if (!img) return;
    led_cross(img, w, h, w / 2, h / 2, 6, RGB565_BLANCO);
    for (j = 0; j < res->n_leds; j++)
        led_cross(img, w, h, res->led[j].x, res->led[j].y, 10, RGB565_VERDE);
    if (res->found)
        led_cross(img, w, h, res->img_cx, res->img_cy, 8, RGB565_AMARILLO);
}

/******************************************************************************
**              TRAMA ASCII $GATE PARA ESP32
**  Formato: $GATE,<seq>,<found>,<cx>,<cy>,<w>,<h>*<cs>\r\n
******************************************************************************/
static int led_build_gate_frame(const led_result_t *res, uint16_t seq, char *out)
{
    int body_len, total_len, i;
    uint8_t cs = 0;

    if (res->found) {
        body_len = sprintf(out, "$GATE,%u,1,%d,%d,%d,%d",
                           (unsigned int)seq, res->cx, res->cy, res->w, res->h);
    } else {
        body_len = sprintf(out, "$GATE,%u,0,0,0,0,0", (unsigned int)seq);
    }

    /* XOR de todos los caracteres entre '$' (indice 1) y '*' (body_len) */
    for (i = 1; i < body_len; i++) {
        cs ^= (uint8_t)out[i];
    }

    total_len = body_len + sprintf(&out[body_len], "*%02X\r\n", (unsigned int)cs);
    return total_len;
}

/******************************************************************************
**              CONSOLA DE DEPURACION CCS
******************************************************************************/
#if !defined(LED_DEBUG_PRINT) || (LED_DEBUG_PRINT != 0)
static const char *led_cmd_name(char c)
{
    switch (c) {
    case CMD_ARRIBA:    return "ARRIBA";
    case CMD_ABAJO:     return "ABAJO";
    case CMD_IZQUIERDA: return "IZQUIERDA";
    case CMD_DERECHA:   return "DERECHA";
    case CMD_CENTRADO:  return "CENTRADO";
    default:            return "SIN MARCO";
    }
}

static void led_print(const led_result_t *res, const char *gate_str)
{
    printf("f=%lu | leds=%d (blobs=%d, px=%d) | %s | %s",
           (unsigned long)res->frame, res->n_leds, res->n_blobs, res->n_red,
           led_cmd_name(res->cmd), gate_str);
}
#endif

#endif /* LED_DETECT_H_ */
