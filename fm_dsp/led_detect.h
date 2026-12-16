/**
 * \file  led_detect.h   (v2 - rapida, rama fm-dsp-v2)
 * \brief Deteccion de 4 LEDs rojos en YCbCr 4:2:2, superposicion VGA y
 *        generacion de trama $GATE de LONGITUD FIJA para el ESP32 (Dron G2).
 *
 * Cambios respecto a la v1:
 *   1. Croma primero: el test de color se hace una vez por PAREJA de pixeles
 *      (en 4:2:2 dos pixeles comparten Cb/Cr) y solo si pasa se mira la Y.
 *   2. Agrupacion por TRAMOS (runs) de fila: se llama a led_add_run() una vez
 *      por tramo de pixeles rojos contiguos, no una vez por pixel.
 *   3. Modo "un solo campo" (led_field_only = 1): se procesa solo una de las
 *      dos semi-imagenes entrelazadas (filas pares). Mitad de trabajo y sin
 *      "peine" de entrelazado cuando el dron se mueve.
 *   4. ROI de seguimiento (led_roi_enable = 1): si en el frame anterior se
 *      encontro la puerta, solo se busca en una ventana alrededor de ella.
 *      Si se pierde, el siguiente frame vuelve a buscar en toda la imagen.
 *   5. Trama $GATE de longitud FIJA (36 bytes ASCII) sin sprintf, o binaria
 *      de 14 bytes (GATE_BINARY = 1). Tiempo de envio constante.
 *
 * Cambios G2 del 16/12/2026 (rama fm-dsp-v2):
 *   6. GATE_BINARY = 1 por defecto: trama binaria de 14 bytes (decision del grupo).
 *   7. led_debug_format(): escribe la trama tal cual se envia (bytes en hex)
 *      y la traduccion de cada campo, para verla en un monitor serie.
 */
#ifndef LED_DETECT_H_
#define LED_DETECT_H_

#include <stdio.h>
#include <stdint.h>

/******************************************************************************
**              PARAMETROS CALIBRABLES EN VIVO (CCS -> Expressions)
******************************************************************************/
volatile int led_y_min       = 55;   /* Brillo minimo (55 rojos oscuros; 100+ LEDs fuertes) */
volatile int led_cr_min      = 158;  /* Rojo minimo (original: 150, estricto: 170)          */
volatile int led_cb_max      = 136;  /* Permite nucleo de LED algo rosado; bloquea magenta  */
volatile int led_crcb_min    = 42;   /* Diferencia minima Cr - Cb (orig: 35, estricto: 55)  */
volatile int led_hue_ratio   = 14;   /* 14 => (Cr-128)*10 >= 14*(128-Cb) (1.4x anti-piel)   */
volatile int led_merge_px    = 12;   /* Radio de agrupacion de un mismo LED (px)            */
volatile int led_min_pix     = 6;    /* Pixeles minimos por LED (equivalentes a frame lleno)*/
volatile int led_max_pix     = 1800; /* Pixeles maximos por LED (descarta caras y paredes)  */
volatile int led_max_box     = 80;   /* Lado maximo de cada punto (px)                      */
volatile int led_deadband    = 20;   /* Zona muerta para diagnostico en consola             */
volatile int led_invert_x    = 0;    /* 1 = invertir signo de cx                            */
volatile int led_invert_y    = 0;    /* 1 = invertir signo de cy                            */
volatile int led_chroma_swap = 0;    /* 1 si el plano de croma viene como Cr Cb             */
volatile int led_show_mask   = 0;    /* 1 = pinta en azul los pixeles aceptados en VGA      */
volatile int led_print_every = 30;   /* Depuracion cada N frames (30 = 1 vez/s), LED_DEBUG_OUT*/

/* --- Nuevos en v2 --- */
volatile int led_field_only  = 1;    /* 1 = solo filas pares (un campo): x2 rapido, sin peine*/
volatile int led_roi_enable  = 1;    /* 1 = buscar solo cerca de la ultima puerta detectada  */
volatile int led_roi_margin  = 48;   /* Margen fijo de la ROI (px) + medio tamano del marco  */
volatile int led_vga_every   = 2;    /* Refrescar VGA 1 de cada N frames (0 = nunca)         */

/******************************************************************************
**              TIPOS Y CONSTANTES
******************************************************************************/
#define LED_MAX_CLUSTERS   96
#define LED_N              4
#define GATE_FRAME_MAX     64

/* 1 = binaria de 14 bytes (OPCION ELEGIDA, 16/12/2026): mas corta (1,2 ms a
 *     115200), cabe entera en la FIFO de 16 bytes de la UART y el ESP32 la
 *     lee sin convertir texto a numeros.
 * 0 = ASCII $GATE de longitud fija (36 bytes, legible a simple vista)       */
#ifndef GATE_BINARY
#define GATE_BINARY        1
#endif

#if GATE_BINARY
#define GATE_FRAME_LEN     14
#else
#define GATE_FRAME_LEN     36
#endif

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

    /* Diagnostico v2 (ver en CCS -> Expressions, sin printf) */
    int      roi_used;               /* 1 si este frame se busco solo en la ROI */
    int      roi_x0, roi_y0, roi_x1, roi_y1;
    uint32_t t_detect_us;            /* Deteccion + trama + UART (latencia)     */
    uint32_t t_total_us;             /* Todo el frame, incluido VGA             */
    uint32_t t_period_us;            /* Tiempo entre frames procesados          */
    uint32_t fps_x10;                /* Frames/s procesados x10 (300 = 30.0)    */
    uint32_t dropped;                /* Frames de camara descartados por la ISR */
} led_result_t;

led_result_t led_res;

/******************************************************************************
**              ESTADO DE LA ROI (seguimiento entre frames)
******************************************************************************/
static int led_roi_valid = 0;
static int led_roi_nx0, led_roi_ny0, led_roi_nx1, led_roi_ny1;

/******************************************************************************
**              DETECCION Y FILTRADO EN YCbCr 4:2:2
******************************************************************************/
static int led_blob_valid(const led_cluster_t *c, int min_pix, int max_pix,
                          int max_box, int ystep)
{
    int bw = (int)(c->x1 - c->x0) + 1;
    int bh = (int)(c->y1 - c->y0) + ystep;

    if (c->n < min_pix || c->n > max_pix)   return 0;
    if (bw > max_box || bh > max_box)       return 0;
    if (bw > 3 * bh + 8 || bh > 3 * bw + 8) return 0;
    return 1;
}

/* Anade un tramo horizontal [xa..xb] de la fila y (todos sus pixeles rojos).
 * wgt = peso de cada pixel (2 si se procesa un solo campo).                 */
static void led_add_run(led_cluster_t *cl, int *ncl, int *last,
                        int xa, int xb, int y, int r, int wgt)
{
    int k, cnt = xb - xa + 1;
    int32_t n  = (int32_t)cnt * wgt;
    int32_t sx = (int32_t)(xa + xb) * cnt / 2 * wgt;   /* suma exacta de x */
    int32_t sy = (int32_t)y * n;

    /* Probar primero el ultimo cluster usado (casi siempre es el bueno) */
    k = *last;
    if (k >= 0 && k < *ncl &&
        xb >= cl[k].x0 - r && xa <= cl[k].x1 + r &&
        y  >= cl[k].y0 - r && y  <= cl[k].y1 + r)
        goto hit;

    for (k = 0; k < *ncl; k++) {
        if (xb >= cl[k].x0 - r && xa <= cl[k].x1 + r &&
            y  >= cl[k].y0 - r && y  <= cl[k].y1 + r)
            goto hit;
    }
    if (*ncl < LED_MAX_CLUSTERS) {
        k = (*ncl)++;
        cl[k].sx = sx; cl[k].sy = sy; cl[k].n = n;
        cl[k].x0 = (int16_t)xa; cl[k].x1 = (int16_t)xb;
        cl[k].y0 = cl[k].y1 = (int16_t)y;
        *last = k;
    }
    return;

hit:
    cl[k].sx += sx; cl[k].sy += sy; cl[k].n += n;
    if (xa < cl[k].x0) cl[k].x0 = (int16_t)xa;
    if (xb > cl[k].x1) cl[k].x1 = (int16_t)xb;
    if (y  < cl[k].y0) cl[k].y0 = (int16_t)y;
    if (y  > cl[k].y1) cl[k].y1 = (int16_t)y;
    *last = k;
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

/* Cierra el tramo abierto (si lo hay) y lo manda a los clusters */
#define LED_FLUSH_RUN()                                                     \
    do { if (run_n) {                                                       \
        led_add_run(cl, &ncl, &last, run_x0, run_x0 + run_n - 1, y, r, wgt);\
        n_red += run_n * wgt; run_n = 0; } } while (0)

/* NOTA: x_off debe ser PAR para que las parejas Cb/Cr queden alineadas
 * (OFFSET2 = (720-640)/2 = 40 -> OK). y_off par para que field_only coja
 * siempre el mismo campo (OFFSET1 = 4 en NTSC -> OK).                       */
static void led_detect(const unsigned char *Y, const unsigned char *C, int stride,
                       int x_off, int y_off, int disp_w, int disp_h,
                       unsigned short *rgb, led_result_t *res)
{
    static led_cluster_t cl[LED_MAX_CLUSTERS];
    int ncl = 0, last = -1, x, y, k, j;
    int best[LED_N];
    int n_red = 0;
    int run_x0 = 0, run_n = 0;
    int rx0, ry0, rx1, ry1;

    /* Copia local de parametros volatile (1 lectura por frame) */
    int y_min       = led_y_min;
    int cr_min      = led_cr_min;
    int cb_max      = led_cb_max;
    int crcb_min    = led_crcb_min;
    int hue_ratio   = led_hue_ratio;
    int r           = led_merge_px < 1 ? 1 : led_merge_px;
    int min_pix     = led_min_pix;
    int max_pix     = led_max_pix;
    int max_box     = led_max_box;
    int ob          = led_chroma_swap ? 1 : 0;   /* offset de Cb en la pareja */
    int orr         = led_chroma_swap ? 0 : 1;   /* offset de Cr en la pareja */
    int ystep       = led_field_only ? 2 : 1;
    int wgt         = ystep;                     /* peso por pixel            */
    int show_mask   = (rgb != 0) && (led_show_mask != 0);

    res->n_red   = 0;
    res->n_blobs = 0;
    res->n_leds  = 0;
    res->found   = 0;
    res->img_cx  = res->img_cy = 0;
    res->cx      = res->cy     = 0;
    res->w       = res->h      = 0;
    res->cmd     = CMD_NADA;

    /* ---- Zona de busqueda: ROI si hay seguimiento, si no imagen entera ---- */
    if (led_roi_enable && led_roi_valid) {
        rx0 = led_roi_nx0; ry0 = led_roi_ny0;
        rx1 = led_roi_nx1; ry1 = led_roi_ny1;
        res->roi_used = 1;
    } else {
        rx0 = 0; ry0 = 0; rx1 = disp_w; ry1 = disp_h;
        res->roi_used = 0;
    }
    rx0 &= ~1;                     /* parejas de croma alineadas            */
    if (ystep == 2) ry0 &= ~1;     /* mismo campo siempre (filas pares)     */
    res->roi_x0 = rx0; res->roi_y0 = ry0; res->roi_x1 = rx1; res->roi_y1 = ry1;

    for (y = ry0; y < ry1; y += ystep) {
        const unsigned char *rowY = Y + (y + y_off) * stride + x_off;
        const unsigned char *rowC = C + (y + y_off) * stride + x_off;
        unsigned short *rowRgb    = show_mask ? (rgb + y * disp_w) : 0;

        run_n = 0;
        for (x = rx0; x < rx1; x += 2) {
            int cb = (int)rowC[x + ob];
            int cr = (int)rowC[x + orr];
            int d_cr, d_cb, i;

            /* 1) Test de croma: una vez por pareja de pixeles */
            if (cr < cr_min || cb > cb_max || (cr - cb) < crcb_min) {
                LED_FLUSH_RUN();
                continue;
            }
            d_cr = cr - 128;
            d_cb = 128 - cb;
            if (d_cb > 0 && (d_cr * 10) < (hue_ratio * d_cb)) {
                LED_FLUSH_RUN();
                continue;
            }

            /* 2) Test de luma: pixel a pixel */
            for (i = 0; i < 2; i++) {
                if ((int)rowY[x + i] >= y_min) {
                    if (run_n == 0) run_x0 = x + i;
                    run_n++;
                    if (rowRgb) rowRgb[x + i] = 0x001F;
                } else {
                    LED_FLUSH_RUN();
                }
            }
        }
        LED_FLUSH_RUN();
    }
    res->n_red = n_red;

    led_merge(cl, &ncl, r);

    for (k = 0; k < ncl; k++) {
        if (led_blob_valid(&cl[k], min_pix, max_pix, max_box, ystep)) res->n_blobs++;
    }

    for (j = 0; j < LED_N; j++) {
        int bi = -1;
        for (k = 0; k < ncl; k++) {
            int used = 0, q;
            if (!led_blob_valid(&cl[k], min_pix, max_pix, max_box, ystep)) continue;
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

    led_roi_valid = 0;                 /* por defecto: perdido -> imagen entera */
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
        int sx = 0, sy = 0, sw, sh, m;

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

        /* ROI del siguiente frame: marco + margen proporcional a su tamano */
        m = led_roi_margin + ((sw > sh ? sw : sh) >> 1) + max_box / 2;
        led_roi_nx0 = minx - m; if (led_roi_nx0 < 0)      led_roi_nx0 = 0;
        led_roi_ny0 = miny - m; if (led_roi_ny0 < 0)      led_roi_ny0 = 0;
        led_roi_nx1 = maxx + m; if (led_roi_nx1 > disp_w) led_roi_nx1 = disp_w;
        led_roi_ny1 = maxy + m; if (led_roi_ny1 > disp_h) led_roi_ny1 = disp_h;
        led_roi_valid = 1;
    }
}

/******************************************************************************
**              SUPERPOSICION GRAFICA VGA (RGB565)
******************************************************************************/
#define RGB565_VERDE    0x07E0
#define RGB565_AMARILLO 0xFFE0
#define RGB565_BLANCO   0xFFFF
#define RGB565_CIAN     0x07FF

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

static void led_rect(unsigned short *img, int w, int h, int x0, int y0, int x1, int y1, unsigned short c)
{
    int i;
    for (i = x0; i < x1; i++) { led_plot(img, w, h, i, y0, c); led_plot(img, w, h, i, y1 - 1, c); }
    for (i = y0; i < y1; i++) { led_plot(img, w, h, x0, i, c); led_plot(img, w, h, x1 - 1, i, c); }
}

static void led_draw(unsigned short *img, int w, int h, const led_result_t *res)
{
    int j;
    if (!img) return;
    led_cross(img, w, h, w / 2, h / 2, 6, RGB565_BLANCO);
    if (res->roi_used)   /* recuadro cian = zona en la que se ha buscado */
        led_rect(img, w, h, res->roi_x0, res->roi_y0, res->roi_x1, res->roi_y1, RGB565_CIAN);
    for (j = 0; j < res->n_leds; j++)
        led_cross(img, w, h, res->led[j].x, res->led[j].y, 10, RGB565_VERDE);
    if (res->found)
        led_cross(img, w, h, res->img_cx, res->img_cy, 8, RGB565_AMARILLO);
}

/******************************************************************************
**              TRAMA $GATE DE LONGITUD FIJA PARA ESP32
**
**  ASCII (GATE_BINARY = 0), SIEMPRE 36 bytes:
**      $GATE,SSSSS,F,sXXX,sYYY,WWW,HHH*CS\r\n
**      $GATE,01532,1,-120,+040,210,185*xx\r\n
**      $GATE,01533,0,+000,+000,000,000*xx\r\n
**    Mismos campos y mismo checksum XOR que antes, pero con ceros a la
**    izquierda y signo siempre presente. strtol/atoi/sscanf lo leen igual.
**
**  Binaria (GATE_BINARY = 1), SIEMPRE 14 bytes, little-endian:
**      [0]=0xA5 [1]=0x5A [2..3]=seq [4]=found [5..6]=cx (int16)
**      [7..8]=cy (int16) [9..10]=w (uint16) [11..12]=h (uint16)
**      [13]=XOR de los bytes 2..12
******************************************************************************/
static int led_clamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

#if !GATE_BINARY
/* Escribe v (>= 0) con exactamente 'digits' cifras, con ceros a la izquierda */
static char *led_put_udec(char *p, unsigned int v, int digits)
{
    char *q = p + digits;
    while (q > p) { *--q = (char)('0' + (v % 10u)); v /= 10u; }
    return p + digits;
}

static char *led_put_sdec(char *p, int v, int digits)
{
    if (v < 0) { *p++ = '-'; v = -v; } else { *p++ = '+'; }
    return led_put_udec(p, (unsigned int)v, digits);
}
#endif

static int led_build_gate_frame(const led_result_t *res, uint16_t seq, char *out)
{
    int found = res->found ? 1 : 0;
    int cx = found ? led_clamp(res->cx, -999, 999) : 0;
    int cy = found ? led_clamp(res->cy, -999, 999) : 0;
    int w  = found ? led_clamp(res->w,     0, 999) : 0;
    int h  = found ? led_clamp(res->h,     0, 999) : 0;
    int i;
    uint8_t cs = 0;

#if GATE_BINARY
    uint8_t *b = (uint8_t *)out;
    b[0]  = 0xA5u;               b[1]  = 0x5Au;
    b[2]  = (uint8_t)(seq & 0xFFu);
    b[3]  = (uint8_t)(seq >> 8);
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
    p = led_put_udec(p, (unsigned int)seq, 5); *p++ = ',';
    *p++ = (char)('0' + found);                *p++ = ',';
    p = led_put_sdec(p, cx, 3);                *p++ = ',';
    p = led_put_sdec(p, cy, 3);                *p++ = ',';
    p = led_put_udec(p, (unsigned int)w, 3);   *p++ = ',';
    p = led_put_udec(p, (unsigned int)h, 3);

    /* XOR de todos los caracteres entre '$' y '*' (igual que la v1) */
    for (i = 1; i < (int)(p - out); i++) cs ^= (uint8_t)out[i];

    *p++ = '*';
    *p++ = hex[cs >> 4];
    *p++ = hex[cs & 0x0F];
    *p++ = '\r';
    *p++ = '\n';
    *p   = '\0';                 /* para printf; no se envia */
    return (int)(p - out);       /* siempre GATE_FRAME_LEN (36) */
#endif
}

/******************************************************************************
**              SALIDA DE DEPURACION (LABORATORIO)
**
**  Escribe en 'buf' la trama que se acaba de enviar al ESP32 y su traduccion:
**
**  [GATE] f=1532  A5 5A FC 05 01 88 FF 28 00 D2 00 B9 00 xx
**         seq=1532 found=1 cx=-120 cy=+40 w=210 h=185 cs=xx OK
**         IZQUIERDA | det=1850us tot=6200us fps=30.0 drop=0 roi=1
**
**  La traduccion se hace LEYENDO LOS BYTES de la trama (no las variables), asi
**  que lo que se ve es exactamente lo que recibe el ESP32. "cs ... OK" = el
**  checksum recalculado coincide con el enviado.
**  Tabla de bytes de la trama binaria: ver led_build_gate_frame().
******************************************************************************/
#if defined(LED_DEBUG_OUT) && (LED_DEBUG_OUT != 0)
static const char *led_cmd_name(char c)
{
    switch (c) {
    case CMD_ARRIBA:    return "ARRIBA";
    case CMD_ABAJO:     return "ABAJO";
    case CMD_IZQUIERDA: return "IZQUIERDA";
    case CMD_DERECHA:   return "DERECHA";
    case CMD_CENTRADO:  return "CENTRADO";
    default:            return "SIN PUERTA";
    }
}

/* buf debe tener al menos 256 bytes. Devuelve el numero de caracteres. */
static int led_debug_format(char *buf, const char *frame, int len,
                            const led_result_t *res)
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
    /* ASCII: se imprime la trama tal cual, sin el \r\n final */
    p += sprintf(p, "[GATE] f=%lu  %.*s", (unsigned long)res->frame,
                 len > 2 ? len - 2 : len, frame);
    (void)i;
#endif
    p += sprintf(p, "\r\n       %s | det=%luus tot=%luus fps=%lu.%lu drop=%lu roi=%d\r\n\r\n",
                 led_cmd_name(res->cmd),
                 (unsigned long)res->t_detect_us, (unsigned long)res->t_total_us,
                 (unsigned long)(res->fps_x10 / 10u), (unsigned long)(res->fps_x10 % 10u),
                 (unsigned long)res->dropped, res->roi_used);
    return (int)(p - buf);
}
#endif

#endif /* LED_DETECT_H_ */
