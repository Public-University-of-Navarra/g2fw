#pragma diag_suppress 1
/**
 * \file  led_detect.c
 * \brief Motor de deteccion de 4 LEDs rojos en YCbCr 4:2:2 (croma primero,
 *        agrupacion por tramos horizontales, modo campo unico, ROI y
 *        seleccion de cuarteta rectangular con perspectiva invariante a rotacion).
 */
#include <math.h>
#include "led_detect.h"

/******************************************************************************
**              PARAMETROS CALIBRABLES EN VIVO (CCS -> Expressions)
**  Guia de ajuste y perfiles recomendados: readme-dsp-hibrido.md, seccion 4.
******************************************************************************/
volatile int led_y_min       = 55;   /* Brillo minimo (55 rojos oscuros; 100+ LEDs fuertes) */
volatile int led_cr_min      = 150;  /* Rojo minimo (original: 150, estricto: 170)          */
volatile int led_cb_max      = 142;  /* Permite nucleo de LED algo rosado; bloquea magenta  */
volatile int led_crcb_min    = 36;   /* Diferencia minima Cr - Cb (orig: 35, estricto: 55)  */
volatile int led_hue_ratio   = 14;   /* 14 => (Cr-128)*10 >= 14*(128-Cb) (1.4x anti-piel)   */
volatile int led_merge_px    = 12;   /* Radio de agrupacion de un mismo LED (px)            */
volatile int led_min_pix     = 4;    /* Pixeles minimos por LED (equivalentes a frame lleno)*/
volatile int led_max_pix     = 8000; /* Pixeles maximos por LED (descarta caras y paredes)  */
volatile int led_max_box     = 160;  /* Lado maximo de cada punto (px)                      */
volatile int led_deadband    = 20;   /* Zona muerta para comando CENTRADO (px)              */
volatile int led_invert_x    = 0;    /* 1 = invertir signo de cx                            */
volatile int led_invert_y    = 0;    /* 1 = invertir signo de cy                            */
volatile int led_chroma_swap = 0;    /* 1 si el plano de croma viene como Cr Cb             */
volatile int led_show_mask   = 0;    /* 1 = pinta en azul los pixeles aceptados en VGA      */
volatile int led_osd_enable  = 1;    /* 1 = barras OSD: arriba FPS/comando, abajo sonda/err */
volatile int led_print_every = 30;   /* Depuracion cada N frames (30 = 1 vez/s)             */

volatile int led_field_only  = 1;    /* 1 = solo filas pares (un campo): x2 rapido          */
volatile int led_roi_enable  = 1;    /* 1 = buscar solo cerca de la ultima puerta detectada */
volatile int led_roi_margin  = 48;   /* Margen fijo de la ROI (px) + medio tamano del marco */
volatile int led_vga_every   = 2;    /* Refrescar VGA 1 de cada N frames (0 = nunca)        */

/* Filtros de forma rectangular con perspectiva (hibrido G2).
 * Con perspectiva el rectangulo se proyecta como trapecio isosceles: al menos
 * un par de lados opuestos sigue paralelo (pmin) y las dos diagonales miden
 * casi lo mismo (diag_err). Un valor < 0 desactiva el filtro correspondiente. */
volatile int led_par_tol     = 67;   /* Mejor par opuesto paralelo: sin^2(ang)*1000         */
                                     /* 18=8 deg, 45=12 deg, 67=15 deg, 117=20 deg          */
volatile int led_par2_tol    = -1;   /* Segundo par opuesto (-1=libre por perspectiva;      */
                                     /* subir a 67..117 en banco para rectangulo estricto)  */
volatile int led_diag_tol    = 200;  /* Diferencia max de diagonales (x1000 de la suma)     */
volatile int led_size_ratio  = 4;    /* Pixeles del LED mayor <= N x los del menor (<=0 off)*/
volatile int led_min_side_px = 10;   /* Lado minimo entre LEDs consecutivos del marco (px)  */

/* Medida del tamano y calibracion de color */
volatile int led_wh_edges    = 1;    /* 1 = w/h por aristas reales (no cambia al girar);    */
                                     /* 0 = caja alineada con la pantalla (version previa) */
volatile int led_probe_enable = 1;   /* 1 = mide Y/Cb/Cr en led_probe_x/y (OSD y depuracion)*/
volatile int led_probe_x     = 320;  /* Punto de la sonda (por defecto la cruz blanca      */
volatile int led_probe_y     = 240;  /* del centro de la pantalla)                         */

led_result_t led_res;

/******************************************************************************
**              TIPOS INTERNOS Y ESTADO DE LA ROI
******************************************************************************/
/* 10 candidatos => hasta 210 cuartetas (mas robusto ante distractores rojos) */
#define LED_MAX_CANDS 10

typedef struct {
    int32_t sx, sy;
    int32_t n;
    int16_t x0, y0, x1, y1;
} led_cluster_t;

typedef struct {
    int     par_tol;
    int     par2_tol;
    int     diag_tol;
    int     size_ratio;
    int32_t min_side_sq;
} led_geom_t;

static int led_roi_valid = 0;
static int led_roi_nx0, led_roi_ny0, led_roi_nx1, led_roi_ny1;

/******************************************************************************
**              FUNCIONES INTERNAS DE CLUSTERING Y FILTRADO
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

static void led_add_run(led_cluster_t *cl, int *ncl, int *last,
                        int xa, int xb, int y, int r, int wgt)
{
    int k, cnt = xb - xa + 1;
    int32_t n  = (int32_t)cnt * wgt;
    int32_t sx = (((int32_t)(xa + xb) * cnt) >> 1) * wgt;
    int32_t sy = (int32_t)y * n;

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

/* Ordena 4 puntos en sentido horario alrededor de su centroide (0..360 grados)
 * y rota el ciclo para dejar: 0=sup-izq, 1=sup-der, 2=inf-der, 3=inf-izq. */
static void led_sort_cyclic(led_t q[LED_N])
{
    int32_t cx4 = (int32_t)q[0].x + q[1].x + q[2].x + q[3].x;
    int32_t cy4 = (int32_t)q[0].y + q[1].y + q[2].y + q[3].y;
    int i, j, best_k, best_ysum;
    led_t tmp[LED_N];

    for (i = 0; i < LED_N - 1; i++) {
        for (j = i + 1; j < LED_N; j++) {
            int32_t dxi = (int32_t)q[i].x * 4 - cx4;
            int32_t dyi = (int32_t)q[i].y * 4 - cy4;
            int32_t dxj = (int32_t)q[j].x * 4 - cx4;
            int32_t dyj = (int32_t)q[j].y * 4 - cy4;
            int hi = (dyi > 0 || (dyi == 0 && dxi >= 0)) ? 0 : 1;
            int hj = (dyj > 0 || (dyj == 0 && dxj >= 0)) ? 0 : 1;
            int swap = 0;

            if (hi != hj) {
                if (hi > hj) swap = 1;
            } else if ((dxi * dyj - dyi * dxj) < 0) {
                swap = 1;
            }
            if (swap) {
                led_t t = q[i]; q[i] = q[j]; q[j] = t;
            }
        }
    }

    /* Arista superior = pareja consecutiva (q[k], q[k+1]) con menor suma de Y */
    best_k = 0;
    best_ysum = q[0].y + q[1].y;
    for (i = 1; i < LED_N; i++) {
        int ni = (i + 1) & 3;
        int ysum = q[i].y + q[ni].y;
        if (ysum < best_ysum || (ysum == best_ysum && q[i].x < q[best_k].x)) {
            best_ysum = ysum;
            best_k = i;
        }
    }
    if (best_k != 0) {
        for (i = 0; i < LED_N; i++) tmp[i] = q[(best_k + i) & 3];
        for (i = 0; i < LED_N; i++) q[i] = tmp[i];
    }
}

/* Puntuacion euclidea con perspectiva invariante a rotacion (menor = mejor, -1 = descartada) */
static int led_score_quad(const led_t q[LED_N], const led_geom_t *g,
                          int *out_minx, int *out_miny,
                          int *out_maxx, int *out_maxy)
{
    int i;
    int minx = q[0].x, maxx = minx;
    int miny = q[0].y, maxy = miny;
    int n_min = q[0].n, n_max = q[0].n;
    int32_t ex[LED_N], ey[LED_N], s[LED_N];
    int32_t d1x, d1y, d2x, d2y, d1_sq, d2_sq, diag_sum, diag_diff, diag_err;
    int32_t mx_err, my_err, mid_sq, mid_err;
    float c02, c13, p02, p13, pmin, pmax;
    int par_pen, size_pen;

    for (i = 0; i < LED_N; i++) {
        int ni = (i + 1) & 3;
        if (q[i].x < minx) minx = q[i].x;
        if (q[i].x > maxx) maxx = q[i].x;
        if (q[i].y < miny) miny = q[i].y;
        if (q[i].y > maxy) maxy = q[i].y;
        if (q[i].n < n_min) n_min = q[i].n;
        if (q[i].n > n_max) n_max = q[i].n;
        ex[i] = (int32_t)(q[ni].x - q[i].x);
        ey[i] = (int32_t)(q[ni].y - q[i].y);
        s[i]  = ex[i] * ex[i] + ey[i] * ey[i];
        if (s[i] < g->min_side_sq) return -1;
    }

    /* 1. Convexidad estricta: descarta formas cruzadas o concavas */
    for (i = 0; i < LED_N; i++) {
        int ni = (i + 1) & 3;
        if ((ex[i] * ey[ni] - ey[i] * ex[ni]) <= 0) return -1;
    }

    /* 2. Los 4 LEDs del marco deben tener tamano parecido */
    if (n_min <= 0) return -1;
    if (g->size_ratio > 0 && n_max > g->size_ratio * n_min) return -1;

    /* 3. Paralelismo de lados opuestos con perspectiva (FPU hardware C674x):
     *    sin^2(angulo) = cruz^2 / (|a|^2 |b|^2).
     *    p02 = arista superior vs inferior; p13 = arista derecha vs izquierda. */
    c02 = (float)ex[0] * (float)ey[2] - (float)ey[0] * (float)ex[2];
    c13 = (float)ex[1] * (float)ey[3] - (float)ey[1] * (float)ex[3];
    p02 = (c02 * c02) / ((float)s[0] * (float)s[2]);
    p13 = (c13 * c13) / ((float)s[1] * (float)s[3]);
    if (p02 < p13) { pmin = p02; pmax = p13; }
    else           { pmin = p13; pmax = p02; }

    if (g->par_tol  >= 0 && (pmin * 1000.0f) > (float)g->par_tol)  return -1;
    if (g->par2_tol >= 0 && (pmax * 1000.0f) > (float)g->par2_tol) return -1;

    /* 4. Lados opuestos <= 2.23:1 (al cuadrado <= 5; cubre perspectiva yaw 60 deg)
     *    y relacion de aspecto ancho/alto <= 3:1 (al cuadrado <= 9) */
    if (s[0] > 5 * s[2] || s[2] > 5 * s[0]) return -1;
    if (s[1] > 5 * s[3] || s[3] > 5 * s[1]) return -1;
    if (s[0] > 9 * s[1] || s[1] > 9 * s[0]) return -1;
    if (s[2] > 9 * s[3] || s[3] > 9 * s[2]) return -1;

    /* 5. Diagonales q[0]-q[2] y q[1]-q[3] */
    d1x = (int32_t)(q[2].x - q[0].x);
    d1y = (int32_t)(q[2].y - q[0].y);
    d2x = (int32_t)(q[3].x - q[1].x);
    d2y = (int32_t)(q[3].y - q[1].y);
    d1_sq = d1x * d1x + d1y * d1y;
    d2_sq = d2x * d2x + d2y * d2y;
    diag_sum = d1_sq + d2_sq;
    if (diag_sum < (g->min_side_sq << 1)) return -1;

    /* Cruce de diagonales en su punto medio (tolera trapecios en perspectiva 2:1) */
    mx_err = (int32_t)(q[0].x + q[2].x) - (q[1].x + q[3].x);
    my_err = (int32_t)(q[0].y + q[2].y) - (q[1].y + q[3].y);
    mid_sq = mx_err * mx_err + my_err * my_err;
    if (mid_sq > (diag_sum >> 2)) return -1; /* Sin desbordamiento en int32 */
    mid_err = (mid_sq * 4000) / diag_sum;

    /* Igualdad de diagonales (descarta rombos y paralelogramos torcidos) */
    diag_diff = d1_sq - d2_sq;
    if (diag_diff < 0) diag_diff = -diag_diff;
    diag_err = (diag_diff * 1000) / diag_sum;
    if (g->diag_tol >= 0 && diag_err > g->diag_tol) return -1;

    /* Desempate a favor del mejor paralelismo y los 4 LEDs de tamano mas parejo */
    par_pen  = (int)(pmin * 2000.0f);
    size_pen = (n_max > 0) ? (((n_max - n_min) * 120) / n_max) : 0;

    *out_minx = minx; *out_miny = miny;
    *out_maxx = maxx; *out_maxy = maxy;
    return (int)(mid_err * 2 + diag_err + par_pen + size_pen);
}

static char led_command(int cx, int cy, int dead)
{
    int ax = cx < 0 ? -cx : cx;
    int ay = cy < 0 ? -cy : cy;
    if (ax <= dead && ay <= dead) return CMD_CENTRADO;
    if (ax >= ay) return cx > 0 ? CMD_DERECHA : CMD_IZQUIERDA;
    return cy > 0 ? CMD_ABAJO : CMD_ARRIBA;
}

const char *led_cmd_name(char c)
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

#define LED_FLUSH_RUN()                                                     \
    do { if (run_n) {                                                       \
        led_add_run(cl, &ncl, &last, run_x0, run_x0 + run_n - 1, y, r, wgt);\
        n_red += run_n * wgt; run_n = 0; } } while (0)

/******************************************************************************
**              DETECCION PRINCIPAL EN YCbCr 4:2:2
******************************************************************************/
void led_detect(const unsigned char * restrict Y,
                const unsigned char * restrict C,
                int stride, int x_off, int y_off,
                int disp_w, int disp_h,
                unsigned short * restrict rgb,
                led_result_t *res)
{
    static led_cluster_t cl[LED_MAX_CLUSTERS];
    led_t cands[LED_MAX_CANDS], q[LED_N], best_q[LED_N];
    int cand_idx[LED_MAX_CANDS];
    led_geom_t geom;
    int ncl = 0, nc = 0, last = -1, x, y, k, j, a, b, c, d;
    int best_score = -1;
    int best_minx = 0, best_miny = 0, best_maxx = 0, best_maxy = 0;
    int n_red = 0;
    int run_x0 = 0, run_n = 0;
    int rx0, ry0, rx1, ry1;
    int sx = 0, sy = 0, sw, sh, m;

    /* Copia local de parametros volatile (1 lectura por frame) */
    int y_min     = led_y_min;
    int cr_min    = led_cr_min;
    int cb_max    = led_cb_max;
    int crcb_min  = led_crcb_min;
    int hue_ratio = led_hue_ratio;
    int r         = led_merge_px < 1 ? 1 : led_merge_px;
    int min_pix   = led_min_pix;
    int max_pix   = led_max_pix;
    int max_box   = led_max_box;
    int ob        = led_chroma_swap ? 1 : 0;
    int orr       = led_chroma_swap ? 0 : 1;
    int ystep     = led_field_only ? 2 : 1;
    int wgt       = ystep;
    int show_mask = (rgb != 0) && (led_show_mask != 0);
    int min_side  = led_min_side_px;
    int sz_ratio  = led_size_ratio;

    if (min_side < 4)   min_side = 4;
    if (sz_ratio > 100) sz_ratio = 100;

    geom.par_tol     = led_par_tol;
    geom.par2_tol    = led_par2_tol;
    geom.diag_tol    = led_diag_tol;
    geom.size_ratio  = sz_ratio;
    geom.min_side_sq = (int32_t)min_side * (int32_t)min_side;

    res->n_red    = 0;
    res->n_blobs  = 0;
    res->n_leds   = 0;
    res->found    = 0;
    res->frame_x0 = res->frame_y0 = 0;
    res->frame_x1 = res->frame_y1 = 0;
    res->img_cx   = res->img_cy   = 0;
    res->cx       = res->cy       = 0;
    res->w        = res->h        = 0;
    res->cmd      = CMD_NADA;

    /* Sonda de color: media de un cuadrado de 4x4 px en (led_probe_x, led_probe_y).
     * Se apunta la camara para que un LED quede en ese punto y se leen Y/Cb/Cr
     * en el OSD o en la depuracion para fijar los umbrales de color. */
    if (led_probe_enable) {
        int px = led_probe_x, py = led_probe_y, sy_, s_y = 0, s_cb = 0, s_cr = 0;
        if (px < 0) px = 0;
        if (px > disp_w - 4) px = disp_w - 4;
        if (py < 0) py = 0;
        if (py > disp_h - 4) py = disp_h - 4;
        px &= ~1;
        for (sy_ = 0; sy_ < 4; sy_++) {
            const unsigned char *pY = Y + (py + sy_ + y_off) * stride + x_off + px;
            const unsigned char *pC = C + (py + sy_ + y_off) * stride + x_off + px;
            s_y  += pY[0] + pY[1] + pY[2] + pY[3];
            s_cb += pC[ob] + pC[2 + ob];
            s_cr += pC[orr] + pC[2 + orr];
        }
        res->probe_y  = s_y  >> 4;
        res->probe_cb = s_cb >> 3;
        res->probe_cr = s_cr >> 3;
    }

    if (led_roi_enable && led_roi_valid) {
        rx0 = led_roi_nx0; ry0 = led_roi_ny0;
        rx1 = led_roi_nx1; ry1 = led_roi_ny1;
        res->roi_used = 1;
    } else {
        rx0 = 0; ry0 = 0; rx1 = disp_w; ry1 = disp_h;
        res->roi_used = 0;
    }
    if (rx0 < 0) rx0 = 0;
    rx0 &= ~1;
    if (rx1 > disp_w) rx1 = disp_w;
    rx1 &= ~1;
    if (ry0 < 0) ry0 = 0;
    if (ry1 > disp_h) ry1 = disp_h;
    if (ystep == 2) ry0 &= ~1;
    res->roi_x0 = rx0; res->roi_y0 = ry0; res->roi_x1 = rx1; res->roi_y1 = ry1;

    for (y = ry0; y < ry1; y += ystep) {
        const unsigned char * restrict rowY = Y + (y + y_off) * stride + x_off;
        const unsigned char * restrict rowC = C + (y + y_off) * stride + x_off;
        unsigned short * restrict rowRgb    = show_mask ? (rgb + y * disp_w) : 0;

        run_n = 0;
        for (x = rx0; x < rx1; x += 2) {
            int cb = (int)rowC[x + ob];
            int cr = (int)rowC[x + orr];
            int d_cr, d_cb, i;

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

            for (i = 0; i < 2; i++) {
                if ((int)rowY[x + i] >= y_min) {
                    if (run_n == 0) run_x0 = x + i;
                    run_n++;
                    if (rowRgb) rowRgb[x + i] = 0x001Fu;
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

    /* Recoger hasta LED_MAX_CANDS manchas validas ordenadas de mayor a menor */
    for (j = 0; j < LED_MAX_CANDS; j++) {
        int bi = -1;
        for (k = 0; k < ncl; k++) {
            int used = 0, u;
            if (!led_blob_valid(&cl[k], min_pix, max_pix, max_box, ystep)) continue;
            for (u = 0; u < nc; u++) {
                if (cand_idx[u] == k) { used = 1; break; }
            }
            if (!used && (bi < 0 || cl[k].n > cl[bi].n)) bi = k;
        }
        if (bi < 0) break;
        cand_idx[nc] = bi;
        cands[nc].x  = (int)(cl[bi].sx / cl[bi].n);
        cands[nc].y  = (int)(cl[bi].sy / cl[bi].n);
        cands[nc].n  = (int)cl[bi].n;
        cands[nc].x0 = (int)cl[bi].x0;
        cands[nc].y0 = (int)cl[bi].y0;
        cands[nc].x1 = (int)cl[bi].x1;
        cands[nc].y1 = (int)cl[bi].y1;
        nc++;
    }

    led_roi_valid = 0;
    if (nc < LED_N) {
        for (j = 0; j < nc; j++) res->led[j] = cands[j];
        res->n_leds = nc;
        return;
    }

    /* Evaluar cuartetas ordenadas en ciclo horario (0=TL, 1=TR, 2=BR, 3=BL) */
    for (a = 0; a < nc - 3; a++) {
        for (b = a + 1; b < nc - 2; b++) {
            for (c = b + 1; c < nc - 1; c++) {
                for (d = c + 1; d < nc; d++) {
                    int sc, minx, miny, maxx, maxy;
                    q[0] = cands[a];
                    q[1] = cands[b];
                    q[2] = cands[c];
                    q[3] = cands[d];
                    led_sort_cyclic(q);
                    sc = led_score_quad(q, &geom, &minx, &miny, &maxx, &maxy);
                    if (sc >= 0 && (best_score < 0 || sc < best_score)) {
                        best_score = sc;
                        best_minx  = minx; best_miny = miny;
                        best_maxx  = maxx; best_maxy = maxy;
                        for (j = 0; j < LED_N; j++) best_q[j] = q[j];
                    }
                }
            }
        }
    }

    if (best_score < 0) {
        for (j = 0; j < LED_N; j++) res->led[j] = cands[j];
        res->n_leds = LED_N;
        return;
    }

    sw = best_maxx - best_minx;
    sh = best_maxy - best_miny;
    for (j = 0; j < LED_N; j++) {
        res->led[j] = best_q[j];
        sx += best_q[j].x;
        sy += best_q[j].y;
    }

    res->n_leds   = LED_N;
    res->found    = 1;
    res->frame_x0 = best_minx;
    res->frame_y0 = best_miny;
    res->frame_x1 = best_maxx;
    res->frame_y1 = best_maxy;
    res->img_cx   = sx / LED_N;
    res->img_cy   = sy / LED_N;
    res->cx       = res->img_cx - (disp_w / 2);
    res->cy       = res->img_cy - (disp_h / 2);
    if (led_invert_x) res->cx = -res->cx;
    if (led_invert_y) res->cy = -res->cy;

    if (led_wh_edges) {
        /* Orden canonico: arista sup = 0->1, der = 1->2, inf = 2->3, izq = 3->0.
         * w = media de sup e inf, h = media de izq y der: con el dron alabeado
         * la caja alineada crece (25 deg: 200x150 -> 245x221) y el ESP32
         * creeria que la puerta esta mas cerca; las aristas no cambian. */
        float e[LED_N], hor02 = 0.0f, ver02 = 0.0f, a02, a13;
        for (j = 0; j < LED_N; j++) {
            int nj = (j + 1) & 3;
            float dx = (float)(best_q[nj].x - best_q[j].x);
            float dy = (float)(best_q[nj].y - best_q[j].y);
            e[j] = sqrtf(dx * dx + dy * dy);
            if ((j & 1) == 0) {
                hor02 += (dx < 0.0f) ? -dx : dx;
                ver02 += (dy < 0.0f) ? -dy : dy;
            }
        }
        a02 = (e[0] + e[2]) * 0.5f;
        a13 = (e[1] + e[3]) * 0.5f;
        /* w = pareja de aristas mas horizontal (valido hasta 45 deg de alabeo) */
        if (hor02 >= ver02) { res->w = (int)(a02 + 0.5f); res->h = (int)(a13 + 0.5f); }
        else                { res->w = (int)(a13 + 0.5f); res->h = (int)(a02 + 0.5f); }
    } else {
        res->w = sw;
        res->h = sh;
    }
    res->cmd = led_command(res->cx, res->cy, led_deadband);

    m = led_roi_margin + ((sw > sh ? sw : sh) >> 1) + max_box / 2;
    led_roi_nx0 = best_minx - m; if (led_roi_nx0 < 0)      led_roi_nx0 = 0;
    led_roi_ny0 = best_miny - m; if (led_roi_ny0 < 0)      led_roi_ny0 = 0;
    led_roi_nx1 = best_maxx + m; if (led_roi_nx1 > disp_w) led_roi_nx1 = disp_w;
    led_roi_ny1 = best_maxy + m; if (led_roi_ny1 > disp_h) led_roi_ny1 = disp_h;
    led_roi_valid = 1;
}