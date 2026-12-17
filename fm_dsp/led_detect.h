#pragma diag_suppress 1
/**
 * \file  led_detect.h
 * \brief Configuracion global del proyecto (version hibrida G2),
 *        parametros calibrables en vivo y API del motor de deteccion
 *        de 4 LEDs rojos en YCbCr 4:2:2.
 */
#ifndef LED_DETECT_H_
#define LED_DETECT_H_

#include <stdint.h>

/******************************************************************************
**              CONFIGURACION DE COMPILACION (UNICO PUNTO DE AJUSTE)
******************************************************************************/
/* 1 = activar UART1 (J15.17/J15.19) y pulso DSP_SYNC (GP8[12] / J15.16) */
#ifndef LED_UART_ENABLE
#define LED_UART_ENABLE     1
#endif

/* Baudios UART1 hacia ESP32 (115200 o 460800) */
#ifndef LED_UART_BAUD
#define LED_UART_BAUD       (115200u)
#endif

/* Salida de depuracion:
 *   0 = desactivada (imagen definitiva de vuelo)
 *   1 = consola CCS (printf por CIO; detiene la DSP y SE CUELGA sin CCS:
 *       nunca grabar en NAND con 1)
 *   2 = UART2 -> mini-USB J3 (FT232) a 115200 8N1. Funciona sin CCS y no
 *       bloquea: el texto va a una cola que se vacia mientras se espera
 *       la siguiente imagen. Valido para NAND en pruebas de tierra. */
#ifndef LED_DEBUG_OUT
#define LED_DEBUG_OUT       2
#endif
#define LED_DEBUG_UART_BAUD (115200u)

/* 1 = salida VGA con OSD y cajas; 0 = sin VGA (modo vuelo) */
#ifndef LED_VGA_ENABLE
#define LED_VGA_ENABLE      1
#endif

/* 0 = camara NTSC (480i, 720x488); 1 = camara PAL (576i, 720x576) */
#ifndef CAMERA_PAL
#define CAMERA_PAL          0
#endif

/* 1 = trama binaria fija de 14 bytes (A5 5A ... XOR)
 * 0 = trama ASCII fija de 36 bytes ($GATE,...*CS\r\n) */
#ifndef GATE_BINARY
#define GATE_BINARY         1
#endif

/* Frecuencia de respaldo si PLLC0 devuelve un valor fuera de rango */
#ifndef DSP_CPU_HZ_DEFAULT
#define DSP_CPU_HZ_DEFAULT  (300000000u)
#endif

/* Pin GP8[12] en StarterWare: banco 8 * 16 + pin 12 + 1 (base-1) = 141 */
#define DSP_SYNC_GPIO_PIN   (141u)

/******************************************************************************
**              CONSTANTES Y TIPOS DE DETECCION
******************************************************************************/
#define LED_MAX_CLUSTERS    96
#define LED_N               4
#define GATE_FRAME_MAX      64

#if GATE_BINARY
#define GATE_FRAME_LEN      14
#else
#define GATE_FRAME_LEN      36
#endif

#define CMD_ARRIBA          'U'
#define CMD_ABAJO           'D'
#define CMD_IZQUIERDA       'L'
#define CMD_DERECHA         'R'
#define CMD_CENTRADO        'C'
#define CMD_NADA            'N'

typedef struct {
    int x, y;
    int n;
    int x0, y0, x1, y1;     /* Esquinas reales detectadas del LED (px)      */
} led_t;

typedef struct {
    uint32_t frame;          /* Contador total de frames procesados          */
    int      n_red;          /* Pixeles que pasan el filtro de color         */
    int      n_blobs;        /* Manchas validas tras filtro geometrico       */
    int      found;          /* 1 si se detecta el marco de 4 LEDs, 0 si no  */
    int      n_leds;         /* LEDs validos detectados (0..4)               */
    led_t    led[LED_N];     /* Ciclo horario: 0=sup-izq,1=sup-der,2=inf-der,3=inf-izq */
    int      frame_x0, frame_y0, frame_x1, frame_y1; /* Caja del marco 4 LEDs*/
    int      img_cx, img_cy; /* Centro en pantalla (0..639, 0..479) para VGA */
    int      cx, cy;         /* Centro respecto al centro de imagen (trama)  */
    int      w, h;           /* Ancho y alto del marco (px). Con led_wh_edges=1:
                              * media de las aristas sup/inf (w) e izq/der (h),
                              * no cambia al girar la imagen. Con 0: caja.   */
    char     cmd;            /* Diagnostico local: U, D, L, R, C, N          */

    /* Telemetria (visible en Expressions, OSD VGA y salida de depuracion) */
    int      roi_used;       /* 1 si este frame se busco solo en la ROI      */
    int      roi_x0, roi_y0, roi_x1, roi_y1;
    uint32_t t_detect_us;    /* Deteccion + trama + UART (latencia)          */
    uint32_t t_total_us;     /* Todo el frame, incluido VGA                  */
    uint32_t cam_fps_x10;    /* Refresco real de camara VPIF x10             */
    uint32_t fps_x10;        /* Frames procesados/s x10 (300 = 30.0)         */
    uint32_t dropped;        /* Frames de camara descartados por la ISR      */

    /* Sonda de color para calibrar (media 4x4 px en led_probe_x/y) */
    int      probe_y, probe_cb, probe_cr;

    /* Diagnostico de cuelgues de imagen (contadores acumulados) */
    uint32_t lcd_errors;     /* Subdesbordamientos/perdidas de sincronismo LCDC */
    uint32_t vga_resets;     /* Rearranques del LCDC por VGA congelada        */
    uint32_t vpif_restarts;  /* Rearranques de captura VPIF (1 s sin imagen)  */
    uint32_t dbg_lost;       /* Caracteres de depuracion descartados (cola llena) */
} led_result_t;

/******************************************************************************
**              VARIABLES GLOBALES (CCS -> Expressions)
******************************************************************************/
extern led_result_t led_res;

/* Umbrales de color YCbCr */
extern volatile int led_y_min;
extern volatile int led_cr_min;
extern volatile int led_cb_max;
extern volatile int led_crcb_min;
extern volatile int led_hue_ratio;

/* Geometria y agrupacion */
extern volatile int led_merge_px;
extern volatile int led_min_pix;
extern volatile int led_max_pix;
extern volatile int led_max_box;
extern volatile int led_deadband;

/* Orientacion, depuracion y optimizaciones v2 */
extern volatile int led_invert_x;
extern volatile int led_invert_y;
extern volatile int led_chroma_swap;
extern volatile int led_show_mask;
extern volatile int led_osd_enable;
extern volatile int led_print_every;
extern volatile int led_field_only;
extern volatile int led_roi_enable;
extern volatile int led_roi_margin;
extern volatile int led_vga_every;

/* Filtros de forma rectangular con perspectiva (hibrido G2) */
extern volatile int led_par_tol;
extern volatile int led_par2_tol;
extern volatile int led_diag_tol;
extern volatile int led_size_ratio;
extern volatile int led_min_side_px;

/* Medida de w/h y sonda de color para calibracion */
extern volatile int led_wh_edges;
extern volatile int led_probe_enable;
extern volatile int led_probe_x;
extern volatile int led_probe_y;

/******************************************************************************
**              API PUBLICA DE DETECCION
******************************************************************************/
void led_detect(const unsigned char * restrict Y,
                const unsigned char * restrict C,
                int stride, int x_off, int y_off,
                int disp_w, int disp_h,
                unsigned short * restrict rgb,
                led_result_t *res);

const char *led_cmd_name(char c);

#endif /* LED_DETECT_H_ */