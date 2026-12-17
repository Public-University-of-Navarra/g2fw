#pragma diag_suppress 1
/**
 * \file  vpif_lcd_loopback_LEDS.c
 * \brief Control de hardware DSP (TMS320C6748 LCDK): captura VPIF (TVP5147),
 *        salida VGA (LCDC) con intercambio atomico de buffers y CacheInv fuera
 *        de VPIFIsr, UART1 + DSP_SYNC hacia ESP32 y depuracion UART2/CCS.
 *
 *        Robustez frente a cuelgues de imagen:
 *        - Arbitraje de la DDR2 (PBBPR = 0x20) para que el LCDC no se quede
 *          sin datos cuando VPIF, LCDC y CPU acceden a la vez.
 *        - Rearranque del LCDC ante subdesbordamiento/perdida de sincronismo
 *          y vigilante si la VGA deja de refrescarse.
 *        - Rearranque de la captura VPIF tras 1 s sin imagenes.
 *        - Depuracion por UART2 sin esperas (cola vaciada en tiempo libre).
 */
#include <stdio.h>
#include <stdint.h>
#include <c6x.h>

#include "psc.h"
#include "vpif.h"
#include "raster.h"
#include "interrupt.h"
#include "gpio.h"
#include "uart.h"
#include "dspcache.h"

#include "lcdkC6748.h"
#include "soc_C6748.h"
#include "hw_psc_C6748.h"
#include "hw_syscfg0_C6748.h"
#include "hw_uart.h"
#include "hw_types.h"

#include "tvp5147.h"
#include "codecif.h"

#include "led_detect.h"
#include "gate_ui.h"

/******************************************************************************
**              MACROS DE HARDWARE (VIDEO Y PLLC0)
******************************************************************************/
#define I2C_SLAVE_TVP5147_COMPOSITE         (0x5Du)
#define INT_CHANNEL_I2C                     (0x2u)

#define CAPTURE_IMAGE_WIDTH                 (720)
#if CAMERA_PAL
#define CAPTURE_IMAGE_HEIGHT                (576)
#else
#define CAPTURE_IMAGE_HEIGHT                (488)
#endif

#define DISPLAY_IMAGE_WIDTH                 (640)
#define DISPLAY_IMAGE_HEIGHT                (480)

#define OFFSET1                             ((CAPTURE_IMAGE_HEIGHT - DISPLAY_IMAGE_HEIGHT) / 2)
#define OFFSET2                             ((CAPTURE_IMAGE_WIDTH  - DISPLAY_IMAGE_WIDTH)  / 2)
#define OFFSET                              (CAPTURE_IMAGE_WIDTH * OFFSET1 + OFFSET2)

/* Registros PLLC0 para autodeteccion de MHz de CPU (OSCIN LCDK = 24 MHz) */
#define PLLC0_PLLCTL                        (SOC_PLLC_0_REGS + 0x100u)
#define PLLC0_PLLM                          (SOC_PLLC_0_REGS + 0x110u)
#define PLLC0_PREDIV                        (SOC_PLLC_0_REGS + 0x114u)
#define PLLC0_PLLDIV1                       (SOC_PLLC_0_REGS + 0x118u)
#define PLLC0_POSTDIV                       (SOC_PLLC_0_REGS + 0x128u)

#define CYCLES_NOW()                        (TSCL)

/* Controlador DDR2: PBBPR (Peripheral Bus Burst Priority). PR_OLD_COUNT = 0x20
 * (reset 0xFF) limita cuanto puede esperar la peticion mas antigua; es el
 * ajuste que usa Linux en la LCDK (da850) para evitar subdesbordamientos del LCDC. */
#define DDR2_PBBPR_REG                      (0xB0000020u)
#define DDR2_PBBPR_VALUE                    (0x20u)

/* LCDC (revision 1 de OMAP-L138/C6748), registros usados directamente */
#define LCDC_STAT_REG                       (SOC_LCDC_0_REGS + 0x08u)
#define LCDC_RASTER_CTRL_REG                (SOC_LCDC_0_REGS + 0x28u)
#define LCDC_RASTER_LCDEN                   (0x001u) /* RASTER_CTRL bit 0   */
#define LCDC_RASTER_SL_EN                   (0x020u) /* bit 5: int. sincr.  */
#define LCDC_RASTER_FUF_EN                  (0x040u) /* bit 6: int. FIFO    */
#define LCDC_STAT_SYNC_LOST                 (0x004u) /* LCD_STAT bit 2      */
#define LCDC_STAT_FIFO_UNDERFLOW            (0x020u) /* LCD_STAT bit 5      */

/* Vigilantes (en frames de camara, 30 = 1 s) */
#define VGA_WATCHDOG_FRAMES                 (15u)    /* VGA sin refrescar 0,5 s */

#ifndef UART_THR
#define UART_THR                            (0x0u)
#endif
#ifndef UART_LSR_THRE
#define UART_LSR_THRE                       (0x20u)
#endif

/******************************************************************************
**              PROTOTIPOS INTERNOS
******************************************************************************/
#if LED_VGA_ENABLE
extern void cbcr422sp_to_rgb565_c(const unsigned char * restrict, unsigned int,
        unsigned int, const short *, const unsigned char * restrict,
        unsigned int, unsigned short * restrict, unsigned int, unsigned);
static void SetUpLCD(void);
static void LCDIsr(void);
static void LcdRestart(void);
static void ConvertToRgb(unsigned short *rgb);
#endif

static uint32_t DetectCpuHz(void);
static void SetupIntc(void);
static void SetUpVPIFRx(void);
static void VPIFIsr(void);
static void VpifRestart(void);
static void SetUpSyncAndUart(void);
#if LED_UART_ENABLE
static void UartSendFrame(const char *buf, int len);
#endif
static void FrameProcess(void);
#if LED_DEBUG_OUT
static void DebugOut(const char *frame, int len);
static void DebugText(const char *txt);
#endif
#if LED_DEBUG_OUT == 2
static void DebugPump(void);
#endif

/******************************************************************************
**              BUFFERS DMA ALINEADOS A LINEA DE CACHE (128 B) Y ESTADO
******************************************************************************/
static uint32_t              g_cpu_hz = DSP_CPU_HZ_DEFAULT;
static unsigned int          buffcount = 0u, buffcount2 = 0u;
static volatile unsigned int captured = 0u, processed = 1u;
static volatile uint32_t     vpif_isr_frames = 0u;

#pragma DATA_ALIGN(buff_luma1,   128)
#pragma DATA_ALIGN(buff_luma2,   128)
#pragma DATA_ALIGN(buff_chroma1, 128)
#pragma DATA_ALIGN(buff_chroma2, 128)
static unsigned char  buff_luma1[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
static unsigned char  buff_luma2[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
static unsigned char  buff_chroma1[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
static unsigned char  buff_chroma2[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
static unsigned char  *buff_luma[2], *buff_chroma[2];
static unsigned char  *volatile videoTopY, *volatile videoTopC;

#if LED_VGA_ENABLE
static unsigned int          pingpong = 1u;
static volatile unsigned int display_buff_1 = 0u;
static volatile unsigned int changed = 0u, updated = 3u;
static unsigned short        *videoTopRgb1, *videoTopRgb2;

/* 1 = rearrancar el LCDC si se vacia su FIFO o pierde el sincronismo
 * (como el driver da8xx-fb de Linux); 0 = solo contar (diagnostico) */
volatile int                 lcd_auto_recover = 1;
static volatile uint32_t     lcd_err_count = 0u;

#pragma DATA_ALIGN(Rgb_buffer1, 128)
#pragma DATA_ALIGN(Rgb_buffer2, 128)
static unsigned short Rgb_buffer1[DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 16];
static unsigned short Rgb_buffer2[DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 16];
static const short    ccCoeff[5] = {0x2000, 0x2BDD, -0x0AC5, -0x1658, 0x3770};
#endif

#if LED_DEBUG_OUT == 2
/* Cola de depuracion (potencia de 2). A 115200 baudios caben ~11 KB/s y el
 * texto ocupa ~0,3 KB/s, asi que solo se pierde algo si se abusa del printf. */
#define DBG_RING_SIZE                       (2048u)
static char                  dbg_ring[DBG_RING_SIZE];
static unsigned int          dbg_head = 0u, dbg_tail = 0u;
#endif

/******************************************************************************
**              AUTODETECCION DE FRECUENCIA CPU EN PLLC0
******************************************************************************/
static uint32_t DetectCpuHz(void)
{
    uint32_t pllctl  = HWREG(PLLC0_PLLCTL);
    uint32_t prediv  = HWREG(PLLC0_PREDIV);
    uint32_t pllm    = HWREG(PLLC0_PLLM);
    uint32_t postdiv = HWREG(PLLC0_POSTDIV);
    uint32_t plldiv1 = HWREG(PLLC0_PLLDIV1);
    uint32_t d_pre   = (prediv  & 0x8000u) ? ((prediv  & 0x1Fu) + 1u) : 1u;
    uint32_t mult    = (pllm & 0x1Fu) + 1u;
    uint32_t d_post  = (postdiv & 0x8000u) ? ((postdiv & 0x1Fu) + 1u) : 1u;
    uint32_t d_sys1  = (plldiv1 & 0x8000u) ? ((plldiv1 & 0x1Fu) + 1u) : 1u;
    uint32_t hz;

    if ((pllctl & 0x1u) == 0u) return 24000000u; /* Modo bypass OSCIN 24 MHz */

    hz = (24000000u / d_pre) * mult / d_post / d_sys1;
    if (hz < 24000000u || hz > 600000000u) return DSP_CPU_HZ_DEFAULT;
    return hz;
}

/******************************************************************************
**              MAIN
******************************************************************************/
int main(void)
{
#if LED_VGA_ENABLE
    unsigned int i;
#endif

    /* 1. Maxima prioridad DMA para VPIF y LCDC, y arbitraje de la DDR2 para
     *    que ninguna peticion espere demasiado (evita que el LCDC se quede sin
     *    datos: imagen desplazada, partida o congelada) */
    HWREG(SOC_SYSCFG_0_REGS + SYSCFG0_MSTPRI1) &= 0x00FFFFFFu;
    HWREG(SOC_SYSCFG_0_REGS + SYSCFG0_MSTPRI2) &= 0x0FFFFFFFu;
    HWREG(DDR2_PBBPR_REG) = DDR2_PBBPR_VALUE;

    /* 2. Cache L1 (32 KB inst + 32 KB datos) sobre DDR2 (0xC0000000..0xCFFFFFFF) */
    CacheEnableMAR((unsigned int)0xC0000000u, (unsigned int)0x10000000u);
    CacheEnable(L1PCFG_L1PMODE_32K | L1DCFG_L1DMODE_32K);
    TSCL = 0;
    g_cpu_hz = DetectCpuHz();

    /* 3. Inicializacion de punteros ping-pong y cabeceras de paleta RGB565 */
    buff_luma[0]   = buff_luma1;
    buff_luma[1]   = buff_luma2;
    buff_chroma[0] = buff_chroma1;
    buff_chroma[1] = buff_chroma2;

    CacheInv((unsigned int)buff_luma1,   sizeof(buff_luma1));
    CacheInv((unsigned int)buff_luma2,   sizeof(buff_luma2));
    CacheInv((unsigned int)buff_chroma1, sizeof(buff_chroma1));
    CacheInv((unsigned int)buff_chroma2, sizeof(buff_chroma2));

#if LED_VGA_ENABLE
    Rgb_buffer1[0] = 0x4000u;
    for (i = 1u; i < 16u; i++) Rgb_buffer1[i] = 0x0000u;
    videoTopRgb1 = Rgb_buffer1 + 16;

    Rgb_buffer2[0] = 0x4000u;
    for (i = 1u; i < 16u; i++) Rgb_buffer2[i] = 0x0000u;
    videoTopRgb2 = Rgb_buffer2 + 16;
    CacheWBInv((unsigned int)Rgb_buffer1, sizeof(Rgb_buffer1));
    CacheWBInv((unsigned int)Rgb_buffer2, sizeof(Rgb_buffer2));
#endif

    /* 4. Encendido de perifericos y enlaces serie */
    PSCModuleControl(SOC_PSC_1_REGS, HW_PSC_VPIF, PSC_POWERDOMAIN_ALWAYS_ON,
                     PSC_MDCTL_NEXT_ENABLE);
    SetUpSyncAndUart();

#if LED_DEBUG_OUT
    {
        char msg[200];
        sprintf(msg, "\r\n[DSP] fm-dsp-v2 hibrido arrancada. CPU %lu MHz. UART1->ESP32 a %lu baudios, "
#if GATE_BINARY
                "trama $GATE binaria de 14 bytes."
#else
                "trama $GATE ASCII de 36 bytes."
#endif
                " Esperando imagenes de la camara...\r\n",
                (unsigned long)(g_cpu_hz / 1000000u), (unsigned long)LED_UART_BAUD);
        DebugText(msg);
    }
#endif

    /* 5. Interrupciones, decodificador analogico TVP5147, VPIF y LCDC */
    SetupIntc();

    I2CPinMuxSetup(0);
    I2CCodecIfInit(SOC_I2C_0_REGS, INT_CHANNEL_I2C, I2C_SLAVE_TVP5147_COMPOSITE);
    TVP5147CompositeInit(SOC_I2C_0_REGS);

    VPIFPinMuxSetup();
#if LED_VGA_ENABLE
    SetUpLCD();
    /* Interrupciones de error del LCDC (FIFO vacia y perdida de sincronismo):
     * LCDIsr las limpia y rearranca el raster */
    HWREG(LCDC_RASTER_CTRL_REG) |= (LCDC_RASTER_FUF_EN | LCDC_RASTER_SL_EN);
#endif

    SetUpVPIFRx();
    VPIFDMARequestSizeConfig(SOC_VPIF_0_REGS, VPIF_REQSIZE_ONE_TWENTY_EIGHT);
    VPIFEmulationControlSet(SOC_VPIF_0_REGS, VPIF_HALT);

    VPIFCaptureFBConfig(SOC_VPIF_0_REGS, VPIF_CHANNEL_0, VPIF_TOP_FIELD,
                        VPIF_LUMA, (unsigned int)buff_luma[0], CAPTURE_IMAGE_WIDTH * 2);
    VPIFCaptureFBConfig(SOC_VPIF_0_REGS, VPIF_CHANNEL_0, VPIF_TOP_FIELD,
                        VPIF_CHROMA, (unsigned int)buff_chroma[0], CAPTURE_IMAGE_WIDTH * 2);
    VPIFCaptureFBConfig(SOC_VPIF_0_REGS, VPIF_CHANNEL_0, VPIF_BOTTOM_FIELD,
                        VPIF_LUMA, (unsigned int)(buff_luma[0] + CAPTURE_IMAGE_WIDTH), CAPTURE_IMAGE_WIDTH * 2);
    VPIFCaptureFBConfig(SOC_VPIF_0_REGS, VPIF_CHANNEL_0, VPIF_BOTTOM_FIELD,
                        VPIF_CHROMA, (unsigned int)(buff_chroma[0] + CAPTURE_IMAGE_WIDTH), CAPTURE_IMAGE_WIDTH * 2);

#if LED_VGA_ENABLE
    RasterDMAFBConfig(SOC_LCDC_0_REGS, (unsigned int)Rgb_buffer2,
                      (unsigned int)(Rgb_buffer2 + DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 15), 0);
    RasterDMAFBConfig(SOC_LCDC_0_REGS, (unsigned int)Rgb_buffer2,
                      (unsigned int)(Rgb_buffer2 + DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 15), 1);
#endif

    VPIFCaptureChanenEnable(SOC_VPIF_0_REGS, VPIF_CHANNEL_0);
    VPIFInterruptEnable(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH0);
    VPIFInterruptEnableSet(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH0);

#if LED_VGA_ENABLE
    RasterEndOfFrameIntEnable(SOC_LCDC_0_REGS);
    RasterEnable(SOC_LCDC_0_REGS);
#endif

    buffcount++;
    buffcount2 = buffcount - 1u;

    /* 6. Lazo principal de tiempo real */
    while (1)
    {
        uint32_t t_wait = CYCLES_NOW();
        while (!captured)
        {
#if LED_DEBUG_OUT == 2
            DebugPump();    /* Tiempo libre: vaciar la cola de depuracion */
#endif
            if ((uint32_t)(CYCLES_NOW() - t_wait) > g_cpu_hz)
            {
                /* 1 s sin imagenes: rearrancar la captura (tambien en vuelo,
                 * donde antes el programa se quedaba esperando para siempre) */
                VpifRestart();
#if LED_DEBUG_OUT
                DebugText("[DSP] Sin imagenes de la camara (VPIF) durante 1 s: "
                          "rearrancando captura. Revisar alimentacion de la camara, "
                          "RCA en J9 y NTSC/PAL (CAMERA_PAL). Sin imagen no se "
                          "envia $GATE.\r\n");
#endif
                t_wait = CYCLES_NOW();
            }
        }
        captured = 0u;
        FrameProcess();
        processed = 1u;
    }
}

/******************************************************************************
**              PROCESADO DE FOTOGRAMA
**  1) CacheInv + Detectar -> 2) UART1 + DSP_SYNC -> 3) VGA -> 4) Debug
******************************************************************************/
static void FrameProcess(void)
{
    static uint16_t gate_seq    = 0u;
    static uint32_t win_t0      = 0u;
    static uint32_t win_proc_f0 = 0u;
    static uint32_t win_cam_f0  = 0u;
    static int      win_init    = 1;
    char            gate_frame[GATE_FRAME_MAX];
    int             len;
    uint32_t        t0, t1, t2, dt, cpu_mhz;
    unsigned short  *rgb        = 0;
    int             vga_now     = 0;
    int             mask_now    = 0;

    t0 = CYCLES_NOW();
    cpu_mhz = g_cpu_hz / 1000000u;
    if (cpu_mhz == 0u) cpu_mhz = 1u;

    /* Invalidar cache del frame recien capturado fuera de VPIFIsr (no bloquea LCDIsr) */
    CacheInv((unsigned int)videoTopY, CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT);
    CacheInv((unsigned int)videoTopC, CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT);

    if (win_init) {
        win_t0      = t0;
        win_proc_f0 = led_res.frame;
        win_cam_f0  = vpif_isr_frames;
        win_init    = 0;
    } else {
        dt = t0 - win_t0;
        if (dt >= (g_cpu_hz >> 1)) {
            uint32_t ms     = dt / (g_cpu_hz / 1000u);
            uint32_t d_proc = led_res.frame - win_proc_f0;
            uint32_t d_cam  = vpif_isr_frames - win_cam_f0;
            if (ms > 0u) {
                led_res.fps_x10     = (d_proc * 10000u) / ms;
                led_res.cam_fps_x10 = (d_cam  * 10000u) / ms;
            }
            win_t0      = t0;
            win_proc_f0 = led_res.frame;
            win_cam_f0  = vpif_isr_frames;
        }
    }

#if LED_VGA_ENABLE
    {
        static uint32_t vga_stuck = 0u;
        int every = led_vga_every;

        /* Vigilante: si tras un cambio de buffer el LCDC no confirma los dos
         * fines de frame (updated != 3) en 0,5 s, la VGA se quedaria congelada
         * para siempre. Se rearranca el LCDC y se sigue. */
        if (updated != 3u) {
            if (++vga_stuck >= VGA_WATCHDOG_FRAMES) {
                LcdRestart();
                led_res.vga_resets++;
                vga_stuck = 0u;
            }
        } else {
            vga_stuck = 0u;
        }
        led_res.lcd_errors = lcd_err_count;

        if (every > 0 && updated == 3u && (led_res.frame % (uint32_t)every) == 0u) {
            vga_now  = 1;
            rgb      = pingpong ? videoTopRgb1 : videoTopRgb2;
            mask_now = (led_show_mask != 0);
            if (mask_now) ConvertToRgb(rgb);
        }
    }
#endif

    /* 1. Deteccion en YCbCr */
    led_res.frame++;
    led_detect(videoTopY, videoTopC, CAPTURE_IMAGE_WIDTH, OFFSET2, OFFSET1,
               DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_HEIGHT,
               mask_now ? rgb : 0, &led_res);

    /* 2. Construir trama $GATE y enviar por UART1 + bajar DSP_SYNC (T2) */
    len = gate_build_frame(&led_res, gate_seq++, gate_frame);

#if LED_UART_ENABLE
    UartSendFrame(gate_frame, len);
    GPIOPinWrite(SOC_GPIO_0_REGS, DSP_SYNC_GPIO_PIN, GPIO_PIN_LOW);
#else
    (void)len;
#endif

    t1 = CYCLES_NOW();
    led_res.t_detect_us = (t1 - t0) / cpu_mhz;

#if LED_VGA_ENABLE
    /* 3. VGA + OSD (fuera del camino critico hacia ESP32) */
    if (vga_now) {
        unsigned short *fb_base = rgb - 16;

        if (!mask_now) ConvertToRgb(rgb);
        vga_draw_overlay(rgb, DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_HEIGHT, &led_res);

        /* Proteger cabecera de paleta 16bpp y volcar cache antes de cambiar buffer */
        fb_base[0] = 0x4000u;
        CacheWBInv((unsigned int)fb_base, sizeof(Rgb_buffer1));

        /* Cambio atomico de puntero frente a LCDIsr */
        IntDisable(C674X_MASK_INT6);
        display_buff_1 = pingpong;
        updated        = 0u;
        changed        = 1u;
        IntEnable(C674X_MASK_INT6);

        pingpong = !pingpong;
    }
#else
    (void)rgb; (void)mask_now; (void)vga_now;
#endif

    t2 = CYCLES_NOW();
    led_res.t_total_us = (t2 - t0) / cpu_mhz;

#if LED_DEBUG_OUT
    /* 4. Depuracion cada led_print_every frames.
     *    UART2 (modo 2): solo se formatea y se encola (~0,1 ms); se envia
     *    mientras se espera la siguiente imagen, asi que vale en cualquier
     *    frame, tambien con led_vga_every = 1.
     *    CCS (modo 1): printf para la DSP, solo en frames sin VGA. */
    {
        int print_every = led_print_every;
#if LED_DEBUG_OUT == 2
        if (print_every > 0 && (led_res.frame % (uint32_t)print_every) == 0u) {
#else
        if (!vga_now && print_every > 0 &&
            (led_res.frame % (uint32_t)print_every) == 0u) {
#endif
            DebugOut(gate_frame, len);
        }
    }
#endif
#if LED_DEBUG_OUT == 2
    DebugPump();
#endif
}

/******************************************************************************
**              AUXILIARES DE DEPURACION, CONVERSION Y PERIFERICOS
******************************************************************************/
#if LED_DEBUG_OUT
static void DebugText(const char *txt)
{
#if LED_DEBUG_OUT == 2
    /* Encolar sin esperar; si la cola esta llena se descarta y se cuenta */
    while (*txt) {
        unsigned int next = (dbg_head + 1u) & (DBG_RING_SIZE - 1u);
        if (next == dbg_tail) {
            led_res.dbg_lost++;
        } else {
            dbg_ring[dbg_head] = *txt;
            dbg_head = next;
        }
        txt++;
    }
#else
    printf("%s", txt);
#endif
}

static void DebugOut(const char *frame, int len)
{
    static char dbg[GATE_DEBUG_MAX];
    gate_debug_format(dbg, frame, len, &led_res);
    DebugText(dbg);
}
#endif

#if LED_DEBUG_OUT == 2
/* Mete en la FIFO de UART2 (16 bytes) lo que quepa, sin esperar nunca.
 * Con FIFO activada, THRE = 1 significa FIFO de transmision vacia. */
static void DebugPump(void)
{
    if (dbg_tail != dbg_head &&
        (HWREG(SOC_UART_2_REGS + UART_LSR) & UART_LSR_THRE) != 0u) {
        int k;
        for (k = 0; k < 16 && dbg_tail != dbg_head; k++) {
            HWREG(SOC_UART_2_REGS + UART_THR) = (unsigned int)(unsigned char)dbg_ring[dbg_tail];
            dbg_tail = (dbg_tail + 1u) & (DBG_RING_SIZE - 1u);
        }
    }
}
#endif

#if LED_VGA_ENABLE
static void ConvertToRgb(unsigned short *rgb)
{
    cbcr422sp_to_rgb565_c(
            (const unsigned char *)(videoTopC + OFFSET),
            DISPLAY_IMAGE_HEIGHT, CAPTURE_IMAGE_WIDTH, ccCoeff,
            (const unsigned char *)(videoTopY + OFFSET),
            CAPTURE_IMAGE_WIDTH, rgb, DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_WIDTH);
}
#endif

static void SetUpSyncAndUart(void)
{
#if LED_UART_ENABLE
    unsigned int overSamp;
#endif

    PSCModuleControl(SOC_PSC_1_REGS, HW_PSC_GPIO, PSC_POWERDOMAIN_ALWAYS_ON,
                     PSC_MDCTL_NEXT_ENABLE);
    HWREG(SOC_SYSCFG_0_REGS + SYSCFG0_PINMUX(18)) =
        (HWREG(SOC_SYSCFG_0_REGS + SYSCFG0_PINMUX(18)) & 0xFFFF0FFFu) | 0x00008000u;

    GPIODirModeSet(SOC_GPIO_0_REGS, DSP_SYNC_GPIO_PIN, GPIO_DIR_OUTPUT);
    GPIOPinWrite(SOC_GPIO_0_REGS, DSP_SYNC_GPIO_PIN, GPIO_PIN_LOW);

#if LED_UART_ENABLE
    PSCModuleControl(SOC_PSC_1_REGS, HW_PSC_UART1, PSC_POWERDOMAIN_ALWAYS_ON,
                     PSC_MDCTL_NEXT_ENABLE);
    UARTPinMuxSetup(1, FALSE);

    overSamp = (LED_UART_BAUD >= 460800u) ? UART_OVER_SAMP_RATE_13 : UART_OVER_SAMP_RATE_16;
    UARTConfigSetExpClk(SOC_UART_1_REGS, SOC_UART_1_MODULE_FREQ, LED_UART_BAUD,
                        UART_WORDL_8BITS, overSamp);
    UARTFIFOEnable(SOC_UART_1_REGS);
    UARTEnable(SOC_UART_1_REGS);
#endif

#if LED_DEBUG_OUT == 2
    PSCModuleControl(SOC_PSC_1_REGS, HW_PSC_UART2, PSC_POWERDOMAIN_ALWAYS_ON,
                     PSC_MDCTL_NEXT_ENABLE);
    UARTPinMuxSetup(2, FALSE);
    UARTConfigSetExpClk(SOC_UART_2_REGS, SOC_UART_2_MODULE_FREQ, LED_DEBUG_UART_BAUD,
                        UART_WORDL_8BITS, UART_OVER_SAMP_RATE_16);
    UARTFIFOEnable(SOC_UART_2_REGS);
    UARTEnable(SOC_UART_2_REGS);
#endif
}

#if LED_UART_ENABLE
static void UartSendFrame(const char *buf, int len)
{
    int k;
    volatile uint32_t guard = 200000u;

    for (k = 0; k < len; k++) {
        UARTCharPut(SOC_UART_1_REGS, (uint8_t)buf[k]);
    }
    while (((HWREG(SOC_UART_1_REGS + UART_LSR) & UART_LSR_TEMT) == 0u) && (--guard > 0u));
}
#endif

static void SetUpVPIFRx(void)
{
    VPIFInterruptDisable(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH1);
    VPIFInterruptDisable(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH0);
    VPIFCaptureChanenDisable(SOC_VPIF_0_REGS, VPIF_CHANNEL_1);
    VPIFCaptureChanenDisable(SOC_VPIF_0_REGS, VPIF_CHANNEL_0);

    VPIFCaptureIntframeConfig(SOC_VPIF_0_REGS, VPIF_CHANNEL_0, VPIF_FRAME_INTERRUPT_BOTTOM);
    VPIFCaptureYcmuxModeSelect(SOC_VPIF_0_REGS, VPIF_CHANNEL_0, VPIF_YC_MUXED);

#if CAMERA_PAL
    VPIFCaptureModeConfig(SOC_VPIF_0_REGS, VPIF_576I, VPIF_CHANNEL_0, 0, (struct vbufParam *)0);
#else
    VPIFCaptureModeConfig(SOC_VPIF_0_REGS, VPIF_480I, VPIF_CHANNEL_0, 0, (struct vbufParam *)0);
#endif
}

/* Rearranque de la captura tras 1 s sin interrupciones de VPIF (camara
 * desenchufada, caida de tension o perdida de sincronismo del TVP5147).
 * Si la camara sigue sin senal no pasa nada: se reintenta cada segundo. */
static void VpifRestart(void)
{
    IntDisable(C674X_MASK_INT5);
    VPIFCaptureChanenDisable(SOC_VPIF_0_REGS, VPIF_CHANNEL_0);
    VPIFInterruptStatusClear(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH0);
    IntEventClear(SYS_INT_VPIF_INT);
    processed = 1u;
    VPIFCaptureChanenEnable(SOC_VPIF_0_REGS, VPIF_CHANNEL_0);
    IntEnable(C674X_MASK_INT5);
    led_res.vpif_restarts++;
}

#if LED_VGA_ENABLE
static void SetUpLCD(void)
{
    PSCModuleControl(SOC_PSC_1_REGS, HW_PSC_LCDC, PSC_POWERDOMAIN_ALWAYS_ON,
                     PSC_MDCTL_NEXT_ENABLE);
    LCDPinMuxSetup();
    RasterDisable(SOC_LCDC_0_REGS);
    RasterClkConfig(SOC_LCDC_0_REGS, 25000000, 150000000);
    RasterDMAConfig(SOC_LCDC_0_REGS, RASTER_DOUBLE_FRAME_BUFFER,
                    RASTER_BURST_SIZE_16, RASTER_FIFO_THRESHOLD_8,
                    RASTER_BIG_ENDIAN_DISABLE);
    RasterModeConfig(SOC_LCDC_0_REGS, RASTER_DISPLAY_MODE_TFT,
                     RASTER_PALETTE_DATA, RASTER_COLOR, RASTER_RIGHT_ALIGNED);
    RasterLSBDataOrderSelect(SOC_LCDC_0_REGS);
    RasterNibbleModeDisable(SOC_LCDC_0_REGS);
    RasterTiming2Configure(SOC_LCDC_0_REGS, RASTER_FRAME_CLOCK_LOW |
                                            RASTER_LINE_CLOCK_LOW  |
                                            RASTER_PIXEL_CLOCK_LOW |
                                            RASTER_SYNC_EDGE_RISING|
                                            RASTER_SYNC_CTRL_ACTIVE|
                                            RASTER_AC_BIAS_HIGH, 0, 255);
    RasterHparamConfig(SOC_LCDC_0_REGS, DISPLAY_IMAGE_WIDTH, 64, 48, 48);
    RasterVparamConfig(SOC_LCDC_0_REGS, DISPLAY_IMAGE_HEIGHT, 2, 11, 31);
    RasterFIFODMADelayConfig(SOC_LCDC_0_REGS, 2);
}
#endif

static void SetupIntc(void)
{
    IntDSPINTCInit();

    IntRegister(C674X_MASK_INT5, VPIFIsr);
    IntEventMap(C674X_MASK_INT5, SYS_INT_VPIF_INT);
    IntEnable(C674X_MASK_INT5);

#if LED_VGA_ENABLE
    IntRegister(C674X_MASK_INT6, LCDIsr);
    IntEventMap(C674X_MASK_INT6, SYS_INT_LCDC_INT);
    IntEnable(C674X_MASK_INT6);
#endif

    IntGlobalEnable();
}

/******************************************************************************
**              RUTINAS DE INTERRUPCION (VPIF Y LCDC)
******************************************************************************/
static void VPIFIsr(void)
{
    IntEventClear(SYS_INT_VPIF_INT);
    vpif_isr_frames++;

    if (!processed)
    {
        led_res.dropped++;
        VPIFInterruptStatusClear(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH0);
        return;
    }

#if LED_UART_ENABLE
    GPIOPinWrite(SOC_GPIO_0_REGS, DSP_SYNC_GPIO_PIN, GPIO_PIN_HIGH);
#endif

    processed = 0u;
    buffcount++;
    buffcount2 = buffcount - 1u;
    if (buffcount == 2u) buffcount = 0u;

    VPIFCaptureFBConfig(SOC_VPIF_0_REGS, VPIF_CHANNEL_0, VPIF_TOP_FIELD,
                        VPIF_LUMA, (unsigned int)buff_luma[buffcount], CAPTURE_IMAGE_WIDTH * 2);
    VPIFCaptureFBConfig(SOC_VPIF_0_REGS, VPIF_CHANNEL_0, VPIF_TOP_FIELD,
                        VPIF_CHROMA, (unsigned int)buff_chroma[buffcount], CAPTURE_IMAGE_WIDTH * 2);
    VPIFCaptureFBConfig(SOC_VPIF_0_REGS, VPIF_CHANNEL_0, VPIF_BOTTOM_FIELD,
                        VPIF_LUMA, (unsigned int)(buff_luma[buffcount] + CAPTURE_IMAGE_WIDTH), CAPTURE_IMAGE_WIDTH * 2);
    VPIFCaptureFBConfig(SOC_VPIF_0_REGS, VPIF_CHANNEL_0, VPIF_BOTTOM_FIELD,
                        VPIF_CHROMA, (unsigned int)(buff_chroma[buffcount] + CAPTURE_IMAGE_WIDTH), CAPTURE_IMAGE_WIDTH * 2);

    videoTopC = buff_chroma[buffcount2];
    videoTopY = buff_luma[buffcount2];
    captured  = 1u;

    VPIFInterruptStatusClear(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH0);
}

#if LED_VGA_ENABLE
/* Rearranque completo del LCDC: ambos descriptores DMA al buffer que se esta
 * mostrando y estado del doble buffer limpio (updated = 3, changed = 0). */
static void LcdRestart(void)
{
    unsigned short *buf = display_buff_1 ? Rgb_buffer1 : Rgb_buffer2;

    IntDisable(C674X_MASK_INT6);
    HWREG(LCDC_RASTER_CTRL_REG) &= ~LCDC_RASTER_LCDEN;
    HWREG(LCDC_STAT_REG) = HWREG(LCDC_STAT_REG);          /* Limpiar (W1C) */
    RasterDMAFBConfig(SOC_LCDC_0_REGS, (unsigned int)buf,
                      (unsigned int)(buf + DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 15), 0);
    RasterDMAFBConfig(SOC_LCDC_0_REGS, (unsigned int)buf,
                      (unsigned int)(buf + DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 15), 1);
    updated = 3u;
    changed = 0u;
    HWREG(LCDC_RASTER_CTRL_REG) |= LCDC_RASTER_LCDEN;
    IntEventClear(SYS_INT_LCDC_INT);
    IntEnable(C674X_MASK_INT6);
}

static void LCDIsr(void)
{
    unsigned int status, raw;
    IntEventClear(SYS_INT_LCDC_INT);

    /* Errores: la FIFO del LCDC se vacio (la DDR2 no entrego a tiempo) o se
     * perdio el sincronismo. Sin rearranque la imagen queda desplazada o
     * partida. Mismo tratamiento que el driver da8xx-fb de Linux. */
    raw = HWREG(LCDC_STAT_REG);
    if (raw & (LCDC_STAT_FIFO_UNDERFLOW | LCDC_STAT_SYNC_LOST)) {
        lcd_err_count++;
        if (lcd_auto_recover) {
            HWREG(LCDC_RASTER_CTRL_REG) &= ~LCDC_RASTER_LCDEN;
            HWREG(LCDC_STAT_REG) = raw;
            HWREG(LCDC_RASTER_CTRL_REG) |= LCDC_RASTER_LCDEN;
            return;
        }
        HWREG(LCDC_STAT_REG) = raw & (LCDC_STAT_FIFO_UNDERFLOW | LCDC_STAT_SYNC_LOST);
    }

    status = RasterIntStatus(SOC_LCDC_0_REGS,
            RASTER_END_OF_FRAME0_INT_STAT | RASTER_END_OF_FRAME1_INT_STAT);
    status = RasterClearGetIntStatus(SOC_LCDC_0_REGS, status);

    if (display_buff_1)
    {
        if (status & RASTER_END_OF_FRAME0_INT_STAT)
        {
            RasterDMAFBConfig(SOC_LCDC_0_REGS, (unsigned int)Rgb_buffer1,
                              (unsigned int)(Rgb_buffer1 + DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 15), 0);
            if (changed) updated |= 0x1u;
        }
        if (status & RASTER_END_OF_FRAME1_INT_STAT)
        {
            RasterDMAFBConfig(SOC_LCDC_0_REGS, (unsigned int)Rgb_buffer1,
                              (unsigned int)(Rgb_buffer1 + DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 15), 1);
            if (changed) updated |= 0x2u;
        }
    }
    else
    {
        if (status & RASTER_END_OF_FRAME0_INT_STAT)
        {
            RasterDMAFBConfig(SOC_LCDC_0_REGS, (unsigned int)Rgb_buffer2,
                              (unsigned int)(Rgb_buffer2 + DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 15), 0);
            if (changed) updated |= 0x1u;
        }
        if (status & RASTER_END_OF_FRAME1_INT_STAT)
        {
            RasterDMAFBConfig(SOC_LCDC_0_REGS, (unsigned int)Rgb_buffer2,
                              (unsigned int)(Rgb_buffer2 + DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 15), 1);
            if (changed) updated |= 0x2u;
        }
    }

    if (changed && updated == 3u)
    {
        changed = 0u;
    }
}
#endif