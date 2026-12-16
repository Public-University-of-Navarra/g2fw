#pragma diag_suppress 1
/**
 * \file  vpif_lcd_loopback_LEDS.c   (v2.1, rama fm-dsp-v2)
 * \brief Captura VPIF (TVP5147) + deteccion rapida de 4 LEDs rojos +
 *        salida VGA con OSD (FPS + comando) + enlace UART1 ($GATE) y DSP_SYNC.
 *
 * v2.1 (16/12/2026): version de Mark (OSD, FPS de camara, MHz de la CPU leidos
 * del PLL) + cambios del grupo:
 *   - LED_DEBUG_OUT sustituye a LED_DEBUG_PRINT: la trama enviada, en hex y
 *     traducida, por el mini-USB de la LCDK (UART2) o por la consola de CCS.
 *   - Mensaje al arrancar y aviso cada segundo si no llegan imagenes de la
 *     camara (antes no salia nada y parecia que la trama no funcionaba).
 *   - Frecuencia de respaldo 300 MHz (la del GEL y la de AISgen para la NAND).
 */

#include <stdio.h>
#include <stdint.h>

#include "psc.h"
#include "vpif.h"
#include "raster.h"
#include "interrupt.h"
#include "gpio.h"
#include "uart.h"

#include "lcdkC6748.h"
#include "soc_C6748.h"
#include "hw_psc_C6748.h"
#include "hw_syscfg0_C6748.h"
#include "hw_uart.h"
#include "hw_types.h"

#include "adv7343.h"
#include "tvp5147.h"
#include "cdce913.h"
#include "codecif.h"
#include "i2cgpio.h"

/******************************************************************************
**              CONFIGURACION DEL PROYECTO DRON G2
******************************************************************************/
/* 1 = activar UART1 (J15.17/J15.19) y pulso DSP_SYNC (GP8[12] / J15.16) */
#ifndef LED_UART_ENABLE
#define LED_UART_ENABLE     1
#endif

/* Baudios UART1 hacia ESP32: 115200, el mismo valor en el ESP32 (g2fw). */
#ifndef LED_UART_BAUD
#define LED_UART_BAUD       (115200u)
#endif

/* Salida de depuracion (LABORATORIO): la trama $GATE enviada al ESP32 (hex +
 * traduccion), 1 de cada led_print_every frames, en frames sin refresco VGA.
 *   0 = nada. OBLIGATORIO 0 si se graba en la NAND y no va a haber CCS
 *       conectado con LED_DEBUG_OUT 1 (el printf de CCS se cuelga sin depurador).
 *   1 = consola de CCS (printf por CIO). OJO: cada printf PARA la DSP unos ms.
 *   2 = UART2 -> conversor USB-serie FT232 de la LCDK (mini-USB J3). Monitor
 *       serie a 115200 8N1 (PuTTY, Hercules, Arduino IDE...). Funciona sin CCS.
 * Si con 2 no aparece nada en el monitor serie, probar con 1.              */
#ifndef LED_DEBUG_OUT
#define LED_DEBUG_OUT       2
#endif
#define LED_DEBUG_UART_BAUD (115200u)

/* 1 = salida VGA con OSD y cruces; 0 = sin VGA (solo deteccion + UART1) */
#ifndef LED_VGA_ENABLE
#define LED_VGA_ENABLE      1
#endif

/* 0 = camara NTSC (480i), 1 = camara PAL (576i) */
#ifndef CAMERA_PAL
#define CAMERA_PAL          0
#endif

/* Frecuencia de respaldo si la lectura del PLLC0 da un valor raro. Nuestro GEL
 * (Core_300MHz_mDDR_150MHz) y la configuracion AISgen de la LCDK para la NAND
 * ponen la CPU a 300 MHz.                                                  */
#ifndef DSP_CPU_HZ_DEFAULT
#define DSP_CPU_HZ_DEFAULT  (300000000u)
#endif

/* Pin GP8[12] en StarterWare: banco 8 * 16 + pin 12 + 1 (base-1) = 141 */
#define DSP_SYNC_GPIO_PIN   (141u)

#include "led_detect.h"

#ifdef _TMS320C6X
#include "dspcache.h"
#include <c6x.h>
#define CYCLES_NOW()        (TSCL)
#else
#include "cp15.h"
#ifdef gcc
#define restrict
#endif
#define CYCLES_NOW()        (0u)
#endif

/******************************************************************************
**              MACROS INTERNAS DE VIDEO Y PLLC0
******************************************************************************/
#define I2C_SLAVE_CODEC_ADV7343             (0x2Au)
#define I2C_SLAVE_CODEC_TVP5147_1_SVIDEO    (0x5Cu)
#define I2C_SLAVE_CODEC_TVP5147_2_COMPOSITE (0x5Du)
#define I2C_SLAVE_CDCE913                   (0x65u)
#define I2C_SLAVE_UI_EXPANDER               (0x20u)

#define INT_CHANNEL_I2C                     (0x2u)

#define CAPTURE_IMAGE_WIDTH                 (720)
#if CAMERA_PAL
#define CAPTURE_IMAGE_HEIGHT                (576)
#else
#define CAPTURE_IMAGE_HEIGHT                (488)
#endif

#define DISPLAY_IMAGE_WIDTH                 (640)
#define DISPLAY_IMAGE_HEIGHT                (480)

#define OFFSET1                             ((CAPTURE_IMAGE_HEIGHT - DISPLAY_IMAGE_HEIGHT)/2)
#define OFFSET2                             ((CAPTURE_IMAGE_WIDTH - DISPLAY_IMAGE_WIDTH)/2)
#define OFFSET                              (CAPTURE_IMAGE_WIDTH * OFFSET1 + OFFSET2)

/* Registros PLLC0 para autodeteccion de MHz de CPU (OSCIN LCDK = 24 MHz) */
#define PLLC0_PLLCTL                        (SOC_PLLC_0_REGS + 0x100u)
#define PLLC0_PLLM                          (SOC_PLLC_0_REGS + 0x110u)
#define PLLC0_PREDIV                        (SOC_PLLC_0_REGS + 0x114u)
#define PLLC0_PLLDIV1                       (SOC_PLLC_0_REGS + 0x118u)
#define PLLC0_POSTDIV                       (SOC_PLLC_0_REGS + 0x128u)

/******************************************************************************
**              PROTOTIPOS
******************************************************************************/
#if LED_VGA_ENABLE
extern void cbcr422sp_to_rgb565_c(const unsigned char * restrict, unsigned int,
        unsigned int, const short*, const unsigned char *restrict,
        unsigned int, unsigned short *restrict, unsigned int, unsigned);
static void SetUpLCD(void);
static void LCDIsr(void);
static void ConvertToRgb(unsigned short *rgb);
#endif

static uint32_t DetectCpuHz(void);
static void SetupIntc(void);
static void SetUpVPIFRx(void);
static void VPIFIsr(void);
static void SetUpSyncAndUart(void);
#if LED_UART_ENABLE
static void UartSendFrame(const char *buf, int len);
#endif
static void FrameProcess(void);
#if LED_DEBUG_OUT
static void DebugOut(const char *frame, int len);
static void DebugText(const char *txt);
#endif

/******************************************************************************
**              VARIABLES GLOBALES
******************************************************************************/
static uint32_t         g_cpu_hz = DSP_CPU_HZ_DEFAULT;
unsigned int            buffcount = 0, buffcount2;
volatile unsigned int   captured = 0, processed = 1;
volatile uint32_t       vpif_isr_frames = 0u;
unsigned char           buff_luma1[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
unsigned char           buff_luma2[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
unsigned char           buff_chroma1[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
unsigned char           buff_chroma2[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
unsigned char           *buff_luma[2], *buff_chroma[2];
unsigned char           *volatile videoTopY, *volatile videoTopC;

#if LED_VGA_ENABLE
unsigned int            pingpong = 1, display_buff_1 = 0;
volatile unsigned int   changed = 0, updated = 3;
unsigned short          *videoTopRgb1, *videoTopRgb2;
unsigned short          Rgb_buffer1[DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 16];
unsigned short          Rgb_buffer2[DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 16];
const short             ccCoeff[5] = {0x2000, 0x2BDD, -0x0AC5, -0x1658, 0x3770};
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

    /* Maxima prioridad DMA para VPIF y LCDC */
    HWREG(SOC_SYSCFG_0_REGS + SYSCFG0_MSTPRI1) &= 0x00FFFFFFu;
    HWREG(SOC_SYSCFG_0_REGS + SYSCFG0_MSTPRI2) &= 0x0FFFFFFFu;

#ifdef _TMS320C6X
    CacheEnableMAR((unsigned int)0xC0000000u, (unsigned int)0x10000000u);
    CacheEnable(L1PCFG_L1PMODE_32K | L1DCFG_L1DMODE_32K);
    TSCL = 0;
#endif
    g_cpu_hz = DetectCpuHz();

    buff_luma[0]   = buff_luma1;
    buff_luma[1]   = buff_luma2;
    buff_chroma[0] = buff_chroma1;
    buff_chroma[1] = buff_chroma2;

#if LED_VGA_ENABLE
    Rgb_buffer1[0] = 0x4000u;
    for (i = 1u; i < 16u; i++) Rgb_buffer1[i] = 0x0000u;
    videoTopRgb1 = Rgb_buffer1 + i;

    Rgb_buffer2[0] = 0x4000u;
    for (i = 1u; i < 16u; i++) Rgb_buffer2[i] = 0x0000u;
    videoTopRgb2 = Rgb_buffer2 + i;
#endif

    /* Encender VPIF */
    PSCModuleControl(SOC_PSC_1_REGS, HW_PSC_VPIF, PSC_POWERDOMAIN_ALWAYS_ON,
                     PSC_MDCTL_NEXT_ENABLE);

    /* Configurar DSP_SYNC (GP8[12]), UART1 y (si LED_DEBUG_OUT 2) UART2 */
    SetUpSyncAndUart();

#if LED_DEBUG_OUT
    /* Si esto aparece, la salida de depuracion funciona aunque todavia no
     * llegue ninguna imagen de la camara. */
    {
        char msg[200];
        sprintf(msg, "\r\n[DSP] fm-dsp-v2 arrancada. CPU %lu MHz. UART1->ESP32 a %lu baudios, "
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

    /* Configurar interrupciones DSP */
    SetupIntc();

    /* Inicializar I2C y decodificador de video compuesto TVP5147 */
    I2CPinMuxSetup(0);
    I2CCodecIfInit(SOC_I2C_0_REGS, INT_CHANNEL_I2C,
                   I2C_SLAVE_CODEC_TVP5147_2_COMPOSITE);
    TVP5147CompositeInit(SOC_I2C_0_REGS);

    /* Configurar pines VPIF y salida VGA */
    VPIFPinMuxSetup();
#if LED_VGA_ENABLE
    SetUpLCD();
#endif

    /* Configurar captura VPIF */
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

    while (1)
    {
#if LED_DEBUG_OUT
        /* Esperar la siguiente imagen. Si pasa 1 s sin ninguna, avisar: sin
         * imagenes no se envia ninguna trama $GATE ni pulso DSP_SYNC. */
        uint32_t t_wait = CYCLES_NOW();
        while (!captured)
        {
            if ((uint32_t)(CYCLES_NOW() - t_wait) > g_cpu_hz)
            {
                DebugText("[DSP] Sin imagenes de la camara (VPIF): revisar que la "
                          "camara este alimentada, el RCA en J9 y NTSC/PAL "
                          "(CAMERA_PAL). Sin imagen no se envia $GATE.\r\n");
                t_wait = CYCLES_NOW();
            }
        }
#else
        while (!captured);
#endif
        captured = 0u;

        FrameProcess();

        processed = 1u;
    }
}

/******************************************************************************
**              PROCESADO DE FOTOGRAMA
**  1) Detectar en YCbCr  2) Enviar trama fija UART1 + bajar DSP_SYNC
**  3) Actualizar VGA + OSD (si toca)  4) printf diferido (si no hay VGA)
******************************************************************************/
static void FrameProcess(void)
{
    static uint16_t gate_seq      = 0u;
    static uint32_t win_t0        = 0u;
    static uint32_t win_proc_f0   = 0u;
    static uint32_t win_cam_f0    = 0u;
    static int      win_init      = 1;
    char            gate_frame[GATE_FRAME_MAX];
    int             len;
    uint32_t        t0, t1, t2, dt, cpu_mhz;
    unsigned short  *rgb          = 0;
    int             vga_now       = 0;
    int             mask_now      = 0;

    t0 = CYCLES_NOW();
    cpu_mhz = g_cpu_hz / 1000000u;
    if (cpu_mhz == 0u) cpu_mhz = 1u;

    if (win_init) {
        win_t0      = t0;
        win_proc_f0 = led_res.frame;
        win_cam_f0  = vpif_isr_frames;
        win_init    = 0;
    } else {
        dt = t0 - win_t0;
        if (dt >= (g_cpu_hz >> 1)) { /* Ventana de 0,5 s para FPS estables */
            uint32_t ms = dt / (g_cpu_hz / 1000u);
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
        int every = led_vga_every;
        if (every > 0 && updated == 3u && (led_res.frame % (uint32_t)every) == 0u) {
            vga_now  = 1;
            changed  = 0u;
            updated  = 0u;
            rgb      = pingpong ? videoTopRgb1 : videoTopRgb2;
            mask_now = (led_show_mask != 0);
            if (mask_now) ConvertToRgb(rgb);
        }
    }
#endif

    /* 1. Detectar 4 LEDs rojos en YCbCr */
    led_res.frame++;
    led_detect(videoTopY, videoTopC, CAPTURE_IMAGE_WIDTH, OFFSET2, OFFSET1,
               DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_HEIGHT,
               mask_now ? rgb : 0, &led_res);

    /* 2. Construir trama $GATE de longitud fija */
    len = led_build_gate_frame(&led_res, gate_seq++, gate_frame);

#if LED_UART_ENABLE
    /* 3. Transmitir por UART1 y bajar DSP_SYNC al completar envio (T2) */
    UartSendFrame(gate_frame, len);
    GPIOPinWrite(SOC_GPIO_0_REGS, DSP_SYNC_GPIO_PIN, GPIO_PIN_LOW);
#else
    (void)len;
#endif

    t1 = CYCLES_NOW();
    led_res.t_detect_us = (t1 - t0) / cpu_mhz;

#if LED_VGA_ENABLE
    /* 4. VGA + OSD (fuera del camino critico hacia ESP32) */
    if (vga_now) {
        if (!mask_now) ConvertToRgb(rgb);
        led_draw(rgb, DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_HEIGHT, &led_res);
#ifdef _TMS320C6X
        CacheWBInv((unsigned int)rgb, DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT * 2);
#endif
        display_buff_1 = pingpong;
        changed        = 1u;
        pingpong       = !pingpong;
    }
#else
    (void)rgb; (void)mask_now; (void)vga_now;
#endif

    t2 = CYCLES_NOW();
    led_res.t_total_us = (t2 - t0) / cpu_mhz;

#if LED_DEBUG_OUT
    /* 5. Depuracion diferida a frames sin refresco VGA para no bloquear LCDC:
     *    lo que se acaba de mandar al ESP32, 1 de cada led_print_every frames */
    {
        int print_every = led_print_every;
        if (!vga_now && print_every > 0 &&
            (led_res.frame % (uint32_t)print_every) == 0u) {
            DebugOut(gate_frame, len);
        }
    }
#endif
}

#if LED_DEBUG_OUT
/* Texto por la salida de depuracion elegida (UART2 o consola de CCS) */
static void DebugText(const char *txt)
{
#if LED_DEBUG_OUT == 2
    while (*txt) UARTCharPut(SOC_UART_2_REGS, (unsigned char)*txt++);
#else
    printf("%s", txt);
#endif
}

static void DebugOut(const char *frame, int len)
{
    static char dbg[320];
    led_debug_format(dbg, frame, len, &led_res);
    DebugText(dbg);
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

/******************************************************************************
**              CONFIGURACION GPIO GP8[12] (DSP_SYNC) Y UART1
******************************************************************************/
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
    /* UART2 -> FT232 (USB-serie de la LCDK, mini-USB J3), solo depuracion.
     * Sus pines se comparten con I2C1/SPI1, que no usamos (video va por I2C0). */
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

/******************************************************************************
**              CAPTURA VPIF, LCDC E INTERRUPCIONES
******************************************************************************/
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
#ifdef _TMS320C6X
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
#endif
}

static void VPIFIsr(void)
{
#ifdef _TMS320C6X
    IntEventClear(SYS_INT_VPIF_INT);
#endif

    vpif_isr_frames++;

    if (!processed)
    {
        led_res.dropped++;
        VPIFInterruptStatusClear(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH0);
        return;
    }

    /* Flanco de subida DSP_SYNC en el instante exacto de captura (T0) */
#if LED_UART_ENABLE
    GPIOPinWrite(SOC_GPIO_0_REGS, DSP_SYNC_GPIO_PIN, GPIO_PIN_HIGH);
#endif

    processed = 0u;
    buffcount++;
    buffcount2 = buffcount - 1u;
    if (buffcount == 2u) buffcount = 0u;

#ifdef _TMS320C6X
    CacheInv((unsigned int)buff_luma[buffcount],
             CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT);
    CacheInv((unsigned int)buff_chroma[buffcount],
             CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT);
#endif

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
static void LCDIsr(void)
{
    unsigned int status;
#ifdef _TMS320C6X
    IntEventClear(SYS_INT_LCDC_INT);
#endif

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
}
#endif