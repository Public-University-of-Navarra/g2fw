/**
 * \file  vpif_lcd_loopback_LEDS.c   (v2 - rapida, rama fm-dsp-v2)
 * \brief Captura VPIF (TVP5147) + deteccion de 4 LEDs rojos + salida VGA +
 *        enlace sincronizado UART1 ($GATE) y DSP_SYNC (GP8[12]) hacia ESP32.
 *
 * Cambios respecto a la v1:
 *   - La deteccion y el envio de $GATE se hacen NADA MAS llegar cada imagen.
 *     Antes se esperaba a que el VGA mostrase la imagen anterior dos veces
 *     (updated == 3) y eso hacia perder 2 de cada 3 imagenes de la camara.
 *   - El VGA es opcional (LED_VGA_ENABLE) y se refresca 1 de cada
 *     led_vga_every frames, solo si el LCD esta libre; nunca frena la deteccion.
 *   - printf desactivado por defecto: cada printf por CIO PARA la DSP mientras
 *     CCS lo lee (milisegundos). Los tiempos y FPS se ven en led_res sin printf.
 *   - Medida de tiempos con el contador TSCL del C674x.
 *
 * Cambios G2 del 16/12/2026 (rama fm-dsp-v2):
 *   - DSP_CPU_HZ = 300 MHz, que es lo que configura nuestro GEL.
 *   - Trama $GATE binaria de 14 bytes por defecto (GATE_BINARY en led_detect.h).
 *   - LED_DEBUG_OUT sustituye a LED_DEBUG_PRINT: salida de depuracion por la
 *     consola de CCS (1) o por el USB-serie de la LCDK, UART2 (2), con la
 *     trama enviada en hexadecimal y traducida campo a campo.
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

/* Baudios UART1 hacia ESP32. 115200 segun el contrato del 26/11 (confirmado
 * 16/12; el README de g2fw que dice 460800 hay que corregirlo).
 * Con 460800 (y el ESP32 con Serial1.begin(460800)) la trama de 36 bytes
 * pasa de 3,1 ms a 0,8 ms. Con 460800 se usa sobremuestreo x13 (error 0,2 %). */
#ifndef LED_UART_BAUD
#define LED_UART_BAUD       (115200u)
#endif

/* Salida de depuracion (LABORATORIO): muestra la trama $GATE que se envia al
 * ESP32 (bytes en hex + traduccion), 1 de cada led_print_every frames.
 *   0 = nada. Para volar.
 *   1 = consola de CCS (printf por CIO). OJO: cada printf PARA la DSP unos ms.
 *   2 = UART2 -> conversor USB-serie FT232 de la propia LCDK (mini-USB).
 *       Monitor serie (PuTTY, Arduino IDE...) a 115200 8N1. Se envia despues
 *       de la deteccion y de la trama, asi que no retrasa al ESP32; como mucho
 *       hace perder 1 imagen por segundo (se ve en drop=).
 * Si con 2 no aparece nada en el monitor serie, probar con 1.               */
#ifndef LED_DEBUG_OUT
#define LED_DEBUG_OUT       2
#endif
#define LED_DEBUG_UART_BAUD (115200u)

/* 1 = salida VGA con superposicion (laboratorio). 0 = sin VGA (vuelo):
 * no se convierte a RGB565 y la DSP solo detecta y envia.                 */
#ifndef LED_VGA_ENABLE
#define LED_VGA_ENABLE      1
#endif

/* 0 = camara NTSC (480i), 1 = camara PAL (576i) */
#ifndef CAMERA_PAL
#define CAMERA_PAL          0
#endif

/* Frecuencia de la CPU para pasar ciclos TSCL a microsegundos.
 * Nuestro GEL (targetConfigs/C6748_LCDK.gel, OnTargetConnect) llama a
 * Core_300MHz_mDDR_150MHz(): CPU a 300 MHz. Si se arranca desde la NAND sin
 * CCS, el GEL no se ejecuta: comprobar entonces el PLL del cargador.        */
#ifndef DSP_CPU_HZ
#define DSP_CPU_HZ          (300000000u)
#endif

/* Pin GP8[12] en StarterWare: banco 8 * 16 + pin 12 + 1 (base-1) = 141 */
#define DSP_SYNC_GPIO_PIN   (141u)

#include "led_detect.h"

#ifdef _TMS320C6X
#include "dspcache.h"
#include <c6x.h>                 /* TSCL: contador de ciclos de la CPU */
#define CYCLES_NOW()        (TSCL)
#else
#include "cp15.h"
#ifdef gcc
#define restrict
#endif
#define CYCLES_NOW()        (0u)
#endif

#define CYCLES_TO_US(c)     ((uint32_t)((c) / (DSP_CPU_HZ / 1000000u)))

/******************************************************************************
**              MACROS INTERNAS DE VIDEO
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
#endif

/******************************************************************************
**              VARIABLES GLOBALES
******************************************************************************/
unsigned int            buffcount = 0, buffcount2;
volatile unsigned int   captured = 0, processed = 1;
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
    TSCL = 0;                    /* arranca el contador de ciclos */
#endif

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

    /* Configurar DSP_SYNC (GP8[12]) y UART1 */
    SetUpSyncAndUart();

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

    /* Bucle principal: procesar cada imagen en cuanto la entrega la ISR */
    while (1)
    {
        while (!captured);
        captured = 0u;

        FrameProcess();

        processed = 1u;          /* la ISR ya puede entregar la siguiente */
    }
}

/******************************************************************************
**              PROCESADO DE FOTOGRAMA
**  Orden: 1) detectar  2) trama + UART + bajar DSP_SYNC  3) VGA (si toca)
**  Asi la latencia hasta el ESP32 no incluye la conversion a RGB565.
******************************************************************************/
static void FrameProcess(void)
{
#if LED_DEBUG_OUT
    int print_every;
#endif
    static uint16_t gate_seq   = 0u;
    static uint32_t t_last     = 0u;
    static int      first      = 1;
    char            gate_frame[GATE_FRAME_MAX];
    int             len;
    uint32_t        t0, t1, t2;
    unsigned short  *rgb       = 0;
    int             vga_now    = 0;
    int             mask_now   = 0;

    t0 = CYCLES_NOW();
    if (!first) {
        led_res.t_period_us = CYCLES_TO_US(t0 - t_last);
        if (led_res.t_period_us > 0u)
            led_res.fps_x10 = 10000000u / led_res.t_period_us;
    }
    first  = 0;
    t_last = t0;

#if LED_VGA_ENABLE
    /* Solo se dibuja si el LCD ya muestra el ultimo buffer escrito (el otro
     * esta libre) y toca refrescar. Si no, este frame se salta el VGA.     */
    {
        int every = led_vga_every;
        if (every > 0 && updated == 3u && (led_res.frame % (uint32_t)every) == 0u) {
            vga_now  = 1;
            changed  = 0u;
            updated  = 0u;
            rgb      = pingpong ? videoTopRgb1 : videoTopRgb2;
            mask_now = (led_show_mask != 0);
            if (mask_now) ConvertToRgb(rgb);  /* modo depuracion: mascara encima */
        }
    }
#endif

    /* 1. Detectar 4 LEDs rojos en YCbCr */
    led_res.frame++;
    led_detect(videoTopY, videoTopC, CAPTURE_IMAGE_WIDTH, OFFSET2, OFFSET1,
               DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_HEIGHT,
               mask_now ? rgb : 0, &led_res);

    /* 2. Trama $GATE de longitud fija */
    len = led_build_gate_frame(&led_res, gate_seq++, gate_frame);

#if LED_UART_ENABLE
    /* 3. Transmitir por UART1 y bajar DSP_SYNC al completar envio (T2) */
    UartSendFrame(gate_frame, len);
    GPIOPinWrite(SOC_GPIO_0_REGS, DSP_SYNC_GPIO_PIN, GPIO_PIN_LOW);
#else
    (void)len;
#endif

    t1 = CYCLES_NOW();
    led_res.t_detect_us = CYCLES_TO_US(t1 - t0);

#if LED_VGA_ENABLE
    /* 4. VGA (fuera del camino critico) */
    if (vga_now) {
        if (!mask_now) ConvertToRgb(rgb);
        led_draw(rgb, DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_HEIGHT, &led_res);
#ifdef _TMS320C6X
        CacheWBInv((unsigned int)rgb, DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT * 2);
#endif
        display_buff_1 = pingpong;   /* 1 -> Rgb_buffer1, 0 -> Rgb_buffer2 */
        changed        = 1u;
        pingpong       = !pingpong;
    }
#else
    (void)rgb; (void)vga_now; (void)mask_now;
#endif

    t2 = CYCLES_NOW();
    led_res.t_total_us = CYCLES_TO_US(t2 - t0);

#if LED_DEBUG_OUT
    /* 5. Depuracion: lo que se acaba de mandar al ESP32, 1 de cada N frames */
    print_every = led_print_every;
    if (print_every > 0 && (led_res.frame % (uint32_t)print_every) == 0u)
        DebugOut(gate_frame, len);
#endif
}

#if LED_DEBUG_OUT
static void DebugOut(const char *frame, int len)
{
    static char dbg[256];
    int n = led_debug_format(dbg, frame, len, &led_res);
#if LED_DEBUG_OUT == 2
    int k;
    for (k = 0; k < n; k++) UARTCharPut(SOC_UART_2_REGS, (unsigned char)dbg[k]);
#else
    (void)n;
    printf("%s", dbg);
#endif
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

    /* Encender modulo GPIO y configurar PINMUX18[15:12] = 0x8 -> GP8[12] */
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
    /* UART2 -> FT232 (USB-serie de la LCDK), solo para depuracion.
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
/* La trama tiene siempre la misma longitud -> este envio tarda siempre lo
 * mismo: GATE_FRAME_LEN * 10 bits / baudios (binaria 14 B @115200 = 1,2 ms;
 * ASCII 36 B @115200 = 3,1 ms).                                            */
static void UartSendFrame(const char *buf, int len)
{
    int k;
    volatile uint32_t guard = 200000u;

    for (k = 0; k < len; k++) {
        UARTCharPut(SOC_UART_1_REGS, (uint8_t)buf[k]);
    }
    /* Esperar a que salga el ultimo bit de parada antes de bajar DSP_SYNC */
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

    if (!processed)
    {
        /* La DSP aun no ha terminado la imagen anterior: se descarta esta */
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
