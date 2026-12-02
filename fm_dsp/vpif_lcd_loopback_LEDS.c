/**
 * \file  vpif_lcd_loopback_LEDS.c
 * \brief Captura VPIF (TVP5147) + deteccion de 4 LEDs rojos + salida VGA +
 *        enlace sincronizado UART1 ($GATE) y DSP_SYNC (GP8[12]) hacia ESP32.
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

/* Baudios UART1 hacia ESP32 (115200 segun cierre 26/11; o 460800) */
#ifndef LED_UART_BAUD
#define LED_UART_BAUD       (115200u)
#endif

/* 1 = imprimir por consola CCS (CIO); poner a 0 al volar sin PC conectado */
#ifndef LED_DEBUG_PRINT
#define LED_DEBUG_PRINT     1
#endif

/* 0 = camara NTSC (480i), 1 = camara PAL (576i) */
#ifndef CAMERA_PAL
#define CAMERA_PAL          0
#endif

/* Pin GP8[12] en StarterWare: banco 8 * 16 + pin 12 + 1 (base-1) = 141 */
#define DSP_SYNC_GPIO_PIN   (141u)

#include "led_detect.h"

#ifdef _TMS320C6X
#include "dspcache.h"
#else
#include "cp15.h"
#ifdef gcc
#define restrict
#endif
#endif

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
extern void cbcr422sp_to_rgb565_c(const unsigned char * restrict, unsigned int,
        unsigned int, const short*, const unsigned char *restrict,
        unsigned int, unsigned short *restrict, unsigned int, unsigned);

static void SetupIntc(void);
static void SetUpVPIFRx(void);
static void SetUpLCD(void);
static void VPIFIsr(void);
static void LCDIsr(void);
static void SetUpSyncAndUart(void);
#if LED_UART_ENABLE
static void UartSendString(const char *str, int len);
#endif
static void LedProcess(unsigned short *rgb);

/******************************************************************************
**              VARIABLES GLOBALES
******************************************************************************/
unsigned int            pingpong = 1, buffcount = 0, buffcount2, display_buff_1 = 0;
volatile unsigned int   captured = 0, changed = 0, updated = 3, processed = 1;
unsigned char           buff_luma1[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
unsigned char           buff_luma2[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
unsigned char           buff_chroma1[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
unsigned char           buff_chroma2[CAPTURE_IMAGE_WIDTH * CAPTURE_IMAGE_HEIGHT];
unsigned char           *buff_luma[2], *buff_chroma[2];
unsigned char           *videoTopY, *videoTopC;
unsigned short          *videoTopRgb1, *videoTopRgb2;
unsigned short          Rgb_buffer1[DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 16];
unsigned short          Rgb_buffer2[DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 16];
const short             ccCoeff[5] = {0x2000, 0x2BDD, -0x0AC5, -0x1658, 0x3770};

/******************************************************************************
**              MAIN
******************************************************************************/
int main(void)
{
    unsigned int i;

    /* Maxima prioridad DMA para VPIF y LCDC */
    HWREG(SOC_SYSCFG_0_REGS + SYSCFG0_MSTPRI1) &= 0x00FFFFFFu;
    HWREG(SOC_SYSCFG_0_REGS + SYSCFG0_MSTPRI2) &= 0x0FFFFFFFu;

#ifdef _TMS320C6X
    CacheEnableMAR((unsigned int)0xC0000000u, (unsigned int)0x10000000u);
    CacheEnable(L1PCFG_L1PMODE_32K | L1DCFG_L1DMODE_32K);
#endif

    buff_luma[0]   = buff_luma1;
    buff_luma[1]   = buff_luma2;
    buff_chroma[0] = buff_chroma1;
    buff_chroma[1] = buff_chroma2;

    Rgb_buffer1[0] = 0x4000u;
    for (i = 1u; i < 16u; i++) Rgb_buffer1[i] = 0x0000u;
    videoTopRgb1 = Rgb_buffer1 + i;

    Rgb_buffer2[0] = 0x4000u;
    for (i = 1u; i < 16u; i++) Rgb_buffer2[i] = 0x0000u;
    videoTopRgb2 = Rgb_buffer2 + i;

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
    SetUpLCD();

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

    RasterDMAFBConfig(SOC_LCDC_0_REGS, (unsigned int)Rgb_buffer2,
                      (unsigned int)(Rgb_buffer2 + DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 15), 0);
    RasterDMAFBConfig(SOC_LCDC_0_REGS, (unsigned int)Rgb_buffer2,
                      (unsigned int)(Rgb_buffer2 + DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT + 15), 1);

    VPIFCaptureChanenEnable(SOC_VPIF_0_REGS, VPIF_CHANNEL_0);
    VPIFInterruptEnable(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH0);
    VPIFInterruptEnableSet(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH0);

    RasterEndOfFrameIntEnable(SOC_LCDC_0_REGS);
    RasterEnable(SOC_LCDC_0_REGS);

    buffcount++;
    buffcount2 = buffcount - 1u;

    while (1)
    {
        while (!captured);

        if (updated == 3u)
        {
            processed = 0u;
            changed   = 0u;
            updated   = 0u;

            if (pingpong)
            {
                cbcr422sp_to_rgb565_c(
                        (const unsigned char *)(videoTopC + OFFSET),
                        DISPLAY_IMAGE_HEIGHT, CAPTURE_IMAGE_WIDTH, ccCoeff,
                        (const unsigned char *)(videoTopY + OFFSET),
                        CAPTURE_IMAGE_WIDTH, videoTopRgb1, DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_WIDTH);
                LedProcess(videoTopRgb1);
#ifdef _TMS320C6X
                CacheWBInv((unsigned int)videoTopRgb1, DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT * 2);
#endif
                display_buff_1 = 1u;
                changed        = 1u;
            }
            else
            {
                cbcr422sp_to_rgb565_c(
                        (const unsigned char *)(videoTopC + OFFSET),
                        DISPLAY_IMAGE_HEIGHT, CAPTURE_IMAGE_WIDTH, ccCoeff,
                        (const unsigned char *)(videoTopY + OFFSET),
                        CAPTURE_IMAGE_WIDTH, videoTopRgb2, DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_WIDTH);
                LedProcess(videoTopRgb2);
#ifdef _TMS320C6X
                CacheWBInv((unsigned int)videoTopRgb2, DISPLAY_IMAGE_WIDTH * DISPLAY_IMAGE_HEIGHT * 2);
#endif
                display_buff_1 = 0u;
                changed        = 1u;
            }

            pingpong  = !pingpong;
            captured  = 0u;
            processed = 1u;
        }
    }
}

/******************************************************************************
**              PROCESADO DE FOTOGRAMA, ENVIO UART1 Y PULSO DSP_SYNC
******************************************************************************/
static void LedProcess(unsigned short *rgb)
{
#if LED_DEBUG_PRINT
    static char last_cmd = 0;
#endif
    static uint16_t gate_seq = 0u;
    char gate_frame[GATE_FRAME_MAX];
    int len;

    led_res.frame++;

    /* 1. Detectar 4 LEDs rojos en YCbCr y dibujar cruces en RGB565 */
    led_detect(videoTopY, videoTopC, CAPTURE_IMAGE_WIDTH, OFFSET2, OFFSET1,
               DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_HEIGHT, rgb, &led_res);
    led_draw(rgb, DISPLAY_IMAGE_WIDTH, DISPLAY_IMAGE_HEIGHT, &led_res);

    /* 2. Construir trama oficial $GATE,<seq>,<found>,<cx>,<cy>,<w>,<h>*<cs>\r\n */
    len = led_build_gate_frame(&led_res, gate_seq++, gate_frame);

#if LED_UART_ENABLE
    /* 3. Transmitir por UART1 y bajar DSP_SYNC al completar envio (T2) */
    UartSendString(gate_frame, len);
    GPIOPinWrite(SOC_GPIO_0_REGS, DSP_SYNC_GPIO_PIN, GPIO_PIN_LOW);
#else
    (void)len;
#endif

#if LED_DEBUG_PRINT
    if (led_res.cmd != last_cmd ||
        (led_print_every > 0 && (led_res.frame % (uint32_t)led_print_every) == 0u))
    {
        led_print(&led_res, gate_frame);
        last_cmd = led_res.cmd;
    }
#endif
}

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
}

#if LED_UART_ENABLE
static void UartSendString(const char *str, int len)
{
    int k;
    volatile uint32_t guard = 50000u;

    for (k = 0; k < len; k++) {
        UARTCharPut(SOC_UART_1_REGS, (uint8_t)str[k]);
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

static void SetupIntc(void)
{
#ifdef _TMS320C6X
    IntDSPINTCInit();

    IntRegister(C674X_MASK_INT5, VPIFIsr);
    IntEventMap(C674X_MASK_INT5, SYS_INT_VPIF_INT);
    IntEnable(C674X_MASK_INT5);

    IntRegister(C674X_MASK_INT6, LCDIsr);
    IntEventMap(C674X_MASK_INT6, SYS_INT_LCDC_INT);
    IntEnable(C674X_MASK_INT6);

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
        VPIFInterruptStatusClear(SOC_VPIF_0_REGS, VPIF_FRAMEINT_CH0);
        return;
    }

    /* Flanco de subida DSP_SYNC en el instante exacto de captura (T0) */
#if LED_UART_ENABLE
    GPIOPinWrite(SOC_GPIO_0_REGS, DSP_SYNC_GPIO_PIN, GPIO_PIN_HIGH);
#endif

    processed = 0u;
    captured  = 0u;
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
