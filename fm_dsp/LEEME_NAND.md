# Grabar el programa de la DSP en la NAND (arranque sin PC)

La C6748 no tiene memoria de programa propia: lo que carga CCS por JTAG (XDS100v2)
va a RAM y se pierde al quitar la alimentación. Para que la DSP arranque sola al
encender, el programa se graba en la flash NAND de la LCDK.

Procedimiento completo paso a paso: `readme-dsp-hibrido.md`, sección 5.
Herramientas y documento de clase:
`MASTER\DSP\DSP\Documentacion\Grabaci_n_firmaware_en_flash_NAND\`
(`procedimiento_grabacion_NAND.docx`, `ficheros\AISgen_d800k008.exe`,
`ficheros\LCDK_AISGen_Config.cfg`, `ficheros\sfh_OMAP-L138.exe`).

## Antes de grabar

- [ ] El programa funciona desde CCS con el XDS100v2.
- [ ] Los valores ajustados en *Expressions* están copiados en `led_detect.c`.
- [ ] `LED_DEBUG_OUT` vale `0` o `2`, **nunca `1`** (con `1` la DSP se cuelga sin CCS).
      Versión de vuelo: `LED_VGA_ENABLE 0` y `LED_DEBUG_OUT 0`.
      Pruebas en tierra: `LED_DEBUG_OUT 2` (sale por el mini-USB J3, no bloquea).
- [ ] Modelo de inicialización ROM: ya está en `vpif_lcd_loopback.cmd`
      (`--rom_model`). En Project → Properties → Build → C6000 Linker →
      Runtime Environment no debe aparecer `--ram_model` (`-cr`).

## Pasos

1. Compilar en CCS (Clean + Build) → `vpif_lcd_loopback.out`.
2. AISgen: File → Load Configuration → `LCDK_AISGen_Config.cfg`
   (NAND x16, CPU 300 MHz, **DDR2** 150 MHz, no mDDR: lo mismo que nuestro GEL,
   así que `DSP_CPU_HZ = 300 MHz` sigue siendo correcto). DSP Application File =
   el `.out` → Generate AIS → `vpif_lcd_loopback_ais.bin`.
3. Placa apagada → SW1 = `OFF ON OFF ON` (UART2) → mini-USB J3 al PC →
   cerrar el monitor serie → en una consola:
   ```bat
   sfh_OMAP-L138.exe -targetType C6748_LCDK -flashType NAND -p COMx -erase
   sfh_OMAP-L138.exe -targetType C6748_LCDK -flashType NAND -p COMx -flash_noubl vpif_lcd_loopback_ais.bin
   ```
   En cada comando, al salir `Waiting for BOOTME...` hay que encender la placa o
   pulsar *reset*. El segundo termina con `Flash successfully programmed`.
4. Placa apagada → SW1 = `OFF ON ON ON` (NAND) → quitar el JTAG → encender solo
   con la alimentación. Con `LED_DEBUG_OUT 2`, en el monitor serie (J3, 115200)
   debe salir `[DSP] fm-dsp-v2 hibrido arrancada. CPU 300 MHz...` y, con la
   cámara conectada, una línea `[GATE]` por segundo.

## Qué hace AISgen que antes hacía el GEL

Sin CCS no se ejecuta el GEL. La configuración AIS de la LCDK inicializa los
relojes (PLL0/PLL1) y la DDR2, donde están nuestros buffers de imagen. El resto
de periféricos (VPIF, GPIO, UART1, UART2, LCDC, arbitraje de la DDR2) los
configura nuestro propio código, así que no dependen del GEL.

## Carcasa

Para reprogramar con todo montado tienen que quedar accesibles: el mini-USB J3,
los interruptores SW1 y el conector JTAG (para el XDS100v2).
