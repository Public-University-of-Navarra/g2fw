# Grabar el programa de la DSP en la NAND (arranque sin PC)

La C6748 no tiene memoria de programa propia: lo que carga CCS por JTAG (XDS100v2)
se pierde al quitar la alimentación. Para que la DSP arranque sola al encender,
el programa se graba en la flash NAND de la LCDK.

Procedimiento completo y herramientas (asignatura de DSP):
`MASTER\DSP\DSP\Documentacion\Grabaci_n_firmaware_en_flash_NAND\`
(`procedimiento_grabacion_NAND.docx`, `AISgen_d800k008.exe`,
`LCDK_AISGen_Config.cfg`, `sfh_OMAP-L138.exe`).

## Antes de grabar

- [ ] El programa funciona desde CCS con el XDS100v2.
- [ ] Versión de vuelo: `LED_VGA_ENABLE 0`. `LED_DEBUG_OUT 2` puede quedarse
      para las pruebas en tierra (sale por el mismo mini-USB J3).
- [ ] Modelo de inicialización ROM: ya está en `vpif_lcd_loopback.cmd`
      (`--rom_model`). En Project → Properties → Build → C6000 Linker →
      Runtime Environment no debe aparecer `--ram_model` (`-cr`).

## Pasos

1. Compilar en CCS → `vpif_lcd_loopback.out`.
2. AISgen: File → Load Configuration → `LCDK_AISGen_Config.cfg`
   (NAND x16, CPU 300 MHz, DDR2 150 MHz: lo mismo que nuestro GEL, así que
   `DSP_CPU_HZ = 300 MHz` sigue siendo correcto). DSP Application File = el
   `.out` → Generate AIS → `vpif_lcd_loopback_ais.bin`.
3. Placa apagada → SW1 = OFF ON OFF ON (modo UART2) → mini-USB J3 al PC →
   grabar con `sfh_OMAP-L138.exe` (ver el documento de clase).
4. Placa apagada → SW1 en modo NAND (ver el documento de clase) → encender.
   Si `LED_DEBUG_OUT 2`, en el monitor serie (J3, 115200) debe salir
   `[DSP] fm-dsp-v2 arrancada...`.

## Qué hace AISgen que antes hacía el GEL

Sin CCS no se ejecuta el GEL. La configuración AIS de la LCDK inicializa los
relojes (PLL0/PLL1) y la DDR2, donde están nuestros buffers de imagen. El resto
de periféricos (VPIF, GPIO, UART1, UART2, LCDC) los enciende nuestro propio
código, así que no dependen del GEL.

## Carcasa

Para reprogramar con todo montado tienen que quedar accesibles: el mini-USB J3,
los interruptores SW1 y el conector JTAG (para el XDS100v2).
