// ============================================================================
// Linker Command File - Dron G2 (TMS320C6748 LCDK) - Version hibrida
// Configurar ABI eabi y --zero_init=on en Project Properties.
// (Si fijas -stack, -heap o --rom_model en CCS, no pongas valores distintos.)
// Comprobar en el .map tras compilar: .vecs, .stack, .text:fast en 0x118xxxxx
// (L2) y los buffers de video (.far) en 0xC0xxxxxx (DDR2).
// ============================================================================
-stack 0x2000
-heap  0x1000

// Modelo de inicializacion ROM (-c = --rom_model): obligatorio para grabar
// la imagen AIS en la NAND y arrancar sin CCS.
--rom_model

// ============================================================================
//                         System Memory Map
// ============================================================================
MEMORY
{
    L1P:    o = 0x11E00000   l = 0x00008000   /* 32 KB -> Cache L1P (no usar) */
    L1D:    o = 0x11F00000   l = 0x00008000   /* 32 KB -> Cache L1D (no usar) */
    L2:     o = 0x11800000   l = 0x00040000   /* 256 KB -> SRAM interna rapida */
    DDR2:   o = 0xC0000000   l = 0x08000000   /* 128 MB -> DDR2 externa        */
}

// ============================================================================
//                 Sections Allocation into Memory
// ============================================================================
SECTIONS
{
    /* Secciones criticas en SRAM interna L2 (mantener cache L2 desactivada).
     * Ocupan una parte pequena de los 256 KB. El resto del codigo en DDR2 va
     * rapido porque pasa por la cache L1P; lo que de verdad compite en la DDR2 son
     * los buffers de video (VPIF escribe, LCDC lee, CPU lee/escribe), y eso
     * se resuelve con el arbitraje PBBPR en main(), no moviendo codigo. */
    .vecs: align=1024 > L2                    /* Vectores de interrupcion ISTP */
    .stack            > L2                    /* Pila del sistema (8 KB)       */
    .text:fast
    {
        /* La conversion RGB565 esta en la subseccion .text:intrinsic
         * (#pragma CODE_SECTION en cbcr422sp_to_rgb565_dsp.c): se nombra
         * explicitamente para asegurar que acaba en L2 */
        cbcr422sp_to_rgb565_dsp.obj(.text:intrinsic)
        cbcr422sp_to_rgb565_dsp.obj(.text)
        led_detect.obj(.text)                 /* Deteccion en SRAM interna L2  */
    }                 > L2

    /* Resto del codigo y tablas en DDR2 (aceleradas por cache L1P/L1D) */
    .text:_c_int00: align=1024 > DDR2         /* Punto de entrada              */
    .text             > DDR2
    .cinit            > DDR2                  /* Tablas de inicializacion      */
    .pinit            > DDR2
    .init_array       > DDR2
    .binit            > DDR2
    .const            > DDR2
    .switch           > DDR2

    GROUP (NEARDP_DATA)
    {
       .neardata
       .rodata
       .bss
    }                 > DDR2

    /* Buffers grandes de video (~2,64 MB NTSC) -> siempre en DDR2.
     * Quitar fill=0x0 evita inflar la imagen AIS para NAND (requiere EABI
     * con --zero_init=on; si usas COFF, restaura "fill = 0x0, load"). */
    .far              > DDR2
    .fardata          > DDR2
    .sysmem           > DDR2                  /* Heap (4 KB)                   */
    .cio              > DDR2                  /* Buffer printf CCS             */
}