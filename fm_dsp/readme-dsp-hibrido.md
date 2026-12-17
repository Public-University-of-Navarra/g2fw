# Firmware DSP TMS320C6748 LCDK — Versión Híbrida G2 (`fm-dsp-v2`)

Documentación técnica de la versión híbrida del sistema de visión artificial para
detección del marco de 4 LEDs rojos en YCbCr 4:2:2, salida VGA con OSD, enlace
`$GATE` + `DSP_SYNC` hacia ESP32 y arranque autónomo desde flash NAND.

---

## 1. Arquitectura de archivos

| Archivo | Función principal | Origen en el híbrido |
| :--- | :--- | :--- |
| `led_detect.h` | Macros globales de compilación (UART, VGA, debug, NTSC/PAL, trama binaria/ASCII), estructuras `led_t` / `led_result_t` y declaración de parámetros calibrables. | Fusión de ambas versiones. |
| `led_detect.c` | Filtrado de color YCbCr croma-primero, clustering por tramos horizontales, ROI predictiva y validación geométrica de 4 LEDs con perspectiva. | Núcleo de perspectiva (`sin²θ`, diagonales, tamaño) del compañero + endurecimiento y orden canónico. |
| `vpif_lcd_loopback_LEDS.c` | Inicialización de hardware (PSC, caché L1, TVP5147 por I2C0, VPIF, LCDC, UART1/UART2, GPIO `DSP_SYNC`), ISRs y bucle principal. | Base funcional estable + correcciones quirúrgicas de caché e intercambio atómico VGA. |
| `gate_ui.c` | Empaquetado `$GATE` (binaria 14 B o ASCII 36 B), formato de depuración y dibujo VGA/OSD en RGB565. | Base funcional + ajuste de posición del OSD para evitar recorte en 640 px. |
| `gate_ui.h` | API pública de `gate_ui.c`. | Sin cambios (revisado y validado). |
| `vpif_lcd_loopback.cmd` | Mapa de memoria (L2 `0x11800000`, DDR2 `0xC0000000`), `.text:fast` en L2 y enlace `--rom_model` listo para AIS/NAND. | Versión del compañero (`--rom_model` integrado en `.cmd`). |

---

## 2. Flujo de ejecución en tiempo real

Por cada fotograma capturado por el decodificador analógico **TVP5147** vía **VPIF**:

1. **`VPIFIsr` (INT5):**
   - Si la CPU sigue procesando el frame anterior (`!processed`), incrementa `led_res.dropped` y descarta el frame sin corromper el buffer en uso.
   - Si la CPU está libre, sube el pulso `DSP_SYNC` (`GP8[12]` / `J15.16`), programa la siguiente dirección DMA de captura, publica `videoTopY` / `videoTopC` y activa `captured = 1`.
   - **Duración < 2 µs:** no ejecuta operaciones pesadas de caché dentro de la ISR.
2. **`FrameProcess()` (bucle principal):**
   - **Invalidación de caché:** ejecuta `CacheInv` sobre `videoTopY` y `videoTopC` antes de leer los datos recién escritos por DMA.
   - **Detección (`led_detect` en L2):** segmenta rojo en YCbCr 4:2:2 (campo único por defecto, `ystep = 2`, y dentro de la ROI si el marco se detectó en el frame previo), agrupa tramos horizontales, filtra manchas válidas y selecciona la mejor cuarteta rectangular.
   - **Camino crítico hacia ESP32:** construye la trama `$GATE` (14 bytes binarios `A5 5A ... XOR` por defecto), la transmite por **UART1** (`J15.19`, 115200 8N1) esperando `UART_LSR_TEMT`, y baja `DSP_SYNC` (`T2`). Mide la latencia real en `t_detect_us`.
   - **Salida VGA opcional (`LED_VGA_ENABLE = 1`):** cada `led_vga_every` frames (fuera del camino crítico hacia ESP32) convierte YCbCr → RGB565, dibuja cajas verdes, marco cian, cruces y barra OSD, vuelca caché y entrega el buffer a `LCDIsr` (INT6).
   - **Depuración diferida (`LED_DEBUG_OUT = 2`):** cada `led_print_every` frames (en frames sin refresco VGA) imprime telemetría legible por **UART2** (mini-USB `J3`, 115200 8N1).

---

## 3. Cambios introducidos y justificación técnica

### 3.1. Estabilidad de la imagen VGA (`vpif_lcd_loopback_LEDS.c`)

En la versión anterior la imagen VGA podía corromperse esporádicamente por tres motivos de software, que se corrigen **sin modificar `SetUpLCD()` ni registros de hardware que ya funcionaban**:

1. **`CacheInv` movido fuera de `VPIFIsr` hacia `FrameProcess()`:**
   - *Problema anterior:* `VPIFIsr` invalidaba ~700 KB de caché L1D *dentro* de la interrupción de captura (`GIE = 0`), pudiendo retrasar `LCDIsr` (INT6) cuando coincidían el V-sync de cámara y el EOF del LCDC. Además invalidaba el buffer *futuro* (`buff_luma[buffcount]`) en lugar del buffer recién terminado (`videoTopY`/`videoTopC`).
   - *Solución:* se invalidan los cuatro buffers una vez en `main()` antes de activar VPIF, y en cada frame se invalida `videoTopY`/`videoTopC` al inicio de `FrameProcess()`. Así `VPIFIsr` es instantánea y la CPU nunca lee líneas obsoletas de caché.
2. **Intercambio atómico del doble buffer VGA:**
   - *Problema anterior:* `display_buff_1` no era `volatile` y los flags `display_buff_1`, `changed` y `updated` se modificaban en `FrameProcess()` sin proteger frente a `LCDIsr`, generando condiciones de carrera si `LCDIsr` entraba en medio.
   - *Solución:* `display_buff_1` pasa a `volatile`; el cambio de puntero al final de `FrameProcess()` se realiza en una sección crítica de 3 instrucciones (`IntDisable/IntEnable(C674X_MASK_INT6)`); y `LCDIsr` limpia `changed = 0u` en cuanto ambos descriptores DMA (`EOF0` y `EOF1`) se han actualizado (`updated == 3u`).
3. **Protección de la cabecera de paleta RGB565 (`0x4000u`):**
   - El LCDC en modo 16 bpp `RASTER_PALETTE_DATA` lee una cabecera de 32 bytes al inicio del framebuffer cuyo primer `uint16_t` debe ser `0x4000u`. Se reafirma antes de `CacheWBInv` para impedir que cualquier escritura espuria rompa el formato de color.

> **Cómo distinguir un fallo de código de un fallo de alimentación de cámara:**
> - Si la **barra negra superior del OSD (`FPS CAM:... IR:...`) y las cajas verdes se ven nítidas y estables** pero el fondo de vídeo de la cámara tiene rayas, parpadeos o pérdida de color, el problema es eléctrico/analógico (caída de tensión de la cámara, masa común floja o cable RCA en `J9`).
> - Si se corrompe también la barra superior del OSD o los textos, el problema estaría en el lado LCDC/VGA.

---

### 3.2. Validación geométrica híbrida con perspectiva (`led_detect.c` / `led_detect.h`)

En vuelo real de un dron, un marco rectangular físico **no siempre se proyecta como un rectángulo perfecto en la imagen**:
- Si el dron se aproxima **de lado (yaw 30°–60°)** nivelado, los lados izquierdo y derecho permanecen paralelos mientras que los lados superior e inferior fugan en perspectiva formando un **trapecio isósceles**.
- Si se aproxima **desde abajo o arriba (pitch)** centrado, los lados superior e inferior permanecen paralelos mientras fugan los laterales.

Por eso el híbrido adopta la formulación proyectiva de la versión del compañero (que no pierde la puerta en vistas oblicuas) y le suma controles de calidad para reducir falsos positivos:

1. **Orden canónico en ciclo horario (`led_sort_cyclic`):**
   - Ordena los 4 puntos en sentido horario alrededor de su centroide (invariante a rotación/alabeo) y rota el ciclo para dejar siempre:
     - `led[0]` = superior-izquierda
     - `led[1]` = superior-derecha
     - `led[2]` = inferior-derecha
     - `led[3]` = inferior-izquierda
2. **Igualdad de tamaño entre los 4 LEDs (`led_size_ratio = 4`):**
   - Rechaza cuartetas donde el área del LED mayor supere `led_size_ratio ×` el área del menor (`n_max > led_size_ratio * n_min`).
   - El valor `4` absorbe la diferencia de tamaño aparente en perspectiva fuerte (el área varía con el cuadrado de la distancia) y a la vez elimina combinaciones de 3 LEDs + un reflejo grande o ruido puntual.
3. **Paralelismo de lados opuestos con FPU hardware (`led_par_tol = 67`, `led_par2_tol = -1`):**
   - Calcula mediante producto vectorial en `float` (unidad de coma flotante nativa del C674x):
     $$\sin^2\theta_{02} = \frac{(\vec{e}_0 \times \vec{e}_2)^2}{|\vec{e}_0|^2 |\vec{e}_2|^2}, \qquad \sin^2\theta_{13} = \frac{(\vec{e}_1 \times \vec{e}_3)^2}{|\vec{e}_1|^2 |\vec{e}_3|^2}$$
   - Impone que el par mejor alineado cumpla $\min(\sin^2\theta_{02}, \sin^2\theta_{13}) \cdot 1000 \le \text{led\_par\_tol}$ (`67` $\Rightarrow \theta \le 15^\circ$).
   - **Modo estricto opcional (`led_par2_tol`):** por defecto `-1` (desactivado para no perder vistas con perspectiva fuerte). Si en pruebas de banco frontales se quiere exigir paralelismo simultáneo en **ambos** pares (arriba∥abajo **y** derecha∥izquierda), basta escribir `led_par2_tol = 67` (15°) o `117` (20°) en CCS → *Expressions* sin recompilar.
4. **Igualdad de diagonales (`led_diag_tol = 200`):**
   - En un rectángulo o trapecio simétrico por perspectiva las dos diagonales miden casi igual ($\text{diag\_err} \approx 0$), mientras que en un rombo o paralelogramo inclinado difieren fuertemente ($\text{diag\_err} \approx 1000|\cos\alpha|$). Con `200`, descarta paralelogramos torcidos sin perder trapecios por perspectiva.
5. **Endurecimiento anti-falsos positivos sin perder yaw 60°:**
   - **Lados opuestos:** bajado de `3:1` (`9×`) a **`2.23:1` (`5×`)** en longitud al cuadrado (cubre de sobra una puerta vista a 60° de yaw, pero descarta trapecios extremos al azar).
   - **Relación de aspecto ancho/alto:** se mantiene en `3:1` (`9×`) para no rechazar puertas escorzadas a 60° ($\cos 60^\circ = 0{,}5$).
   - **Lado mínimo del marco (`led_min_side_px = 10`):** sube de `4 px` a `10 px`, eliminando micro-cuartetas de ruido.
   - **Cruce de diagonales:** se mantiene `mid_sq <= (diag_sum >> 2)` para tolerar el desplazamiento del punto medio propio de trapecios `2:1` en perspectiva.
   - **Puntuación mejorada (`score`):** añade penalización proporcional a `pmin` (`par_pen = pmin * 2000`) y refuerza `size_pen` (`120`), de modo que ante varios distractores rojos siempre gana el marco más paralelo y de LEDs más homogéneos.
   - **Eficiencia y robustez:** `LED_MAX_CANDS` sube de `8` a `10` (hasta 210 cuartetas), las variables `volatile` se copian una sola vez por frame fuera del bucle de cuartetas, y se acotan con seguridad los bordes `rx0/rx1/ry0/ry1` de la ROI.

---

### 3.3. OSD VGA (`gate_ui.c`) y Linker (`vpif_lcd_loopback.cmd`)

- **`gate_ui.c`:** el texto de comando en la barra superior pasa de `x = 316` (`CX:/CY:`) a `x = 280` (`X:/Y:`). Así incluso la cadena más larga (`"IR:IZQUIERDA X:-320 Y:-240"`, 312 px de ancho) termina en `x = 592 <= 640` sin recortarse.
- **`vpif_lcd_loopback.cmd`:**
  - Incluye `--rom_model` directamente en el script para evitar olvidos al generar binarios para NAND.
  - Ubica `led_detect.obj(.text)` y `cbcr422sp_to_rgb565_dsp.obj(.text)` en **L2 SRAM (`0x11800000`)** junto a `.vecs` (alineado a 1024 B) y `.stack` (8 KB), manteniendo caché L2 desactivada.
  - Mantiene `.far > DDR2` sin `fill = 0x0` para que la imagen AIS `.bin` ocupe decenas/cientos de KB en vez de ~3 MB (requiere ABI **EABI** con `--zero_init=on`).

---

## 4. Parámetros calibrables en vivo (CCS → *Expressions*)

### Color y agrupamiento
| Variable | Defecto | Qué controla |
| :--- | :---: | :--- |
| `led_y_min` | `55` | Luminancia mínima (subir a `90–120` con LEDs muy potentes en interiores). |
| `led_cr_min` | `150` | Umbral mínimo de rojo `Cr` (`170` más estricto). |
| `led_cb_max` | `142` | Umbral máximo de azul `Cb` (rechaza magenta/violeta). |
| `led_crcb_min` | `36` | Diferencia mínima `Cr - Cb`. |
| `led_hue_ratio` | `14` | Filtro anti-piel/naranja: `(Cr-128)*10 >= ratio*(128-Cb)`. |
| `led_merge_px` | `12` | Radio de fusión de píxeles de un mismo LED (px). |
| `led_min_pix` / `led_max_pix` | `4` / `8000` | Área mínima y máxima por LED (píxeles equivalentes a frame completo). |
| `led_max_box` | `160` | Lado máximo permitido por LED (px). |

### Forma del marco (híbrido con perspectiva)
| Variable | Defecto | Qué controla y cómo ajustar |
| :--- | :---: | :--- |
| `led_par_tol` | `67` | Paralelismo del mejor par opuesto (`sin²θ × 1000`): `18`=8°, `45`=12°, `67`=15°, `117`=20°. `< 0` desactiva. |
| `led_par2_tol` | `-1` | Paralelismo del **segundo** par opuesto. `-1` = libre (perspectiva 3D). Poner `67`–`117` para rectángulo estricto en ambos pares. |
| `led_diag_tol` | `200` | Diferencia máxima de diagonales (`×1000` de la suma). Rechaza rombos y paralelogramos torcidos. `< 0` desactiva. |
| `led_size_ratio` | `4` | Área máxima entre el LED mayor y el menor (`n_max <= N * n_min`). Bajar a `2–3` si queréis más rigidez; `<= 0` desactiva. |
| `led_min_side_px` | `10` | Separación mínima entre LEDs consecutivos del marco (px). |

### Rendimiento y visualización
| Variable | Defecto | Qué controla |
| :--- | :---: | :--- |
| `led_field_only` | `1` | `1` = procesa solo filas pares (un campo, 2× más rápido). |
| `led_roi_enable` / `led_roi_margin` | `1` / `48` | Activa búsqueda en ventana ROI alrededor de la puerta previa. |
| `led_vga_every` | `2` | Refresca VGA 1 de cada `N` frames (`0` = pausa VGA). |
| `led_show_mask` | `0` | `1` = pinta en azul los píxeles rojos aceptados en VGA. |
| `led_osd_enable` | `1` | `1` = muestra barra superior de telemetría en VGA. |
| `led_deadband` | `20` | Zona muerta en px para indicar `CENTRADO`. |

---

## 5. Compilación y grabado en flash NAND (arranque autónomo)

### Paso 1 — Configuración previa en `led_detect.h` y CCS
- **Pasada 1 (prueba autónoma en banco):** `LED_VGA_ENABLE = 1`, `LED_DEBUG_OUT = 2` (o `0`).
- **Pasada 2 (imagen definitiva de vuelo):** `LED_VGA_ENABLE = 0`, `LED_DEBUG_OUT = 0`.
- **Nunca grabar en NAND con `LED_DEBUG_OUT = 1`** (`printf` por CIO bloquea la DSP sin CCS).
- En **CCS → Project Properties**:
  - **General → Output format:** `eabi (ELF)`.
  - **C6000 Linker → Advanced Options → Runtime Environment:** `--zero_init=on` (`--rom_model` ya está fijado en `vpif_lcd_loopback.cmd`).
- Hacer **Clean Project → Build Project** y comprobar en el `.map` que `L1P/L1D used = 0`, `.vecs` está alineado a `1024` en `L2` (`0x11800000`) y `.far` está en `DDR2` (`0xC0000000`).

### Paso 2 — Generar imagen AIS (`.bin`) con AISgen (`d800k008`)
- Cargar el `.cfg` oficial de la **C6748 LCDK** (`NAND`, `16-bit`, **PLL0 = 300 MHz** para que `SYSCLK2 = 150 MHz` mantenga exactos los baudios de UART1/UART2 y el reloj VGA).
- **Muy importante:** la C6748 LCDK monta **DDR2 a 150 MHz**, **no mDDR** (aunque en `C6748_LCDK.gel` la función se llame `Core_300MHz_mDDR_150MHz`). Verificar en AISgen que está configurada **DDR2** (NO `mDDR`).
- Seleccionar el `.out` recién compilado y pulsar **Generate AIS**. El `.bin` resultante debe pesar decenas o pocos cientos de KB (no ~3 MB).

### Paso 3 — Grabar la NAND por mini-USB `J3` y arrancar
Apagar siempre la placa y desconectar JTAG antes de mover **SW1** (Tabla 5 oficial TI `SPRUIL2A`, switches 1–4):

| Modo | SW1-1 | SW1-2 | SW1-3 | SW1-4 |
| :--- | :---: | :---: | :---: | :---: |
| **UART2** (flashear NAND con `sfh`) | `OFF` | `ON` | `OFF` | `ON` |
| **NAND 16-bit** (arranque autónomo) | `OFF` | `ON` | `ON` | `ON` |

1. Con SW1 en **UART2** y cualquier terminal serie cerrado:
   ```bat
   sfh_OMAP-L138.exe -targetType C6748_LCDK -flashType NAND -p COMx -erase
   sfh_OMAP-L138.exe -targetType C6748_LCDK -flashType NAND -p COMx -flash_noubl vpif_lcd_loopback.bin