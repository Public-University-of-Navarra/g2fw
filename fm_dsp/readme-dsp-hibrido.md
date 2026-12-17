# Firmware DSP TMS320C6748 LCDK — Versión híbrida G2 (`fm-dsp-pruebas-v2`)

Documentación técnica de la versión híbrida del sistema de visión para la
detección del marco de 4 LEDs rojos en YCbCr 4:2:2, con salida VGA y OSD, enlace
`$GATE` + `DSP_SYNC` hacia el ESP32 y arranque autónomo desde la flash NAND.

---

## 1. Arquitectura de archivos

| Archivo | Función principal | Origen en el híbrido |
| :--- | :--- | :--- |
| `led_detect.h` | Macros globales de compilación (UART, VGA, depuración, NTSC/PAL, trama binaria/ASCII), estructuras `led_t` / `led_result_t` (con telemetría y contadores de errores) y declaración de los parámetros calibrables. | Fusión de ambas versiones + telemetría de diagnóstico. |
| `led_detect.c` | Filtro de color YCbCr croma-primero, agrupación por tramos horizontales, ROI predictiva, validación geométrica de 4 LEDs con perspectiva, medida `w`/`h` por aristas y sonda de color para calibrar. | Núcleo de perspectiva (`sin²θ`, diagonales, tamaño) + endurecimiento, orden canónico, `w`/`h` por aristas y sonda. |
| `vpif_lcd_loopback_LEDS.c` | Inicialización de hardware (PSC, caché L1, arbitraje DDR2, TVP5147 por I2C0, VPIF, LCDC, UART1/UART2, GPIO `DSP_SYNC`), ISRs, bucle principal, recuperación de VGA/captura y depuración sin esperas. | Base funcional + caché e intercambio atómico VGA + robustez frente a cuelgues. |
| `gate_ui.c` | Empaquetado `$GATE` (binaria 14 B o ASCII 36 B), formato de depuración y dibujo VGA/OSD en RGB565 (barra superior, barra de calibración inferior). | Base funcional + OSD de calibración y contadores. |
| `gate_ui.h` | API pública de `gate_ui.c` y tamaño del buffer de depuración (`GATE_DEBUG_MAX`). | Mínimo cambio. |
| `vpif_lcd_loopback.cmd` | Mapa de memoria (L2 `0x11800000`, DDR2 `0xC0000000`), `.text:fast` en L2 y `--rom_model` para AIS/NAND. | `--rom_model` integrado; conversión RGB en L2 nombrada explícitamente. |
| `LEEME_NAND.md` | Lista corta de comprobación para grabar la NAND. | Resumen de la sección 5. |

---

## 2. Flujo de ejecución en tiempo real

Por cada fotograma capturado por el decodificador analógico **TVP5147** vía **VPIF**:

1. **`VPIFIsr` (INT5):**
   - Si la CPU sigue procesando el frame anterior (`!processed`), incrementa `led_res.dropped` y descarta el frame sin tocar el buffer en uso.
   - Si la CPU está libre, sube `DSP_SYNC` (`GP8[12]` / `J15.16`), programa la siguiente dirección DMA de captura, publica `videoTopY` / `videoTopC` y activa `captured = 1`.
   - Es muy corta (unos pocos µs, no medido): no hace operaciones de caché dentro de la ISR.
2. **Espera de la siguiente imagen (bucle principal):** mientras no llega imagen se vacía la cola de depuración por UART2. Si pasa **1 s** sin imágenes se rearranca la captura VPIF (también en vuelo) y, con depuración, se avisa por el monitor serie.
3. **`FrameProcess()`:**
   - **Invalidación de caché:** `CacheInv` sobre `videoTopY` y `videoTopC` antes de leer los datos que acaba de escribir el DMA.
   - **Vigilante VGA:** si tras un cambio de buffer el LCDC no confirma sus dos fines de frame en 0,5 s, se rearranca el LCDC (`vga` en los contadores).
   - **Detección (`led_detect`, en L2):** sonda de color, segmentación del rojo en YCbCr 4:2:2 (campo único por defecto, `ystep = 2`, y solo dentro de la ROI si el marco se vio en el frame anterior), agrupación de tramos, filtrado de manchas y elección de la mejor cuarteta.
   - **Camino crítico hacia el ESP32:** construye la trama `$GATE` (14 bytes binarios `A5 5A … XOR` por defecto), la envía por **UART1** (`J15.19`, 115200 8N1) esperando `UART_LSR_TEMT` y baja `DSP_SYNC`. El tiempo desde el inicio del frame hasta aquí queda en `t_detect_us`.
   - **Salida VGA opcional (`LED_VGA_ENABLE = 1`):** cada `led_vga_every` frames, y solo si el LCDC ya confirmó el cambio anterior (`updated == 3`), convierte YCbCr → RGB565, dibuja cajas, marco, cruces y las barras OSD, vuelca la caché y entrega el buffer a `LCDIsr` (INT6). Va fuera del camino crítico.
   - **Depuración (`LED_DEBUG_OUT = 2`):** cada `led_print_every` frames formatea la telemetría y la **encola** (no espera a la UART). Se envía por **UART2** (mini-USB `J3`, 115200 8N1) en el tiempo libre.
4. **`LCDIsr` (INT6):** en cada fin de frame del LCDC reprograma el descriptor DMA con el buffer que toca mostrar. Si el LCDC avisa de FIFO vacía o pérdida de sincronismo, lo cuenta (`lcd`) y rearranca el raster.

---

## 3. Cambios introducidos y justificación técnica

### 3.1. Estabilidad de la imagen VGA (`vpif_lcd_loopback_LEDS.c`, versión de Mark)

Se corrigen tres puntos de software **sin modificar `SetUpLCD()` ni los registros que ya funcionaban**:

1. **`CacheInv` sacado de `VPIFIsr` y llevado a `FrameProcess()`:**
   - *Antes:* `VPIFIsr` invalidaba varios cientos de KB de caché L1D dentro de la interrupción, con las interrupciones desactivadas, y podía retrasar a `LCDIsr`. Invalidaba el buffer que se entregaba al DMA (estrategia válida, es la del ejemplo de TI), pero con un coste alto dentro de la ISR.
   - *Ahora:* se invalidan los cuatro buffers una vez en `main()` antes de activar VPIF, y en cada frame se invalidan `videoTopY`/`videoTopC` al inicio de `FrameProcess()`. `VPIFIsr` es corta y la CPU nunca lee líneas de caché obsoletas.
2. **Intercambio atómico del doble buffer VGA:**
   - *Antes:* `display_buff_1` no era `volatile` y `display_buff_1`, `changed` y `updated` se modificaban en `FrameProcess()` sin protección frente a `LCDIsr`.
   - *Ahora:* `display_buff_1` es `volatile`; el cambio se hace entre `IntDisable/IntEnable(C674X_MASK_INT6)`; y `LCDIsr` limpia `changed = 0u` cuando los dos descriptores DMA (`EOF0` y `EOF1`) se han actualizado (`updated == 3u`).
3. **Cabecera de paleta RGB565 (`0x4000u`):** en modo 16 bpp `RASTER_PALETTE_DATA` el LCDC lee 32 bytes de cabecera al principio del framebuffer, cuyo primer `uint16_t` debe valer `0x4000u`. Se reescribe antes de `CacheWBInv`. Es una medida preventiva: el dibujo del OSD recorta a la zona de imagen y no llega a escribir en la cabecera.

### 3.2. Robustez frente a cuelgues de imagen (nuevo)

Con los cambios de 3.1 la imagen todavía se quedaba colgada a ratos. La causa más probable no está en el reparto del programa entre L2 y DDR2 (ver 3.5) sino en el **reparto del bus de la DDR2**: VPIF escribe, el LCDC lee unos 37 MB/s sin parar y la CPU lee y escribe a ráfagas. Si una petición del LCDC espera demasiado, su FIFO se vacía (*underflow*) y la imagen se desplaza, se parte o deja de refrescarse.

| Cambio | Qué hace | Por qué |
| :--- | :--- | :--- |
| `PBBPR = 0x20` en `main()` | El controlador DDR2 sube la prioridad de la petición más antigua tras 32 transferencias (por defecto 255), así que ninguna espera mucho. | Es el ajuste que usa Linux para esta misma placa (LCDK, da850), junto con el LCDC a prioridad máxima, que ya teníamos. |
| Interrupciones de error del LCDC | Se activan las de FIFO vacía (bit 6) y pérdida de sincronismo (bit 5) de `RASTER_CTRL`. `LCDIsr` las cuenta y rearranca el raster. | Sin rearranque, tras un *underflow* la imagen se queda desplazada. Es el tratamiento del driver `da8xx-fb` de Linux. `lcd_auto_recover = 0` solo cuenta, sin rearrancar. |
| Vigilante de VGA | Si `updated` no llega a 3 en 0,5 s, `LcdRestart()` reprograma ambos descriptores y rearranca el LCDC. | Antes, si se perdían fines de frame, la VGA se quedaba congelada para siempre mientras la detección seguía. |
| Rearranque de VPIF | Tras 1 s sin interrupciones de captura se deshabilita y rehabilita el canal 0. | Antes, en vuelo (`LED_DEBUG_OUT = 0`), el bucle `while (!captured);` esperaba para siempre. |
| Depuración sin esperas | `DebugText` encola en un buffer circular de 2 KB y `DebugPump()` mete hasta 16 bytes en la FIFO de UART2 cuando está vacía. | Antes cada mensaje (~200 caracteres) paraba la DSP unos **17 ms** una vez por segundo: sumado a la detección, puede pasar de 33 ms y perder un frame. Además, con `led_vga_every = 1` casi nunca se imprimía; ahora se imprime siempre. |

**Diagnóstico con los contadores** (barra inferior de la VGA y tercera línea de la depuración):

| Síntoma | Contador / dato | Causa | Qué hacer |
| :--- | :--- | :--- | :--- |
| Imagen desplazada o partida un instante | `LCD` sube | FIFO del LCDC vacía | Ya se recupera sola. Si sube muy deprisa y parpadea: `led_vga_every = 3`, `led_show_mask = 0`; si empeora, `lcd_auto_recover = 0` y avisar. |
| VGA congelada pero la depuración sigue y `cam ≈ 29.9` | `VGA` sube | El LCDC dejó de confirmar fines de frame | Ya se recupera sola en 0,5 s. |
| Se congela todo y sale "Sin imagenes…" | `CAM` (`vpif`) sube, `cam` baja | Sin señal de cámara: alimentación, masa, RCA en `J9` | Revisar la alimentación de la cámara desde nuestra PCB y el cable. |
| Fondo con rayas o sin color, pero el OSD nítido | — | Señal analógica | Cámara/cable, no el código. |
| Imagen a saltos | `drop` sube, `dsp` < 29.9, `tot` > 33000 us | El frame tarda más de 33 ms | Bajar carga: `led_vga_every = 3`, `led_show_mask = 0`, `led_field_only = 1`, `led_roi_enable = 1`. |

Con todo a cero (`LCD:0 VGA:0 CAM:0` en verde) y `cam` y `dsp` cerca de 29.9 fps, la imagen funciona correctamente.

### 3.3. Validación geométrica híbrida con perspectiva (`led_detect.c` / `led_detect.h`)

En vuelo, el marco rectangular no siempre se proyecta como un rectángulo:
- Si el dron se acerca **de lado (yaw)** y nivelado, los lados izquierdo y derecho siguen paralelos y los de arriba y abajo fugan: **trapecio isósceles**.
- Si se acerca **desde abajo o arriba (pitch)** y centrado, siguen paralelos arriba y abajo y fugan los laterales.

El híbrido usa la formulación proyectiva (no pierde la puerta en vistas oblicuas) más controles de calidad contra falsos positivos:

1. **Orden canónico horario (`led_sort_cyclic`):** ordena los 4 puntos alrededor de su centroide y deja siempre `led[0]` = superior-izquierda, `led[1]` = superior-derecha, `led[2]` = inferior-derecha y `led[3]` = inferior-izquierda.
2. **Tamaño parecido de los 4 LEDs (`led_size_ratio = 4`):** rechaza cuartetas donde el LED mayor tenga más de 4 veces los píxeles del menor. Absorbe la diferencia de tamaño por perspectiva (el área varía con el cuadrado de la distancia) y elimina 3 LEDs + un reflejo grande.
3. **Paralelismo de lados opuestos con la FPU (`led_par_tol = 67`, `led_par2_tol = -1`):**
   $$\sin^2\theta_{02} = \frac{(\vec{e}_0 \times \vec{e}_2)^2}{|\vec{e}_0|^2 |\vec{e}_2|^2}, \qquad \sin^2\theta_{13} = \frac{(\vec{e}_1 \times \vec{e}_3)^2}{|\vec{e}_1|^2 |\vec{e}_3|^2}$$
   - Exige que el par mejor alineado cumpla $\min(\sin^2\theta_{02}, \sin^2\theta_{13}) \cdot 1000 \le$ `led_par_tol` (`67` ⇒ θ ≤ 15°).
   - **Modo estricto opcional:** `led_par2_tol = 67` (15°) o `117` (20°) exige además el segundo par, para pruebas de banco frontales. Se cambia en CCS → *Expressions* sin recompilar.
4. **Diagonales iguales (`led_diag_tol = 200`):** en un rectángulo o trapecio simétrico casi coinciden; en un rombo difieren mucho (`diag_err ≈ 1000·|cos α|`). Descarta paralelogramos torcidos sin perder trapecios.
5. **Endurecimiento sin perder yaw de 60°:** lados opuestos ≤ 2,23:1 (`5×` al cuadrado); aspecto ancho/alto ≤ 3:1 (`9×`); lado mínimo `led_min_side_px = 10`; cruce de diagonales `mid_sq ≤ diag_sum/4`; puntuación con `par_pen = pmin·2000` y `size_pen` (120); `LED_MAX_CANDS = 10` (hasta 210 cuartetas); parámetros `volatile` copiados una vez por frame; bordes de la ROI acotados.
6. **`w` y `h` por aristas (`led_wh_edges = 1`, nuevo):** `w` es la media de las aristas superior e inferior y `h` la de izquierda y derecha (se toma como `w` la pareja más horizontal). Antes eran la caja alineada con la pantalla, que crece al alabear el dron (a 25°, 200×150 pasaba a 245×221) y haría creer al ESP32 que la puerta está más cerca. Probado: 200×150 se mantiene entre 0° y 40° de giro. A 45° exactos ancho y alto son indistinguibles. `led_wh_edges = 0` vuelve al cálculo anterior. **Afecta a la estimación de distancia del ESP32, no a `cx`/`cy`.**

### 3.4. OSD VGA (`gate_ui.c`) y linker (`vpif_lcd_loopback.cmd`)

- **Barra superior:** el texto de comando empieza en `x = 280`; la cadena más larga (`"IR:IZQUIERDA X:-320 Y:-240"`, 312 px) acaba en `x = 592 ≤ 640`.
- **Barra inferior de calibración (nuevo, `led_probe_enable = 1`):** `SONDA Y:… CB:… CR:…` con el color medido dentro del cuadrado blanco, y `LCD:… VGA:… CAM:…` (verde si todo es 0, amarillo si hubo algún rearranque).
- **`vpif_lcd_loopback.cmd`:**
  - `--rom_model` en el propio script, para no olvidarlo al generar la imagen de la NAND.
  - En **L2** (`0x11800000`): `.vecs` (alineado a 1024 B), `.stack` (8 KB), `led_detect.obj(.text)` y la conversión RGB565. Esta última está en la subsección `.text:intrinsic` (`#pragma CODE_SECTION` en `cbcr422sp_to_rgb565_dsp.c`), y ahora se nombra explícitamente para asegurar que acaba en L2.
  - `.far > DDR2` sin `fill = 0x0`, para que la imagen AIS ocupe decenas o cientos de KB y no ~3 MB (requiere **EABI**, que el proyecto ya usa, con `--zero_init=on`, que viene activado por defecto).

### 3.5. ¿Se cuelga por el reparto de memoria entre L2 y DDR2?

No es lo más probable. Lo que hay en cada sitio es razonable:

- **L2 (256 KB, SRAM interna):** vectores, pila y el código caliente (detección y conversión RGB). Ocupa una parte pequeña.
- **DDR2:** el resto del código y los datos, que pasan por las cachés L1P y L1D de 32 KB, y los **buffers de vídeo**: 4 de captura (Y y C) de 351 KB y 2 RGB de 614 KB, unos **2,6 MB**. No caben en L2 y tienen que estar en DDR2.

El tráfico medio por la DDR2 (VPIF ~21 MB/s, LCDC ~37 MB/s, CPU ~30 MB/s) está muy por debajo de lo que da la DDR2 a 150 MHz. El problema son los **picos de latencia** cuando coinciden las ráfagas de la CPU con las lecturas del LCDC, y eso se arregla con el arbitraje (`PBBPR`) y la recuperación de 3.2. Mover más código a L2 apenas cambiaría el tráfico de la DDR2.

Para comprobar el reparto real: abrir el `.map` tras compilar y verificar que `.vecs`, `.stack` y `.text:fast` están en `0x118xxxxx` y los buffers (`.far`) en `0xC0xxxxxx`.

---

## 4. Parámetros calibrables y guía de ajuste

Todos son variables `volatile` globales: se pueden cambiar en vivo en **CCS → Expressions** sin recompilar. Los cambios en *Expressions* se pierden al reiniciar: cuando un valor funcione, hay que escribirlo en `led_detect.c` antes de grabar la NAND.

### 4.1. Cómo se calibra el color (con la sonda)

1. Compilar con `LED_VGA_ENABLE = 1` y `LED_DEBUG_OUT = 2` y ejecutar desde CCS con el monitor VGA conectado.
2. Colocar la puerta a la distancia de trabajo y apuntar la cámara para que **un LED quede dentro del cuadrado blanco** del centro. También se puede mover la sonda con `led_probe_x` / `led_probe_y` (posición de cada LED en `led_res.led[k].x` / `.y`).
3. Leer `SONDA Y CB CR` en la barra inferior (o en la tercera línea de la depuración). Anotar los valores de los 4 LEDs, del **centro** y del **borde** del LED, cerca y lejos.
4. Apuntar a lo rojo del fondo (pared, ropa, piel, madera) y anotar también.
5. Ajustar:
   - `led_cr_min` ≈ el Cr más bajo de los LEDs − 10, pero por encima del Cr del fondo.
   - `led_crcb_min` ≈ el (Cr − Cb) más bajo de los LEDs − 10.
   - `led_cb_max` ≈ el Cb más alto de los LEDs + 8, sin pasar de ~142 (por encima entra el magenta/rosa).
   - `led_y_min` ≈ el Y más bajo de los LEDs − 15 (no menos de 30).
   - `led_hue_ratio`: dejar en 14 salvo que se cuele naranja o piel (subir a 16).
6. Comprobar con `led_show_mask = 1`: los píxeles aceptados se pintan de azul. Los LEDs deben salir azules y el fondo no.

La sonda promedia 4×4 px: para medir un LED lejano y pequeño hay que acercarse, si no mezcla LED y fondo.

### 4.2. Tabla de parámetros

**Color (filtro por píxel, en este orden):** se acepta un píxel si `Cr ≥ cr_min`, `Cb ≤ cb_max`, `Cr − Cb ≥ crcb_min`, pasa el filtro de tono y `Y ≥ y_min`.

| Variable | Defecto | Qué controla | Subir si… / bajar si… |
| :--- | :---: | :--- | :--- |
| `led_y_min` | `55` | Brillo mínimo. | Subir (70–100) si entra fondo oscuro rojizo. Bajar (40) si los LEDs se ven oscuros. Un rojo puro tiene Y ≈ 80: no sirve para separar LED de ropa roja. |
| `led_cr_min` | `150` | Rojo mínimo (Cr). | Subir (165–185) si se cuela fondo rojo. Bajar (145) con LEDs saturados (núcleo blanco) o débiles. |
| `led_cb_max` | `142` | Azul máximo (Cb). | Bajar (135) si entra rosa/magenta. No subir de ~145. |
| `led_crcb_min` | `36` | Diferencia Cr − Cb (saturación del rojo). | Subir (50–90) contra fondo rojo apagado. Bajar (26–30) con LEDs saturados o débiles. |
| `led_hue_ratio` | `14` | Anti piel/naranja: `(Cr−128)·10 ≥ ratio·(128−Cb)`. | Subir (16) si entra piel o naranja. Bajar (12) solo si se pierde un LED anaranjado. |
| `led_chroma_swap` | `0` | `1` si Cb y Cr vienen intercambiados. | Si la sonda en un LED rojo da Cb alto y Cr bajo, poner `1`. |

**Tamaño de cada LED:**

| Variable | Defecto | Qué controla | Ajuste |
| :--- | :---: | :--- | :--- |
| `led_merge_px` | `12` | Distancia para unir trozos del mismo LED (px). | Subir (16) si un LED muy brillante sale como varios trozos. Bajar (8) si de lejos se juntan dos LEDs. |
| `led_min_pix` | `4` | Píxeles mínimos por LED (equivalentes a frame completo). | ≈ 1/3 del LED más pequeño (lejos), mínimo 2. |
| `led_max_pix` | `8000` | Píxeles máximos por LED (descarta paredes y caras). | ≈ 3 × el LED más grande (cerca). |
| `led_max_box` | `160` | Lado máximo de cada LED (px). | Subir (200) con LEDs muy brillantes y cerca. |

Los píxeles de cada LED se leen en `led_res.led[0..3].n`.

**Forma del marco:**

| Variable | Defecto | Qué controla | Ajuste |
| :--- | :---: | :--- | :--- |
| `led_par_tol` | `67` | Paralelismo del mejor par de lados opuestos (`sin²θ·1000`): `18` = 8°, `45` = 12°, `67` = 15°, `117` = 20°. `< 0` desactiva. | Bajar (45) contra falsos positivos; subir (117) si se pierde la puerta en vistas oblicuas. |
| `led_par2_tol` | `-1` | Paralelismo del segundo par. `-1` = libre. | `67`–`117` solo en banco con la puerta de frente. |
| `led_diag_tol` | `200` | Diferencia máxima de diagonales (`×1000` de la suma). `< 0` desactiva. | Bajar (150) contra falsos positivos. |
| `led_size_ratio` | `4` | LED mayor ≤ N × LED menor. `≤ 0` desactiva. | Subir (6) si un LED satura y los otros no; bajar (3) contra reflejos. |
| `led_min_side_px` | `10` | Separación mínima entre LEDs consecutivos (px). | Bajar (8) si la puerta se ve muy pequeña. |
| `led_wh_edges` | `1` | `1` = `w`/`h` por aristas; `0` = caja alineada. | Dejar en `1`. |

**Comando local, rendimiento y visualización:**

| Variable | Defecto | Qué controla |
| :--- | :---: | :--- |
| `led_deadband` | `20` | Zona muerta (px) para `CENTRADO` en el OSD/depuración (el ESP32 decide con su propia zona muerta). |
| `led_invert_x` / `led_invert_y` | `0` / `0` | Invierten el signo de `cx` / `cy` si la cámara va montada al revés. |
| `led_field_only` | `1` | `1` = solo filas pares (un campo): el doble de rápido y sin efecto peine al moverse. |
| `led_roi_enable` / `led_roi_margin` | `1` / `48` | Busca solo alrededor de la última puerta (margen en px). |
| `led_vga_every` | `2` | Refresca la VGA 1 de cada N frames (`0` = VGA en pausa). |
| `led_show_mask` | `0` | `1` = pinta de azul los píxeles aceptados. |
| `led_osd_enable` | `1` | Barras OSD superior e inferior. |
| `led_print_every` | `30` | Depuración cada N frames (30 = una vez por segundo). |
| `led_probe_enable` / `led_probe_x` / `led_probe_y` | `1` / `320` / `240` | Sonda de color y su posición. |
| `lcd_auto_recover` | `1` | Rearranque automático del LCDC ante errores (en `vpif_lcd_loopback_LEDS.c`). |

### 4.3. Perfiles recomendados (puntos de partida)

| Parámetro | Normal (defecto) | LED muy brillante / núcleo blanco | LED débil o lejos | Mucho rojo en el fondo |
| :--- | :---: | :---: | :---: | :---: |
| `led_y_min` | 55 | 55 | 40 | 55 |
| `led_cr_min` | 150 | **145** | **145** | **185** |
| `led_cb_max` | 142 | 142 | 142 | **135** |
| `led_crcb_min` | 36 | **26** | **30** | **90** |
| `led_hue_ratio` | 14 | 14 | 14 | **16** |
| `led_merge_px` | 12 | **16** | **10** | 12 |
| `led_min_pix` | 4 | 4 | **2** | **8** |
| `led_max_pix` | 8000 | **12000** | 8000 | 8000 |
| `led_max_box` | 160 | **200** | 160 | 160 |
| `led_size_ratio` | 4 | **6** | 4 | **3** |
| `led_min_side_px` | 10 | 10 | **8** | 10 |
| `led_diag_tol` | 200 | 200 | 200 | **150** |

**LED muy brillante (se ve blanco en el centro):** el sensor de la cámara satura y el centro del LED sale casi blanco (Cr cerca de 128): no es "rojo" para el filtro y solo se detecta el anillo rojizo de alrededor. El centroide del anillo sigue en el centro del LED, así que `cx`/`cy` no se estropean. El problema aparece si el anillo es fino o se rompe en trozos: el LED se pierde o sale partido. Por orden de preferencia:
1. **Arreglo físico (lo mejor):** bajar la corriente del LED (resistencia en serie mayor o PWM), poner un difusor (papel vegetal) o un filtro rojo delante, o no apuntar el LED directamente a la cámara.
2. **Perfil "LED muy brillante":** acepta el rosa casi blanco del borde del núcleo sin que entren naranja, piel ni magenta. Un blanco puro (Y > 220, Cr < 140) no se puede distinguir de una lámpara blanca, y no hay que intentarlo.

**Mucho rojo en el fondo:** con este perfil solo pasa el rojo muy saturado del centro de un LED bien encendido; se pierden los LEDs débiles. Si aun así se cuela algo (ropa roja muy saturada), la forma del marco es la que lo descarta: bajar `led_par_tol` a 45 y `led_diag_tol` a 150.

### 4.4. Referencia: Y/Cb/Cr teóricos

Valores teóricos (BT.601, rango de vídeo 16–235/16–240, que es lo que entrega el TVP5147) y si pasan cada perfil. **Son orientativos:** la cámara real cambia los colores, y los buenos son los que mida la sonda.

| Color (RGB) | Y | Cb | Cr | Normal | Brillante | Débil | Fondo rojo |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| LED rojo puro (255, 0, 0) | 81 | 90 | 240 | sí | sí | sí | sí |
| LED rojo en cámara (255, 40, 40) | 106 | 96 | 222 | sí | sí | sí | sí |
| LED saturando el sensor (255, 90, 90) | 136 | 104 | 200 | sí | sí | sí | sí |
| LED rojo lejano (150, 20, 20) | 67 | 109 | 185 | sí | sí | sí | no |
| LED rojo débil (120, 30, 30) | 65 | 115 | 168 | sí | sí | sí | no |
| Halo rosado (255, 120, 110) | 153 | 104 | 188 | sí | sí | sí | no |
| Núcleo casi blanco (255, 200, 195) | 201 | 118 | 153 | no | sí | sí | no |
| Núcleo rosa-blanco (255, 215, 210) | 210 | 120 | 146 | no | sí | no | no |
| Núcleo blanco (255, 235, 230) | 222 | 123 | 137 | no | no | no | no |
| Bombilla cálida (255, 200, 150) | 197 | 98 | 156 | no | no | no | no |
| Naranja (255, 128, 0) | 146 | 53 | 193 | no | no | no | no |
| Piel clara (224, 172, 140) | 174 | 106 | 153 | no | no | no | no |
| Piel en sombra (150, 90, 70) | 107 | 110 | 156 | sí | sí | sí | no |
| Ladrillo (170, 70, 50) | 100 | 104 | 173 | sí | sí | sí | no |
| Ropa roja (180, 30, 40) | 81 | 110 | 193 | sí | sí | sí | no |
| Rosa / magenta (230, 60, 160) | 121 | 147 | 196 | no | no | no | no |
| Rojo frambuesa (200, 20, 80) | 85 | 128 | 203 | sí | sí | sí | no |

### 4.5. Rendimiento: cómo leer la depuración

```
[GATE] f=1234  A5 5A 2A 00 01 0C 00 F9 FF C8 00 96 00 7F
       seq=42 found=1 cx=+12 cy=-7 w=200 h=150 cs=7F OK
       CENTRADO | cam=29.9 dsp=29.9 fps | det=4210us tot=15890us drop=0 roi=1
       sonda Y=96 Cb=104 Cr=201 | lcd=0 vga=0 vpif=0 perdidos=0
```

- `cam`: imágenes que llegan de la cámara (NTSC = 29,97). Si baja, el problema es la señal.
- `dsp`: imágenes procesadas. Si es menor que `cam`, se están perdiendo (`drop` sube).
- `det`: latencia hasta enviar la trama al ESP32. `tot`: todo el frame con VGA. `tot` tiene que quedar por debajo de 33 000 us.
- Los números de ejemplo son ilustrativos, no medidos en la placa.

---

## 5. Compilación y grabación en la flash NAND (arranque autónomo)

### Paso 1 — Configuración en `led_detect.h` y CCS
- **Pasada 1 (prueba autónoma en banco):** `LED_VGA_ENABLE = 1`, `LED_DEBUG_OUT = 2` (o `0`).
- **Pasada 2 (imagen definitiva de vuelo):** `LED_VGA_ENABLE = 0`, `LED_DEBUG_OUT = 0`.
- **Nunca grabar en la NAND con `LED_DEBUG_OUT = 1`** (`printf` por CIO bloquea la DSP sin CCS).
- Antes de grabar, copiar a `led_detect.c` los valores de *Expressions* que se hayan ajustado.
- En **CCS → Project Properties**:
  - **General → Output format:** `eabi (ELF)` (ya configurado).
  - **C6000 Linker → Runtime Environment:** `--rom_model` (ya está en `vpif_lcd_loopback.cmd`; no debe aparecer `--ram_model`/`-cr`) y `--zero_init=on`.
- **Clean Project → Build Project** y comprobar en el `.map` que `.vecs`, `.stack` y `.text:fast` están en L2 (`0x118xxxxx`) y `.far` en DDR2 (`0xC0xxxxxx`).

### Paso 2 — Generar la imagen AIS con AISgen (`d800k008`)
- `File → Load Configuration` → `LCDK_AISGen_Config.cfg` (procedimiento de clase): **NAND x16**, PLL0 a **300 MHz** (así `SYSCLK2 = 150 MHz` y los baudios de UART1/UART2 y el reloj VGA salen exactos) y **DDR2 a 150 MHz**.
- **Importante:** la LCDK lleva **DDR2**, no mDDR (aunque la función del GEL se llame `Core_300MHz_mDDR_150MHz`). Verificar en AISgen `Configure DDR2 = True` y `Use mDDR = False`.
- **DSP Application File** = el `.out` recién compilado; **AIS Output File** = `vpif_lcd_loopback_ais.bin`. No marcar *Specify Entrypoint*. Pulsar **Generate AIS**. El `.bin` debe ocupar decenas o pocos cientos de KB, no ~3 MB.

### Paso 3 — Grabar la NAND por el mini-USB `J3`
Apagar siempre la placa del todo antes de mover **SW1** (los pines de arranque solo se leen al encender, un *reset* no basta). Interruptores 1–4 (guía de la LCDK, SPRUIL2A):

| Modo | SW1-1 | SW1-2 | SW1-3 | SW1-4 |
| :--- | :---: | :---: | :---: | :---: |
| **UART2** (grabar la NAND con `sfh`) | `OFF` | `ON` | `OFF` | `ON` |
| **NAND 16 bits** (arranque autónomo) | `OFF` | `ON` | `ON` | `ON` |

1. Placa apagada, SW1 en **UART2**, mini-USB `J3` al PC. Mirar el puerto en *Administrador de dispositivos → Puertos COM* (por ejemplo `COM7`). **Cerrar cualquier monitor serie** que use ese puerto.
2. Borrar la NAND (recomendado la primera vez):
   ```bat
   sfh_OMAP-L138.exe -targetType C6748_LCDK -flashType NAND -p COM7 -erase
   ```
   Cuando aparezca `Waiting for BOOTME...`, **encender la placa** (o pulsar *reset* si ya arrancó en modo UART2). Esperar a que termine sin errores.
3. Grabar la aplicación:
   ```bat
   sfh_OMAP-L138.exe -targetType C6748_LCDK -flashType NAND -p COM7 -flash_noubl vpif_lcd_loopback_ais.bin
   ```
   De nuevo, con `Waiting for BOOTME...` pulsar *reset* o apagar y encender. Esperar a `Flash successfully programmed` sin quitar la alimentación.
4. **Apagar** la placa del todo y poner SW1 en **NAND** (`OFF ON ON ON`).
5. Desconectar el JTAG (XDS100v2) y encender **solo con la alimentación**.
6. Comprobar:
   - Con `LED_DEBUG_OUT = 2`, abrir el monitor serie en `J3` a 115200 8N1: debe salir `[DSP] fm-dsp-v2 hibrido arrancada. CPU 300 MHz. UART1->ESP32 a 115200 baudios, trama $GATE binaria de 14 bytes.` y, con la cámara conectada, las líneas `[GATE]` una vez por segundo.
   - Con `LED_VGA_ENABLE = 1`, imagen en el monitor VGA con la barra `LCD:0 VGA:0 CAM:0`.
   - Con el ESP32 conectado, tramas `A5 5A …` en su UART1 a 30 Hz.

### Si no arranca desde la NAND
1. SW1 correcto (`OFF ON ON ON`) y apagado/encendido completo después de cambiarlo.
2. `--rom_model` (no `--ram_model`/`-cr`): mirar en el `.map` que hay `.cinit`.
3. Configuración AISgen de la **LCDK** (no la del EVM de OMAP-L138), con DDR2 y no mDDR.
4. `LED_DEBUG_OUT` distinto de `1`.
5. Si sale el mensaje de arranque pero no las líneas `[GATE]`, sale `Sin imagenes de la camara…`: revisar la alimentación de la cámara y el RCA en `J9`.
6. Cargar un programa desde CCS no borra la NAND: va a RAM y al apagar y encender vuelve a arrancar lo grabado.
