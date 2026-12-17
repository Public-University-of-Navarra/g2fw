# Calibración de color con la sonda YCbCr (DSP C6748)

Guía rápida para medir el color real de los LEDs en cámara y fijar los umbrales
del detector (`led_detect.c`).

---

## 1. Cómo mide la sonda
- **Dónde apunta:** cuadrado blanco en el centro de la VGA (`led_probe_x = 320`, `led_probe_y = 240`), movible en vivo desde `WATCH`.
- **Qué calcula:** media de un bloque de **4×4 px** en YCbCr 4:2:2 (16 muestras de `Y`, 8 de `Cb` y 8 de `Cr`).
- **Dónde se lee:** barra inferior de la VGA (`SONDA Y:.. CB:.. CR:..`) y consola UART2 (`J3`).

---

## 2. Cómo tomar las 2 lecturas
Acércate hasta que el objetivo llene el cuadrado blanco (si es muy pequeño mezcla fondo).

1. **Lectura del LED:** apunta a un LED encendido y anota `Y`, `Cb`, `Cr` y calcula `Cr - Cb`.
   - *Nota:* si el LED satura a blanco en el centro, apunta al **halo/borde rojo**, no al núcleo blanco.
2. **Lectura del fondo:** apunta a lo más rojizo/conflictivo de la sala (piel, madera, ropa, pared) y anota `Y`, `Cb`, `Cr` y `Cr - Cb`.

---

## 3. Cómo calcular los 5 parámetros (con margen, NO copiar literal)

| Parámetro | Regla práctica | Qué hace |
| :--- | :--- | :--- |
| `led_cr_min` | `Cr_LED - 15` *(y > `Cr_fondo`)* | Nivel mínimo de rojo. |
| `led_crcb_min` | `(Cr - Cb)_LED - 15` *(y > `(Cr - Cb)_fondo`)* | Pureza del rojo frente al azul. |
| `led_cb_max` | `Cb_LED + 10` *(tope ~`142`)* | Bloquea rosas y magentas. |
| `led_y_min` | `Y_LED_débil - 15` *(mínimo `35–40`)* | Brillo mínimo (corta rojos apagados). |
| `led_hue_ratio` | `14` *(subir a `16–18` si entra piel/naranja)* | Filtro anti-piel / anti-naranja. |

---

## 4. Dónde meter los valores

### A) Probar en vivo (CCS → `WATCH`)
1. Añadir en `WATCH`: `led_y_min`, `led_cr_min`, `led_cb_max`, `led_crcb_min`, `led_hue_ratio`, `led_show_mask`, `led_roi_enable`.
2. Activar **modo máscara**: `led_roi_enable = 0` y `led_show_mask = 1` *(lo aceptado se pinta en **azul** en toda la pantalla)*.
3. Introducir los 5 valores y verificar de **cerca y de lejos** que solo los 4 LEDs salen azules.
4. Desactivar modo máscara: `led_show_mask = 0` y `led_roi_enable = 1`.

*(Los valores de `WATCH` se pierden al reiniciar).*

### B) Guardar definitivo (`led_detect.c`, necesario para NAND)
Copiar los 5 valores al principio de **`led_detect.c`**, guardar y compilar (`Build`):

```c
volatile int led_y_min       = 55;
volatile int led_cr_min      = 150;
volatile int led_cb_max      = 142;
volatile int led_crcb_min    = 36;
volatile int led_hue_ratio   = 14;