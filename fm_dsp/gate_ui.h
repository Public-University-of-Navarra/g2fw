#pragma diag_suppress 1
/**
 * \file  gate_ui.h
 * \brief Empaquetado de trama $GATE (ESP32), formateo de depuracion y
 *        superposicion grafica VGA/OSD en RGB565.
 */
#ifndef GATE_UI_H_
#define GATE_UI_H_

#include "led_detect.h"

/* Tamano del buffer de texto de gate_debug_format (peor caso medido 349 B) */
#define GATE_DEBUG_MAX      512

int gate_build_frame(const led_result_t *res, uint16_t seq, char *out);

#if LED_VGA_ENABLE
void vga_draw_overlay(unsigned short *img, int w, int h, const led_result_t *res);
#endif

#if LED_DEBUG_OUT
int gate_debug_format(char *buf, const char *frame, int len, const led_result_t *res);
#endif

#endif /* GATE_UI_H_ */