/**
 * neopixel.h - Tira WS2812B por PWM + DMA (TIM4_CH1, un uint16_t por bit).
 *
 * Dos formas de usarla:
 *
 * 1) Bajo nivel (como antes):
 *      neo_init(&htim4, TIM_CHANNEL_1);
 *      neo_fill(255, 0, 0);  neo_show();
 *
 * 2) Efectos (la usa kiddi.c; no bloquea):
 *      neo_init(&htim4, TIM_CHANNEL_1);
 *      neo_fx(NEO_FX_RESPIRAR, 0, 60, 255, 4000);   // color azul, ciclo de 4 s
 *      ...
 *      neo_update();            // en cada vuelta del while(1)
 *      neo_fx_apagar();         // se apaga con fundido; luego queda en NEO_FX_OFF
 *
 * Con los efectos no uses neo_fill/neo_show a la vez: neo_update los pisaria.
 * El brillo global (neo_brightness) se aplica encima del efecto.
 */
#ifndef NEOPIXEL_H
#define NEOPIXEL_H
#include "main.h"

#define NEO_LEDS         12
#define NEO_T0           40     // 0,4 us  (periodo 125 ticks = 1,25 us a 100 MHz)
#define NEO_T1           80     // 0,8 us
#define NEO_RESET_SLOTS  240    // ~300 us en bajo

#define NEO_TIMEOUT_MS      10U   // un envio dura ~0,6 ms; si pasa de esto, el DMA fallo
#define NEO_FX_REFRESCO_MS  30U   // cada cuanto se redibuja un efecto
#define NEO_FX_RAMPA_MS     600U  // duracion del fundido de entrada y de salida

typedef enum {
    NEO_FX_OFF = 0,     // apagado
    NEO_FX_FIJO,        // color fijo
    NEO_FX_RESPIRAR,    // sube y baja suave (periodo_ms por ciclo)
    NEO_FX_PARPADEO     // encendido la mitad del periodo, apagado la otra mitad
} neo_fx_t;

void    neo_init(TIM_HandleTypeDef *htim, uint32_t channel);
void    neo_set(uint8_t i, uint8_t r, uint8_t g, uint8_t b);
void    neo_fill(uint8_t r, uint8_t g, uint8_t b);
void    neo_brightness(uint8_t b);      // 0-255
int     neo_show(void);                 // 0 ok, -1 ocupado, -2 error
uint8_t neo_busy(void);                 // 1 mientras el DMA transmite (se libera solo si falla)

/* ---- Efectos ---- */
void neo_fx(neo_fx_t modo, uint8_t r, uint8_t g, uint8_t b, uint16_t periodo_ms);
void neo_fx_apagar(void);               // fundido a negro y luego NEO_FX_OFF
void neo_update(void);                  // llamar en cada vuelta; redibuja cada NEO_FX_REFRESCO_MS
#endif
