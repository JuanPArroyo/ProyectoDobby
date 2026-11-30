// neopixel.c
#include "neopixel.h"
#include <math.h>

static TIM_HandleTypeDef *tim;
static uint32_t chan;
static uint8_t  px[NEO_LEDS][3];                 // R, G, B
static uint8_t  bright = 64;                     // brillo limitado
static uint16_t buf[NEO_LEDS * 24 + NEO_RESET_SLOTS];
static volatile uint8_t busy = 0;
static uint32_t t_envio = 0;                     // instante del ultimo neo_show()

/* estado del motor de efectos */
static neo_fx_t fx_modo    = NEO_FX_OFF;
static uint8_t  fx_r, fx_g, fx_b;
static uint16_t fx_periodo = 1000;
static float    fx_env     = 0.0f;               // envolvente actual 0..255 (fundido)
static float    fx_env_obj = 0.0f;               // hacia donde va la envolvente
static uint8_t  fx_sucio   = 0;                  // 1 = hay que redibujar aunque este apagado

void neo_init(TIM_HandleTypeDef *htim, uint32_t channel)
{
    tim = htim;
    chan = channel;
    fx_modo = NEO_FX_OFF;
    fx_env = fx_env_obj = 0.0f;
    fx_sucio = 1;                                // el primer neo_update apaga todos los LEDs
}

void neo_brightness(uint8_t b) { bright = b; }

/* Si el DMA no avisa fin en NEO_TIMEOUT_MS, se corta y se libera: asi un fallo
 * puntual no deja la tira congelada para siempre. */
uint8_t neo_busy(void)
{
    if (busy && (HAL_GetTick() - t_envio) > NEO_TIMEOUT_MS) {
        HAL_TIM_PWM_Stop_DMA(tim, chan);
        busy = 0;
    }
    return busy;
}

void neo_set(uint8_t i, uint8_t r, uint8_t g, uint8_t b)
{
    if (i < NEO_LEDS) { px[i][0] = r; px[i][1] = g; px[i][2] = b; }
}

void neo_fill(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint8_t i = 0; i < NEO_LEDS; i++) neo_set(i, r, g, b);
}

int neo_show(void)
{
    if (tim == NULL) return -2;
    if (neo_busy()) return -1;
    uint32_t k = 0;
    for (int i = 0; i < NEO_LEDS; i++) {
        uint32_t r = (px[i][0] * bright) / 255;
        uint32_t g = (px[i][1] * bright) / 255;
        uint32_t b = (px[i][2] * bright) / 255;
        uint32_t grb = (g << 16) | (r << 8) | b;           // el WS2812B usa orden GRB
        for (int bit = 23; bit >= 0; bit--)
            buf[k++] = (grb & (1UL << bit)) ? NEO_T1 : NEO_T0;
    }
    while (k < (sizeof(buf) / sizeof(buf[0]))) buf[k++] = 0;   // reset

    busy = 1;
    t_envio = HAL_GetTick();
    if (HAL_TIM_PWM_Start_DMA(tim, chan, (uint32_t *)buf, k) != HAL_OK) {
        busy = 0;
        return -2;
    }
    return 0;
}

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == tim) {
        HAL_TIM_PWM_Stop_DMA(htim, chan);
        busy = 0;
    }
}

/* ---- Efectos --------------------------------------------------------------- */
void neo_fx(neo_fx_t modo, uint8_t r, uint8_t g, uint8_t b, uint16_t periodo_ms)
{
    fx_modo    = modo;
    fx_r = r; fx_g = g; fx_b = b;
    fx_periodo = (periodo_ms == 0U) ? 1000U : periodo_ms;
    fx_env_obj = (modo == NEO_FX_OFF) ? 0.0f : 255.0f;     // entra con fundido
    fx_sucio   = 1;
}

void neo_fx_apagar(void)
{
    fx_env_obj = 0.0f;                                     // sale con fundido
    fx_sucio   = 1;
}

void neo_update(void)
{
    static uint32_t t = 0;
    uint32_t now = HAL_GetTick();

    if (tim == NULL) return;
    if ((now - t) < NEO_FX_REFRESCO_MS) return;
    if (neo_busy()) return;                      // el envio anterior aun no termina

    uint32_t dt = now - t;
    t = now;
    if (dt > 100U) dt = NEO_FX_REFRESCO_MS;      // primera llamada o vuelta muy lenta

    /* 1) fundido: acerca la envolvente a su objetivo */
    float paso = 255.0f * (float)dt / (float)NEO_FX_RAMPA_MS;
    if (fx_env < fx_env_obj)      { fx_env += paso; if (fx_env > fx_env_obj) fx_env = fx_env_obj; }
    else if (fx_env > fx_env_obj) { fx_env -= paso; if (fx_env < fx_env_obj) fx_env = fx_env_obj; }

    /* 2) apagado: se dibuja un solo cuadro negro y se deja de enviar */
    if (fx_modo == NEO_FX_OFF || (fx_env <= 0.0f && fx_env_obj <= 0.0f)) {
        fx_modo = NEO_FX_OFF;
        if (fx_sucio) {
            neo_fill(0, 0, 0);
            if (neo_show() == 0) fx_sucio = 0;
        }
        return;
    }

    /* 3) forma del efecto: factor 0..1 */
    float f = 1.0f;
    if (fx_modo == NEO_FX_RESPIRAR) {
        float fase = (float)(now % fx_periodo) / (float)fx_periodo;
        f = 0.12f + 0.88f * 0.5f * (1.0f - cosf(6.2831853f * fase));   // nunca llega a negro
    } else if (fx_modo == NEO_FX_PARPADEO) {
        f = ((now % fx_periodo) < (uint32_t)(fx_periodo / 2U)) ? 1.0f : 0.0f;
    }

    float nivel = f * fx_env / 255.0f;
    neo_fill((uint8_t)(fx_r * nivel), (uint8_t)(fx_g * nivel), (uint8_t)(fx_b * nivel));
    neo_show();
    fx_sucio = 1;                                // mientras haya luz hay que seguir redibujando
}
