/**
 * kiddi.c - Comportamiento de KIDDI32.
 *
 * Reglas de este archivo:
 *  - Nada bloquea: todo se hace con HAL_GetTick() y los xxx_update() de cada driver.
 *  - Los drivers no se conocen entre sí: aquí se decide quién habla con quién.
 *  - Los números (tiempos, colores, umbrales) viven en kiddi_cfg.h.
 *
 * Salida por Bluetooth (JSON, para Node-RED):
 *   telemetría : {"estado":..,"llanto":..,"risa":..,"temp":..,"hum":..,"calidad":..,"manual":..}
 *   eventos    : {"evt":"..","msg":".."}
 *
 * Jerarquía estricta del NeoPixel:
 *   1) Rojo     alerta ambiental
 *   2) Amarillo llanto / consuelo
 *   3) Rosado   risa
 *   4) Azul     estado normal
 */
#include "kiddi.h"
#include "kiddi_cfg.h"

#include <stdio.h>
#include <string.h>

#include "adc_x.h"
#include "uart.h"
#include "servos.h"
#include "inmp441.h"
#include "dht22.h"
#include "mq135.h"
#include "dfplayer.h"
#include "neopixel.h"

extern I2S_HandleTypeDef  hi2s1;
extern TIM_HandleTypeDef  htim4;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
#define BT  huart2

/* ---------------------------------------------------------------------------
 * Estado general
 * ------------------------------------------------------------------------- */
typedef enum { C_MUSICA, C_ESCUCHA } fase_t;

static kiddi_estado_t s_estado = KIDDI_ARRANQUE;
static uint32_t s_t_estado = 0;
static uint8_t  s_manual = 0;
static uint8_t  s_noche  = 0;
static uint8_t  s_alerta = 0;
static uint8_t  s_luz_man = 0;
static MQ135_t  s_mq;
static uint8_t  s_mic_listo_prev = 0;
static uint16_t s_pista = 0;
static uint32_t s_rx_err   = 0;
static uint32_t s_t_rx_err = 0;

static fase_t   s_fase = C_MUSICA;
static uint32_t s_t_fase = 0;
static uint8_t  s_ventana_lista = 0;
static uint8_t  s_escalado = 0;

/* modo demo: forzar CONSOLANDO durante KIDDI_DEMO_MS sin ventana de escucha */
static uint8_t  s_demo = 0;
static uint32_t s_demo_hasta = 0;

/* ---------------------------------------------------------------------------
 * Bluetooth
 * ------------------------------------------------------------------------- */
static void bt_enviar(const char *txt, uint16_t n)
{
#if KIDDI_TX_IT
    static uint8_t buf[KIDDI_TX_BUF];
    if (BT.gState != HAL_UART_STATE_READY) return;
    if (n > sizeof(buf)) n = sizeof(buf);
    memcpy(buf, txt, n);
    HAL_UART_Transmit_IT(&BT, buf, n);
#else
    uartx_write_buffer(&BT, (uint8_t *)txt, n);
    inmp441_discard();
#endif
}

static void evento(const char *tipo, const char *msg)
{
    char b[KIDDI_TX_BUF];
    int n = snprintf(b, sizeof(b), "{\"evt\":\"%s\",\"msg\":\"%s\"}\n", tipo, msg);
    if (n < 0 || n >= (int)sizeof(b)) return;
    bt_enviar(b, (uint16_t)n);
}

/* ---------------------------------------------------------------------------
 * Telemetría limpia (solo lo que consume Node-RED)
 * ------------------------------------------------------------------------- */
static void telemetria(uint32_t now)
{
    static uint32_t t = 0;
    if ((now - t) < KIDDI_TELEMETRIA_MS) return;
    t = now;

    const inmp441_estado_t *m = inmp441_estado();
    const dht22_info_t     *d = dht22_info();
    char b[KIDDI_TX_BUF];

    char temp[24] = "null", hum[24] = "null", cal[24] = "null";
    if (d->valido) {
        snprintf(temp, sizeof(temp), "%.1f", (double)d->temp_c);
        snprintf(hum,  sizeof(hum),  "%.1f", (double)d->hum_pct);
    }
    if (s_mq.listo) {
        snprintf(cal, sizeof(cal), "%.0f", (double)s_mq.calidad);
    }

    int n = snprintf(b, sizeof(b),
        "{\"estado\":%u,\"llanto\":%u,\"risa\":%u,"
        "\"temp\":%s,\"hum\":%s,\"calidad\":%s,\"manual\":%u}\n",
        (unsigned)s_estado,
        (unsigned)m->llanto,
        (unsigned)m->risa,
        temp, hum, cal,
        (unsigned)s_manual);
    if (n < 0 || n >= (int)sizeof(b)) return;
    bt_enviar(b, (uint16_t)n);
}

/* ---------------------------------------------------------------------------
 * Modo noche
 * ------------------------------------------------------------------------- */
static uint8_t vol_actual(void)
{
    return s_noche ? KIDDI_VOL_NOCHE : KIDDI_VOL_DIA;
}

static void aplicar_modo_noche(void)
{
    neo_brightness(s_noche ? KIDDI_BRILLO_NOCHE : KIDDI_BRILLO_DIA);
    if (!s_manual && s_estado == KIDDI_CONSOLANDO && s_fase == C_MUSICA)
        dfplayer_volumen_fade(vol_actual(), KIDDI_FADE_ENTRADA_MS);
}

/* ---------------------------------------------------------------------------
 * Servo
 * ------------------------------------------------------------------------- */
typedef enum { SV_SUELTO, SV_BALANCEO, SV_CENTRANDO, SV_SOLTANDO } sv_modo_t;

static sv_modo_t s_sv = SV_SUELTO;
static float     s_sv_ang = 0.0f;
static float     s_sv_dir = 1.0f;
static uint32_t  s_sv_t = 0;
static uint32_t  s_sv_t_suelta = 0;

static void servo_balancear(void)
{
    if (s_sv == SV_SUELTO || s_sv == SV_SOLTANDO) {
        s_sv_ang = 0.0f;
        s_sv_dir = 1.0f;
        SERVO_ANG(&SERVO1, 0.0f);
    }
    s_sv = SV_BALANCEO;
}

static void servo_parar(void)
{
    if (s_sv == SV_BALANCEO) s_sv = SV_CENTRANDO;
}

static void servo_update(void)
{
    uint32_t now = HAL_GetTick();
    if (s_sv == SV_SUELTO || (now - s_sv_t) < KIDDI_SERVO_PERIODO_MS) return;
    s_sv_t = now;

    float vel  = s_noche ? KIDDI_SERVO_VEL_NOCHE : KIDDI_SERVO_VEL_DIA;
    float amp  = s_noche ? KIDDI_SERVO_AMP_NOCHE : KIDDI_SERVO_AMP_DIA;
    float paso = vel * (float)KIDDI_SERVO_PERIODO_MS / 1000.0f;

    switch (s_sv) {
    case SV_BALANCEO:
        s_sv_ang += s_sv_dir * paso;
        if (s_sv_ang >= amp)       { s_sv_ang =  amp; s_sv_dir = -1.0f; }
        else if (s_sv_ang <= -amp) { s_sv_ang = -amp; s_sv_dir =  1.0f; }
        SERVO_ANG(&SERVO1, s_sv_ang);
        break;
    case SV_CENTRANDO:
        if (s_sv_ang > paso)       s_sv_ang -= paso;
        else if (s_sv_ang < -paso) s_sv_ang += paso;
        else { s_sv_ang = 0.0f; s_sv = SV_SOLTANDO; s_sv_t_suelta = now; }
        SERVO_ANG(&SERVO1, s_sv_ang);
        break;
    case SV_SOLTANDO:
        if ((now - s_sv_t_suelta) >= KIDDI_SERVO_ASENTAR_MS) {
            SERVO_MICRO(&SERVO1, 0.0f);
            s_sv = SV_SUELTO;
        }
        break;
    default:
        break;
    }
}

/* ---------------------------------------------------------------------------
 * NeoPixel - jerarquía estricta de color
 *   1) Rojo     alerta ambiental
 *   2) Amarillo llanto / consuelo
 *   3) Rosado   risa
 *   4) Azul     estado normal
 * ------------------------------------------------------------------------- */
typedef enum {
    NEO_APAGADO = 0,   /* sentinel inicial / invalidación */
    NEO_ALERTA,
    NEO_CONSOLANDO,
    NEO_RISA,
    NEO_VIGILANCIA
} neo_estado_t;

static neo_estado_t s_neo_est = NEO_APAGADO;

static void actualizar_color_neo(void)
{
    /* Manual (comando 'l') manda: no tocar el NeoPixel */
    if (s_luz_man) return;
    /* Arranque: respetar el color de boot puesto por kiddi_init() */
    if (s_estado == KIDDI_ARRANQUE) return;

    const inmp441_estado_t *m = inmp441_estado();
    neo_estado_t objetivo;

    if (s_alerta)                          objetivo = NEO_ALERTA;      /* 1. rojo     */
    else if (m->llanto)                    objetivo = NEO_CONSOLANDO;  /* 2. amarillo */
    else if (m->risa)                      objetivo = NEO_RISA;        /* 3. rosado   */
    else if (s_estado == KIDDI_CONSOLANDO) objetivo = NEO_CONSOLANDO;  /* 2. amarillo */
    else                                   objetivo = NEO_VIGILANCIA; /* 4. azul     */

    if (objetivo == s_neo_est) return;
    s_neo_est = objetivo;

    switch (objetivo) {
    case NEO_ALERTA:
        neo_fx(NEO_FX_PARPADEO, KIDDI_COLOR_ALERTA, 800);
        break;
    case NEO_CONSOLANDO:
        neo_fx(NEO_FX_RESPIRAR, KIDDI_COLOR_CONSUELO, 3000);
        break;
    case NEO_RISA:
        neo_fx(NEO_FX_RESPIRAR, KIDDI_COLOR_RISA, 2000);
        break;
    case NEO_VIGILANCIA:
        neo_fx(NEO_FX_RESPIRAR, KIDDI_COLOR_VIGILANCIA, 4000);
        break;
    default:
        neo_fx_apagar();
        break;
    }
}

/* ---------------------------------------------------------------------------
 * Alertas ambientales
 * ------------------------------------------------------------------------- */
static uint8_t evaluar_alertas(void)
{
    uint8_t a = 0;
    const dht22_info_t *d = dht22_info();

    if (d->valido) {
        if (d->temp_c  < KIDDI_TEMP_MIN || d->temp_c  > KIDDI_TEMP_MAX) a |= 1U;
        if (d->hum_pct < KIDDI_HUM_MIN  || d->hum_pct > KIDDI_HUM_MAX)  a |= 2U;
    }
    if (s_mq.listo && !s_mq.calibrando) {
        float lim = (s_alerta & 4U) ? (KIDDI_CALIDAD_MIN_PCT + KIDDI_CALIDAD_HIST_PCT) : KIDDI_CALIDAD_MIN_PCT;
        if (s_mq.calidad < lim) a |= 4U;
    } else {
        a |= (uint8_t)(s_alerta & 4U);
    }
    return a;
}

static void alertas_update(void)
{
    uint8_t a = evaluar_alertas();
    if (a == s_alerta) return;
    s_alerta = a;

    char msg[96];
    if (a) {
        snprintf(msg, sizeof(msg), "ambiente:%s%s%s",
                 (a & 1U) ? " temperatura" : "",
                 (a & 2U) ? " humedad" : "",
                 (a & 4U) ? " aire" : "");
    } else {
        snprintf(msg, sizeof(msg), "ambiente normal");
    }
    evento(a ? "alerta" : "alerta_fin", msg);

    /* El color lo decide actualizar_color_neo() en el próximo tick
       (jerarquía estricta: alerta > llanto/consuelo > risa > normal). */
}

/* ---------------------------------------------------------------------------
 * Máquina de estados
 * ------------------------------------------------------------------------- */
static uint16_t siguiente_pista(void)
{
    uint16_t p;
#if KIDDI_PISTAS_N <= 1
    p = 1;
#elif KIDDI_PISTAS_ALEATORIO
    if (s_pista == 0U) {
        p = (uint16_t)(1U + (HAL_GetTick() % KIDDI_PISTAS_N));
    } else {
        uint16_t salto = (uint16_t)(1U + (HAL_GetTick() % (KIDDI_PISTAS_N - 1U)));
        p = (uint16_t)(((s_pista - 1U + salto) % KIDDI_PISTAS_N) + 1U);
    }
#else
    p = (uint16_t)((s_pista % KIDDI_PISTAS_N) + 1U);
#endif
    s_pista = p;
    return p;
}

static void entrar(kiddi_estado_t e)
{
    uint32_t now = HAL_GetTick();
    s_estado   = e;
    s_t_estado = now;

    switch (e) {
    case KIDDI_VIGILANCIA:
        inmp441_reset_llanto();
        inmp441_discard();
        servo_parar();
        /* color: lo aplica actualizar_color_neo() en este mismo tick */
        evento("estado", "vigilancia");
        break;

    case KIDDI_CONSOLANDO:
        s_fase = C_MUSICA;
        s_t_fase = now;
        s_escalado = 0;
        servo_balancear();
        dfplayer_volumen(0);
        dfplayer_play_mp3(siguiente_pista());
        dfplayer_repetir(0);
        dfplayer_volumen_fade(vol_actual(), KIDDI_FADE_ENTRADA_MS);
        if (!s_demo) evento("llanto", "llanto detectado: consolando");
        break;

    case KIDDI_ENFRIAMIENTO:
        dfplayer_repetir(0);
        dfplayer_apagar_fade(KIDDI_FADE_SALIDA_MS);
        servo_parar();
        evento("estado", "calmado: enfriando");
        break;

    default:
        break;
    }
}

/* CONSOLANDO: música + ventana de escucha (o demo sin escucha) */
static void consolando(uint32_t now)
{
    const inmp441_estado_t *m = inmp441_estado();

    /* modo demo: música continua, sin ventana de escucha */
    if (s_demo) {
        if (!dfplayer_sonando())
            dfplayer_play_mp3(siguiente_pista());
        return;
    }

    if (s_fase == C_MUSICA) {
        if (!dfplayer_sonando())
            dfplayer_play_mp3(siguiente_pista());
        if (!s_escalado && (now - s_t_estado) >= KIDDI_ESCALA_MS) {
            s_escalado = 1;
            evento("aviso", "el llanto continua");
        }
        if ((now - s_t_fase) >= KIDDI_CONSUELO_MIN_MS) {
            s_fase = C_ESCUCHA;
            s_t_fase = now;
            s_ventana_lista = 0;
            dfplayer_volumen(0);
        }
        return;
    }

    if (!s_ventana_lista && (now - s_t_fase) >= KIDDI_ESCUCHA_SETTLE_MS) {
        inmp441_reset_llanto();
        inmp441_discard();
        s_ventana_lista = 1;
    }
    if ((now - s_t_fase) >= (KIDDI_ESCUCHA_SETTLE_MS + KIDDI_ESCUCHA_DURA_MS)) {
        if (m->llanto) {
            s_fase = C_MUSICA;
            s_t_fase = now;
            dfplayer_play_mp3(siguiente_pista());
            dfplayer_volumen_fade(vol_actual(), KIDDI_FADE_ENTRADA_MS);
        } else {
            entrar(KIDDI_ENFRIAMIENTO);
        }
    }
}

static void logica(uint32_t now)
{
    const inmp441_estado_t *m = inmp441_estado();

    /* modo demo tiene prioridad sobre la máquina de estados */
    if (s_demo) {
        if (now >= s_demo_hasta) {
            s_demo = 0;
            s_manual = 0;
            dfplayer_repetir(0);
            dfplayer_apagar_fade(KIDDI_FADE_SALIDA_MS);
            entrar(KIDDI_VIGILANCIA);
            evento("demo", "demo terminada: vigilancia");
            return;
        }
        if (s_estado != KIDDI_CONSOLANDO) entrar(KIDDI_CONSOLANDO);
        consolando(now);
        return;
    }

    switch (s_estado) {
    case KIDDI_ARRANQUE:
        if (dfplayer_listo() && m->listo) entrar(KIDDI_VIGILANCIA);
        break;
    case KIDDI_VIGILANCIA:
        if (m->llanto && (now - s_t_estado) >= KIDDI_REARME_MS) entrar(KIDDI_CONSOLANDO);
        break;
    case KIDDI_CONSOLANDO:
        consolando(now);
        break;
    case KIDDI_ENFRIAMIENTO:
        if (!dfplayer_fade_activo() || (now - s_t_estado) >= KIDDI_ENFRIAR_MAX_MS)
            entrar(KIDDI_VIGILANCIA);
        break;
    }
}

/* ---------------------------------------------------------------------------
 * Comandos por Bluetooth
 * ------------------------------------------------------------------------- */
static void pasar_a_manual(void)
{
    if (!s_manual) {
        s_manual = 1;
        evento("modo", "manual (A = automatico)");
    }
}

static void comandos(void)
{
    if (__HAL_UART_GET_FLAG(&BT, UART_FLAG_ORE) || __HAL_UART_GET_FLAG(&BT, UART_FLAG_FE) ||
        __HAL_UART_GET_FLAG(&BT, UART_FLAG_NE)) {
        s_rx_err++;
        s_t_rx_err = HAL_GetTick();
        __HAL_UART_CLEAR_OREFLAG(&BT);
    }
    if (!__HAL_UART_GET_FLAG(&BT, UART_FLAG_RXNE)) return;

    char c = (char)(BT.Instance->DR & 0xFFU);

    /* debounce de ruido: descarta bytes durante KIDDI_RX_RUIDO_MS tras un error */
    if (s_rx_err > 0U && (HAL_GetTick() - s_t_rx_err) < KIDDI_RX_RUIDO_MS) {
        return;
    }
    if (c == '\r' || c == '\n' || c == ' ') return;

    char ack[24];
    if ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '+' || c == '-' || c == '?')
        snprintf(ack, sizeof(ack), "recibido %c", c);
    else
        snprintf(ack, sizeof(ack), "recibido 0x%02X", (unsigned)(uint8_t)c);
    evento("rx", ack);

    if (s_estado == KIDDI_ARRANQUE) {
        evento("aviso", "comando ignorado: el robot aun esta en arranque");
        return;
    }

    /* cualquier comando manual cancela el demo (excepto 'd' que lo reinicia) */
    if (s_demo && c != 'd' && c != 'A') {
        s_demo = 0;
        s_manual = 0;
        dfplayer_repetir(0);
        dfplayer_apagar_fade(KIDDI_FADE_SALIDA_MS);
        entrar(KIDDI_VIGILANCIA);
    }

    switch (c) {
    case 'A':
        s_demo = 0;
        s_manual = 0;
        dfplayer_repetir(0);
        dfplayer_apagar_fade(KIDDI_FADE_SALIDA_MS);
        entrar(KIDDI_VIGILANCIA);
        evento("modo", "automatico");
        break;

    case 'M':
        s_manual = 1;
        evento("modo", "manual");
        break;

    case 'd': {
        /* modo demo: CONSOLANDO forzado durante KIDDI_DEMO_MS, sin detector */
        s_demo = 1;
        s_demo_hasta = HAL_GetTick() + KIDDI_DEMO_MS;
        entrar(KIDDI_CONSOLANDO);
        evento("demo", "modo demo: consolando 200 s (A = automatico)");
        break;
    }

    case 'N':
        s_noche = !s_noche;
        aplicar_modo_noche();
        evento("modo", s_noche ? "noche ON" : "noche OFF");
        break;

    case 'p': pasar_a_manual(); dfplayer_pausa();      break;
    case 'r': pasar_a_manual(); dfplayer_reanuda();    break;
    case 'n': pasar_a_manual(); dfplayer_siguiente();  break;
    case 'b': pasar_a_manual(); dfplayer_anterior();   break;

    case '+':
        pasar_a_manual();
        if (dfplayer_volumen_actual() < 30U) dfplayer_volumen((uint8_t)(dfplayer_volumen_actual() + 1U));
        break;
    case '-':
        pasar_a_manual();
        if (dfplayer_volumen_actual() > 0U)  dfplayer_volumen((uint8_t)(dfplayer_volumen_actual() - 1U));
        break;

    case 's':
        pasar_a_manual();
        if (s_sv == SV_BALANCEO) servo_parar(); else servo_balancear();
        break;

    case 'l':
        pasar_a_manual();
        s_luz_man = !s_luz_man;
        s_neo_est  = NEO_APAGADO;   /* invalida cache: al salir de manual
                                       actualizar_color_neo() re-aplica la
                                       jerarquía en el próximo tick */
        if (s_luz_man) neo_fx(NEO_FX_FIJO, KIDDI_COLOR_CONSUELO, 1000);
        else           neo_fx_apagar();
        break;

    case 'c':
        if (s_estado != KIDDI_VIGILANCIA && !s_manual) {
            evento("calib", "el microfono se calibra solo en vigilancia o en modo manual");
        } else {
            inmp441_calibrar();
            evento("calib", "midiendo ruido de fondo (~3 s): silencio, por favor");
        }
        break;

    case 'g':
        if (MQ135_IniciarCalibracion(&s_mq)) evento("calib", "calibrando MQ-135 en aire limpio (~10 s)");
        else evento("calib", "MQ-135 no puede calibrar ahora: precalentando o ya calibrando");
        break;

    case '?':
        evento("ayuda", "A auto | M manual | d demo | N noche | 1-9 pista | p pausa | r sigue | n sig | b ant | + - vol | s servo | l luz | c cal.mic | g cal.aire");
        break;

    default:
        if (c >= '1' && c <= '9') {
            pasar_a_manual();
            dfplayer_play_mp3((uint16_t)(c - '0'));
        }
        break;
    }
}

/* ---------------------------------------------------------------------------
 * Pulsador físico (opcional, alterna demo/auto). Deshabilitado por defecto.
 * ------------------------------------------------------------------------- */
#if KIDDI_BTN_FORZAR_HABILITADO
static void boton_update(void)
{
    static uint8_t  prev = 1;
    static uint32_t t_cambio = 0;
    uint8_t  cur = HAL_GPIO_ReadPin(KIDDI_BTN_PUERTO, KIDDI_BTN_PIN);
    uint32_t now = HAL_GetTick();
    if (cur != prev && (now - t_cambio) >= KIDDI_BTN_DEBOUNCE_MS) {
        t_cambio = now;
        prev = cur;
        if (cur == GPIO_PIN_RESET) {          /* flanco de bajada = pulsado */
            if (s_demo) {
                s_demo = 0;
                s_manual = 0;
                entrar(KIDDI_VIGILANCIA);
                evento("demo", "boton: vigilancia");
            } else {
                s_demo = 1;
                s_demo_hasta = now + KIDDI_DEMO_MS;
                entrar(KIDDI_CONSOLANDO);
                evento("demo", "boton: consolando 200 s");
            }
        }
    }
}
#endif

/* ---------------------------------------------------------------------------
 * Avisos de calibración
 * ------------------------------------------------------------------------- */
static void calibraciones_update(void)
{
    char msg[160];
    const inmp441_estado_t *m = inmp441_estado();

    if (m->listo && !s_mic_listo_prev) {
        snprintf(msg, sizeof(msg), "microfono listo: piso=%.0f umbral=%.0f%s",
                 (double)m->piso, (double)m->umbral,
                 m->ruidoso ? " (RUIDO ALTO: se uso el tope INMP441_PISO_MAX)" : "");
        evento("calib", msg);
    }
    s_mic_listo_prev = m->listo;

    uint8_t r = MQ135_CalibracionResultado(&s_mq);
    if (r == 1U) {
        snprintf(msg, sizeof(msg), "MQ-135 aire limpio: Rs=%.2f kOhm",
                 (double)s_mq.rs_limpio);
        evento("calib", msg);
    } else if (r == 2U) {
        evento("calib", "calibracion MQ-135 fallida: lectura fuera de rango");
    }
}

/* ---------------------------------------------------------------------------
 * API pública
 * ------------------------------------------------------------------------- */
static uint32_t leer_mq(void)
{
    return ADC_Read(&hadc1);
}

void kiddi_init(void)
{
#if KIDDI_BT_RX_PULLUP
    GPIO_InitTypeDef rx = {0};
    rx.Pin       = GPIO_PIN_3;
    rx.Mode      = GPIO_MODE_AF_PP;
    rx.Pull      = GPIO_PULLUP;
    rx.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    rx.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &rx);
#endif

#if KIDDI_BTN_FORZAR_HABILITADO
    {
        GPIO_InitTypeDef btn = {0};
        btn.Pin  = KIDDI_BTN_PIN;
        btn.Mode = GPIO_MODE_INPUT;
        btn.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(KIDDI_BTN_PUERTO, &btn);
    }
#endif

    SERVO_init(&SERVO1);
    neo_init(&htim4, TIM_CHANNEL_1);
    neo_brightness(KIDDI_BRILLO_DIA);
    neo_fx(NEO_FX_RESPIRAR, KIDDI_COLOR_ARRANQUE, 2000);
    if (dfplayer_init(&huart1) != HAL_OK) Error_Handler();

    dht22_init();
    MQ135_Init(&s_mq, 0.0f);
    if (inmp441_init(&hi2s1) != HAL_OK) Error_Handler();

    s_estado   = KIDDI_ARRANQUE;
    s_t_estado = HAL_GetTick();
    evento("inicio", "iniciando");
}

void kiddi_update(void)
{
    uint32_t now = HAL_GetTick();

    /* 1) Drivers */
    inmp441_update();
    MQ135_Update(&s_mq, leer_mq);
    if (dht22_update()) inmp441_discard();
    dfplayer_update();
    if (dfplayer_hubo_envio()) inmp441_discard();
    neo_update();
    servo_update();

    /* 2) Congelar piso de ruido móvil mientras haya señal o música */
    {
        const inmp441_estado_t *m = inmp441_estado();
        uint8_t congelar = (m->llanto != 0U)
                        || (m->score >= 2)
                        || (dfplayer_sonando() != 0U)
                        || s_demo;
        inmp441_piso_congelar(congelar);
    }

    /* 3) Entradas */
    comandos();
#if KIDDI_BTN_FORZAR_HABILITADO
    boton_update();
#endif
    calibraciones_update();
    alertas_update();

    /* 4) Decisiones (demo ignora el flag s_manual) */
    if (!s_manual || s_demo) logica(now);

    /* 4.5) Jerarquía de color del NeoPixel: alerta > llanto/consuelo > risa > normal */
    actualizar_color_neo();

    /* 5) Reporte */
    telemetria(now);
}

kiddi_estado_t kiddi_estado(void)
{
    return s_estado;
}