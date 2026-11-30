/**
 * kiddi_cfg.h - Todos los números que definen el comportamiento de KIDDI32.
 * Para ajustar el robot se toca SOLO este archivo.
 * (Los umbrales del detector de llanto están en inmp441.h; los del MQ-135 en mq135.h.)
 */
#ifndef KIDDI_CFG_H
#define KIDDI_CFG_H

/* ---- Tiempos (ms) --------------------------------------------------------- */
#define KIDDI_TELEMETRIA_MS      1000U
#define KIDDI_REARME_MS          3000U
#define KIDDI_CONSUELO_MIN_MS    90000U   /* la música suena este tiempo antes de "escuchar" */
#define KIDDI_ESCUCHA_SETTLE_MS  1500U    /* tras bajar el volumen, esperar antes de medir */
#define KIDDI_ESCUCHA_DURA_MS    8000U    /* ampliado para compensar la latencia de la votación de 15 s */
#define KIDDI_ENFRIAR_MAX_MS     10000U
#define KIDDI_ESCALA_MS          300000U

/* ---- Modo demo (comando 'd') --------------------------------------------- */
#define KIDDI_DEMO_MS            200000U  /* 200 s forzando CONSOLANDO sin ventana de escucha */

/* ---- Pulsador físico (opcional, deshabilitado por defecto) --------------- */
#define KIDDI_BTN_FORZAR_HABILITADO 0     /* 1 = habilita un pulsador que alterna demo/auto */
#define KIDDI_BTN_PUERTO         GPIOC
#define KIDDI_BTN_PIN            GPIO_PIN_13
#define KIDDI_BTN_DEBOUNCE_MS    50U

/* ---- Música (DFPlayer) ----------------------------------------------------- */
#define KIDDI_PISTAS_N           8
#define KIDDI_PISTAS_ALEATORIO   1
#define KIDDI_VOL_DIA            25
#define KIDDI_VOL_NOCHE          12
#define KIDDI_FADE_ENTRADA_MS    200U
#define KIDDI_FADE_SALIDA_MS     150U

/* ---- Luces (WS2812B) ----------------------------------------------------- */
#define KIDDI_BRILLO_DIA         40
#define KIDDI_BRILLO_NOCHE       10
#define KIDDI_COLOR_ARRANQUE     255, 160, 80
#define KIDDI_COLOR_VIGILANCIA   0, 60, 255
#define KIDDI_COLOR_CONSUELO     255, 90, 0
#define KIDDI_COLOR_ALERTA       255, 0, 0
#define KIDDI_COLOR_RISA         255, 40, 150   /* rosado: risa detectada */

/* ---- Servo --------------------------------------------------------------- */
#define KIDDI_SERVO_PERIODO_MS   20U
#define KIDDI_SERVO_AMP_DIA      90.0f
#define KIDDI_SERVO_VEL_DIA      30.0f
#define KIDDI_SERVO_AMP_NOCHE    20.0f
#define KIDDI_SERVO_VEL_NOCHE    15.0f
#define KIDDI_SERVO_ASENTAR_MS   400U

/* ---- Alertas ambientales ------------------------------------------------- */
#define KIDDI_TEMP_MIN           18.0f
#define KIDDI_TEMP_MAX           30.0f
#define KIDDI_HUM_MIN            30.0f
#define KIDDI_HUM_MAX            85.0f
#define KIDDI_CALIDAD_MIN_PCT    40.0f
#define KIDDI_CALIDAD_HIST_PCT   5.0f

/* ---- Bluetooth ----------------------------------------------------------- */
#define KIDDI_BT_RX_PULLUP       1
#define KIDDI_RX_RUIDO_MS        300U
#define KIDDI_TX_IT              0
#define KIDDI_TX_BUF             200   /* suficiente para el JSON limpio + eventos largos (ayuda) */

#endif /* KIDDI_CFG_H */