/**
 * inmp441.h - Micrófono I2S INMP441: captura por DMA + RMS, tono y detector de llanto/risa.
 *
 * Uso:
 *   inmp441_init(&hi2s1);                      // una vez, después de MX_I2S1_Init()
 *   ...
 *   inmp441_update();                          // en cada vuelta del while(1)
 *   const inmp441_estado_t *e = inmp441_estado();   // e->llanto, e->risa, ...
 *
 * Capas del detector (de abajo hacia arriba):
 *   1) ventana de 64 ms: rms, autocorrelación, F0, periodicidad.
 *   2) episodios (rachas de ventanas vocalizadas): cortos -> risa, largos -> llanto.
 *   3) VOTACIÓN de 15 s (30 bloques de 0,5 s): los campos llanto y risa salen de aquí.
 *   4) Piso de ruido móvil (percentil 20 de los últimos 45 s) con congelamiento externo.
 *   La detección rápida anterior (episodios + rachas) se conserva expuesta como "llanto_2s"
 *   para telemetría, pero ya no decide el estado del robot.
 */
#ifndef INMP441_H
#define INMP441_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* ---- Configuración (ajusta aquí) ---------------------------------------- */
#define INMP441_FS_HZ          16053U    /* frecuencia real de muestreo del I2S1 */
#define INMP441_DMA_HALFWORDS  2048U     /* uint16_t del buffer DMA: cada mitad = 256 tramas = 16 ms */
#define INMP441_WIN_SAMPLES    1024U     /* ventana de análisis: 64 ms */
#define INMP441_RMS_MIN        20000.0f  /* umbral de silencio: ajústalo viendo el rms */
#define INMP441_HPF_HZ         200       /* filtro pasa-altos (2.o orden) antes de medir */

typedef struct {
    float    freq_hz;       /* frecuencia por cruces (referencia) */
    float    f0_hz;         /* tono por autocorrelación (0 si no hay voz tonal) */
    float    periodicidad;  /* 0..1: qué tan "tonal" es la ventana */
    float    rms;           /* amplitud RMS sin DC (unidades de 24 bits) */
    float    rms_bruto;     /* rms ANTES del filtro pasa-altos */
    uint32_t overruns;      /* mitades del DMA que el main no alcanzó a procesar */
} inmp441_result_t;

/* ---- Calibración del piso de ruido (arranque) --------------------------- */
#define INMP441_CALIB_VENTANAS   47U      /* ~3 s de silencio al arrancar */
#define INMP441_FACTOR_PISO      2.0f     /* umbral = piso * factor */
#define INMP441_PISO_MAX         40000.0f /* tope del piso de ruido */

/* ---- Clasificador llanto / risa (base por ventana) --------------------- */
#define INMP441_F0_MIN_HZ        250U
#define INMP441_F0_MAX_HZ        1600U
#define INMP441_PERIOD_MIN       0.45f
#define INMP441_EP_HUECO_MAX     1U
#define INMP441_EP_MIN           8U       /* episodio "largo" en ventanas (~0,5 s) */
#define INMP441_EP_LARGO         24U      /* ~1,5 s continuo: disparo rápido */
#define INMP441_EP_CORTO_MAX     6U       /* 2..6 ventanas = ráfaga corta (risa) */
#define INMP441_RISA_RAFAGAS     3U
#define INMP441_RISA_VENT        31U
#define INMP441_RISA_HOLD        47U
#define INMP441_CRY_EPISODIOS    2U
#define INMP441_CRY_VENT         156U
#define INMP441_LLANTO_HOLD      94U
#define INMP441_FUERTE_X         2.0f
#define INMP441_FUERTES_MIN      3U
#define INMP441_FUERTES_RAPIDO   10U
#define INMP441_F0_SALTO_MAX     0.12f

/* ---- Capa de VOTACIÓN de 15 s (30 bloques de 0,5 s) -------------------- */
#define INMP441_VOTO_BLOQUES       30U  /* 30 bloques * 0,5 s = 15 s */
#define INMP441_VENT_POR_BLOQUE    8U   /* 8 ventanas de 64 ms = 512 ms por bloque */
#define INMP441_BLOQUE_TONO_MIN    3U   /* ventanas tonales mínimas para clasificar el bloque */
#define INMP441_BLOQUE_LLANTO_MIN  7U   /* s_bloque_ep_max >= 8 -> bloque "llanto" */
#define INMP441_VOTO_MIN_BLOQUES   20U  /* bloques mínimos antes de opinar (~10 s) */
#define INMP441_VOTO_LLANTO_ON     0.30f/* f_llanto >= 0,40 -> prender llanto */
#define INMP441_VOTO_LLANTO_OFF    0.15f/* f_llanto <  0,15 -> apagar llanto (histéresis) */
#define INMP441_VOTO_RISA_ON       0.20f/* f_risa >= 0,20 -> prender risa */
#define INMP441_VOTO_RISA_OFF      0.08f/* f_risa <  0,08 -> apagar risa (histéresis) */
#define INMP441_VOTO_TONO_MIN      0.25f/* fracción tonal mínima para considerar la ventana */
#define INMP441_VOTO_TONO_HIST     0.70f/* factor de histéresis para el tono */
#define INMP441_VOTO_CICLO_MIN     4U   /* transiciones silencio->risa para "ciclo regular" */

/* 1 = la risa exige "ciclo regular" (ráfagas separadas), 0 = solo fracción. */
#define INMP441_CICLO_EXIGIDO      1

/* ---- Piso de ruido móvil (percentil 20 de los últimos 45 s) ------------ */
#define INMP441_PISO_HIST          90U     /* 90 bloques * 0,5 s = 45 s */
#define INMP441_PISO_PCTL          20U     /* percentil usado */
#define INMP441_PISO_MIN_MUESTRAS  20U     /* bloques mínimos antes de mover el piso */
#define INMP441_PISO_MIN_V         2000.0f /* piso mínimo absoluto */
#define INMP441_PISO_SUBE_A        0.05f   /* alfa al subir (lento) */
#define INMP441_PISO_BAJA_A        0.20f   /* alfa al bajar (más rápido) */

typedef struct {
    float    freq_hz;       /* última frecuencia estimada (cruces) */
    float    f0_hz;         /* último tono (autocorrelación) */
    float    periodicidad;  /* última periodicidad (0..1) */
    float    rms;           /* último rms filtrado */
    float    rms_bruto;     /* último rms sin filtrar */
    float    piso;          /* ruido de fondo (calibración + móvil) */
    float    umbral;        /* rms a partir del cual una ventana cuenta como vocalizable */
    float    fuerte;        /* rms a partir del cual una ventana cuenta como "fuerte" */
    uint32_t overruns;      /* mitades del DMA no procesadas */
    uint32_t errores;       /* reinicios del DMA por error I2S */

    uint16_t ep_len;        /* ventanas del episodio vocalizado en curso */
    int16_t  score;         /* = ep_len (compatibilidad) */

    /* Capa de votación de 15 s */
    uint8_t  llanto;        /* 1 = llanto (votación de 15 s) */
    uint8_t  risa;          /* 1 = risa (votación de 15 s) */
    uint8_t  llanto_2s;     /* 1 = detección rápida anterior (solo telemetría) */
    uint8_t  clase;         /* clase del último bloque (0=sil,1=ruido,2=llanto,3=risa) */
    uint8_t  ciclo;         /* 1 = ciclo regular detectado (ráfagas separadas) */
    uint8_t  voto_n;        /* cuántos bloques hay en el buffer de votación (0..30) */
    float    f_llanto;      /* fracción de bloques clasificados como llanto */
    float    f_risa;        /* fracción de bloques clasificados como risa */
    float    f_tono;        /* fracción de bloques tonales (llanto+risa) */

    /* Piso de ruido móvil */
    uint8_t  piso_congelado;/* 1 = el piso no se está actualizando */

    uint8_t  listo;         /* 1 = el piso inicial ya está medido */
    uint8_t  ruidoso;       /* 1 = ruido alto al calibrar (se usó INMP441_PISO_MAX) */

    /* Máximos desde inmp441_pico_reset() (para calibración en Teleplot) */
    float    pk_per;
    float    pk_f0;
    float    pk_rms;
    uint16_t pk_ep;
    uint16_t pk_tonal;
    uint16_t pk_voc;
    uint16_t pk_fuerte;
    uint16_t pk_vent;
} inmp441_estado_t;

/* Arranca la recepción I2S por DMA circular. */
HAL_StatusTypeDef inmp441_init(I2S_HandleTypeDef *hi2s);

/* Procesa lo que haya llegado del DMA (devuelve 1 si hubo ventana nueva). */
int inmp441_process(inmp441_result_t *out);

/* Descarta la ventana en curso y cualquier mitad pendiente. */
void inmp441_discard(void);

/* Procesa el DMA, actualiza el detector y devuelve 1 si hubo ventana nueva. */
int inmp441_update(void);

/* Estado actual (nunca NULL). */
const inmp441_estado_t *inmp441_estado(void);

/* Pone el detector de llanto/risa en cero y reinicia la votación. */
void inmp441_reset_llanto(void);

/* Vuelve a medir el piso de ruido (~3 s de silencio). */
void inmp441_calibrar(void);

/* Pone en cero los máximos pk_*. */
void inmp441_pico_reset(void);

/* Congela/descongela el piso de ruido móvil. Llamar desde kiddi.c con
 * (llanto declarado) OR (score >= 2) OR (música del sistema sonando). */
void inmp441_piso_congelar(uint8_t congelar);

#ifdef __cplusplus
}
#endif

#endif /* INMP441_H */