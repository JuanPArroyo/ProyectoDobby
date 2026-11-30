/**
 * inmp441.c - Micrófono I2S INMP441: DMA + RMS + autocorrelación + llanto/risa
 *             con capa de votación de 15 s y piso de ruido móvil congelable.
 */
#include "inmp441.h"
#include <math.h>

#define HALF_HW   (INMP441_DMA_HALFWORDS / 2U)    /* 1024 -> 256 tramas = 16 ms */

#define LAG_MIN   (INMP441_FS_HZ / INMP441_F0_MAX_HZ)   /* 20 */
#define LAG_MAX   (INMP441_FS_HZ / INMP441_F0_MIN_HZ)   /* 64 */

#define RING_N    8U

_Static_assert((INMP441_WIN_SAMPLES % (HALF_HW / 4U)) == 0U,
               "INMP441_WIN_SAMPLES debe ser multiplo de las tramas por mitad de DMA");

/* ---- Estado de captura --------------------------------------------------- */
static I2S_HandleTypeDef *s_hi2s = NULL;
static uint16_t           s_dma_buf[INMP441_DMA_HALFWORDS];
static float              s_win[INMP441_WIN_SAMPLES];
static uint16_t           s_win_idx = 0;
static volatile int32_t   s_pending  = -1;
static volatile uint32_t  s_overruns = 0;

/* ---- Calibración --------------------------------------------------------- */
static inmp441_estado_t   s_est;
static uint32_t           s_calib_n = 0;
static float              s_calib_buf[INMP441_CALIB_VENTANAS];
static volatile uint8_t   s_error = 0;

/* ---- Detector por ventanas ---------------------------------------------- */
static uint32_t s_tick = 0;
static uint16_t s_ep_len = 0, s_ep_gap = 0;
static uint16_t s_ep_fuertes = 0;
static uint32_t s_largos[RING_N], s_cortos[RING_N];
static uint8_t  s_largos_i = 0, s_cortos_i = 0;
static uint32_t s_last_voc = 0;
static uint32_t s_risa_hasta = 0;
static float    s_f0_prev = 0.0f;
static uint32_t s_ovr_vista = 0;

/* ---- Capa de votación de 15 s ------------------------------------------- */
typedef enum { BLC_SIL = 0, BLC_RUIDO = 1, BLC_LLANTO = 2, BLC_RISA = 3 } blc_t;

static uint8_t  s_voto[INMP441_VOTO_BLOQUES];
static uint8_t  s_voto_idx  = 0;               /* próxima posición a escribir */
static uint8_t  s_voto_n    = 0;               /* bloques acumulados (satura en 30) */
static uint8_t  s_bloque_n_vent  = 0;          /* ventanas en el bloque actual */
static uint8_t  s_bloque_n_tonal = 0;          /* ventanas tonales en el bloque actual */
static uint16_t s_bloque_ep_max  = 0;          /* máximo ep_len visto en el bloque */

/* ---- Piso de ruido móvil (percentil 20 de los últimos 45 s) ------------- */
static float   s_piso_hist[INMP441_PISO_HIST];
static uint8_t s_piso_idx = 0;
static uint8_t s_piso_n   = 0;
static uint8_t s_piso_congelado = 0;
static float   s_piso_bloque_sum = 0.0f;
static uint8_t s_piso_bloque_n   = 0;
static float   s_sort_tmp[INMP441_PISO_HIST]; /* buffer de ordenamiento estático */

/* ---- Filtro pasa-altos --------------------------------------------------- */
static float   s_hpf_b0, s_hpf_b1, s_hpf_b2, s_hpf_a1, s_hpf_a2;
static float   s_hpf_z1 = 0.0f, s_hpf_z2 = 0.0f;
static uint8_t s_hpf_on = 0;

/* ---- Sumas para el RMS bruto (enteros exactos) -------------------------- */
static int64_t  s_raw_sum = 0;
static uint64_t s_raw_sq  = 0;

/* ========================================================================= */
/* Callbacks del HAL                                                          */
/* ========================================================================= */
void HAL_I2S_RxHalfCpltCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s != s_hi2s) return;
    if (s_pending != -1) s_overruns++;
    s_pending = 0;
}

void HAL_I2S_RxCpltCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s != s_hi2s) return;
    if (s_pending != -1) s_overruns++;
    s_pending = (int32_t)HALF_HW;
}

void HAL_I2S_ErrorCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s != s_hi2s) return;
    s_error = 1;
}

/* ========================================================================= */
/* Filtro pasa-altos                                                          */
/* ========================================================================= */
static void hpf_init(void)
{
    s_hpf_z1 = s_hpf_z2 = 0.0f;
    s_hpf_on = 0;
#if INMP441_HPF_HZ > 0
    const float k    = tanf(3.14159265f * (float)INMP441_HPF_HZ / (float)INMP441_FS_HZ);
    const float q    = 1.41421356f;
    const float norm = 1.0f / (1.0f + q * k + k * k);
    s_hpf_b0 = norm;
    s_hpf_b1 = -2.0f * norm;
    s_hpf_b2 = norm;
    s_hpf_a1 = 2.0f * (k * k - 1.0f) * norm;
    s_hpf_a2 = (1.0f - q * k + k * k) * norm;
    s_hpf_on = 1;
#endif
}

static inline float hpf(float x)
{
    if (!s_hpf_on) return x;
    float y  = s_hpf_b0 * x + s_hpf_z1;
    s_hpf_z1 = s_hpf_b1 * x - s_hpf_a1 * y + s_hpf_z2;
    s_hpf_z2 = s_hpf_b2 * x - s_hpf_a2 * y;
    return y;
}

/* ========================================================================= */
/* Análisis de una ventana (64 ms)                                            */
/* ========================================================================= */
static void analizar_ventana(inmp441_result_t *out)
{
    float mean = 0.0f;
    for (uint32_t i = 0; i < INMP441_WIN_SAMPLES; i++) mean += s_win[i];
    mean /= INMP441_WIN_SAMPLES;

    float sumsq = 0.0f, peak = 0.0f;
    for (uint32_t i = 0; i < INMP441_WIN_SAMPLES; i++) {
        float v = s_win[i] - mean;
        s_win[i] = v;
        sumsq += v * v;
        if (fabsf(v) > peak) peak = fabsf(v);
    }
    float rms = sqrtf(sumsq / INMP441_WIN_SAMPLES);

    float per = 0.0f, f0 = 0.0f;
    if (rms > INMP441_RMS_MIN) {
        float r[LAG_MAX + 2U] = {0};
        float rmax = 0.0f;
        for (uint32_t lag = LAG_MIN; lag <= LAG_MAX; lag++) {
            float c = 0.0f;
            for (uint32_t i = 0; i < INMP441_WIN_SAMPLES - lag; i++)
                c += s_win[i] * s_win[i + lag];
            r[lag] = c / sumsq * ((float)INMP441_WIN_SAMPLES / (float)(INMP441_WIN_SAMPLES - lag));
            if (r[lag] > rmax) rmax = r[lag];
        }
        if (rmax > 0.0f) {
            for (uint32_t lag = LAG_MIN + 1U; lag < LAG_MAX; lag++) {
                if (r[lag] >= 0.9f * rmax && r[lag] >= r[lag - 1U] && r[lag] >= r[lag + 1U]) {
                    per = (r[lag] > 1.0f) ? 1.0f : r[lag];
                    f0  = (float)INMP441_FS_HZ / (float)lag;
                    break;
                }
            }
        }
    }

    float freq = 0.0f;
    if (rms > INMP441_RMS_MIN) {
        float th = 0.2f * peak;
        int armed = 0, n = 0, first = -1, last = -1;
        for (int i = 0; i < (int)INMP441_WIN_SAMPLES; i++) {
            if (s_win[i] < -th) armed = 1;
            else if (armed && s_win[i] > th) {
                armed = 0;
                if (first < 0) first = i;
                last = i;
                n++;
            }
        }
        if (n >= 3) freq = (float)(n - 1) * INMP441_FS_HZ / (float)(last - first);
    }

    double m = (double)s_raw_sum / (double)INMP441_WIN_SAMPLES;
    double v = (double)s_raw_sq  / (double)INMP441_WIN_SAMPLES - m * m;
    out->rms_bruto = (v > 0.0) ? (float)sqrt(v) : 0.0f;
    s_raw_sum = 0;
    s_raw_sq  = 0;

    out->freq_hz      = freq;
    out->f0_hz        = f0;
    out->periodicidad = per;
    out->rms          = rms;
    out->overruns     = s_overruns;
}

static void procesar_mitad(const uint16_t *p)
{
    for (uint32_t k = 0; k < HALF_HW / 4U; k++) {
        uint32_t w   = ((uint32_t)p[4 * k] << 16) | p[4 * k + 1];
        int32_t  s24 = ((int32_t)w) >> 8;
        float x = (float)s24;
        s_raw_sum += s24;
        s_raw_sq  += (uint64_t)((int64_t)s24 * (int64_t)s24);
        s_win[s_win_idx++] = hpf(x);
    }
}

/* ========================================================================= */
/* Detector por ventanas / episodios                                          */
/* ========================================================================= */
static uint8_t contar(const uint32_t *ring, uint32_t ventana)
{
    uint8_t n = 0;
    for (uint32_t i = 0; i < RING_N; i++)
        if (ring[i] && (s_tick - ring[i]) <= ventana) n++;
    return n;
}

static void cerrar_episodio(void)
{
    if (s_ep_len >= INMP441_EP_MIN && s_ep_fuertes >= INMP441_FUERTES_MIN) {
        s_largos[s_largos_i] = s_tick;
        s_largos_i = (uint8_t)((s_largos_i + 1U) % RING_N);
    } else if (s_ep_len >= 2U && s_ep_len <= INMP441_EP_CORTO_MAX) {
        s_cortos[s_cortos_i] = s_tick;
        s_cortos_i = (uint8_t)((s_cortos_i + 1U) % RING_N);
    }
    s_ep_len = 0;
    s_ep_gap = 0;
    s_ep_fuertes = 0;
    s_f0_prev = 0.0f;
}

/* ========================================================================= */
/* Piso de ruido móvil                                                        */
/* ========================================================================= */
static float percentil20(const float *buf, uint8_t n)
{
    if (n == 0) return 0.0f;
    for (uint8_t i = 0; i < n; i++) s_sort_tmp[i] = buf[i];
    for (uint8_t i = 1; i < n; i++) {
        float v = s_sort_tmp[i];
        int16_t j = (int16_t)i - 1;
        while (j >= 0 && s_sort_tmp[j] > v) { s_sort_tmp[j + 1] = s_sort_tmp[j]; j--; }
        s_sort_tmp[j + 1] = v;
    }
    uint8_t idx = (uint8_t)((uint32_t)n * INMP441_PISO_PCTL / 100U);
    if (idx >= n) idx = n - 1U;
    return s_sort_tmp[idx];
}

static void piso_actualizar_bloque(float rms_bloque)
{
    s_piso_hist[s_piso_idx] = rms_bloque;
    s_piso_idx = (uint8_t)((s_piso_idx + 1U) % INMP441_PISO_HIST);
    if (s_piso_n < INMP441_PISO_HIST) s_piso_n++;

    if (s_piso_n < INMP441_PISO_MIN_MUESTRAS) return;

    float pct = percentil20(s_piso_hist, s_piso_n);
    if (pct < INMP441_PISO_MIN_V) pct = INMP441_PISO_MIN_V;
    if (pct > INMP441_PISO_MAX)   pct = INMP441_PISO_MAX;

    float alpha = (pct > s_est.piso) ? INMP441_PISO_SUBE_A : INMP441_PISO_BAJA_A;
    s_est.piso += alpha * (pct - s_est.piso);
}

/* ========================================================================= */
/* Capa de votación de 15 s                                                   */
/* ========================================================================= */
static void cerrar_bloque(void)
{
    uint8_t clase;
    if (s_bloque_n_tonal < INMP441_BLOQUE_TONO_MIN) {
        clase = (s_bloque_n_tonal == 0U) ? BLC_SIL : BLC_RUIDO;
    } else if (s_bloque_ep_max >= INMP441_BLOQUE_LLANTO_MIN) {
        clase = BLC_LLANTO;                     /* tonal sostenido -> llanto */
    } else {
        clase = BLC_RISA;                       /* tonal corto / rafagoso -> risa */
    }

    s_voto[s_voto_idx] = clase;
    s_voto_idx = (uint8_t)((s_voto_idx + 1U) % INMP441_VOTO_BLOQUES);
    if (s_voto_n < INMP441_VOTO_BLOQUES) s_voto_n++;

    s_est.clase = clase;

    s_bloque_n_vent  = 0;
    s_bloque_n_tonal = 0;
    s_bloque_ep_max  = 0;
}

static uint8_t detectar_ciclo(void)
{
    if (s_voto_n < INMP441_VOTO_CICLO_MIN * 2U) return 0;
    uint8_t bursts = 0;
    uint8_t prev_risa = 0;
    for (uint8_t i = 0; i < s_voto_n; i++) {
        uint8_t pos = (uint8_t)((s_voto_idx + INMP441_VOTO_BLOQUES - s_voto_n + i) % INMP441_VOTO_BLOQUES);
        uint8_t c = s_voto[pos];
        if (c == BLC_RISA && !prev_risa) bursts++;
        prev_risa = (c == BLC_RISA) ? 1U : 0U;
    }
    return (bursts >= INMP441_VOTO_CICLO_MIN) ? 1U : 0U;
}

static void actualizar_votos(void)
{
    if (s_voto_n == 0U) return;

    uint8_t n_ll = 0, n_ri = 0;
    for (uint8_t i = 0; i < s_voto_n; i++) {
        uint8_t pos = (uint8_t)((s_voto_idx + INMP441_VOTO_BLOQUES - s_voto_n + i) % INMP441_VOTO_BLOQUES);
        uint8_t c = s_voto[pos];
        if (c == BLC_LLANTO)      n_ll++;
        else if (c == BLC_RISA)   n_ri++;
    }
    float inv = 1.0f / (float)s_voto_n;
    s_est.f_llanto = (float)n_ll * inv;
    s_est.f_risa   = (float)n_ri * inv;
    s_est.f_tono   = (float)(n_ll + n_ri) * inv;
    s_est.voto_n   = s_voto_n;

    /* LLANTO con histéresis */
    uint8_t on_ll  = (s_voto_n >= INMP441_VOTO_MIN_BLOQUES)
                  && (s_est.f_llanto >= INMP441_VOTO_LLANTO_ON)
                  && (s_est.f_tono   >= INMP441_VOTO_TONO_MIN);
    uint8_t off_ll = (s_est.f_llanto < INMP441_VOTO_LLANTO_OFF)
                  || (s_est.f_tono   < INMP441_VOTO_TONO_MIN * INMP441_VOTO_TONO_HIST);
    if (!s_est.llanto && on_ll)         s_est.llanto = 1;
    else if (s_est.llanto && off_ll)    s_est.llanto = 0;

    /* CICLO + RISA con histéresis */
    uint8_t ciclo_ok = detectar_ciclo();
    s_est.ciclo = ciclo_ok;

    uint8_t on_ri  = (s_voto_n >= INMP441_VOTO_MIN_BLOQUES)
                  && (s_est.f_risa >= INMP441_VOTO_RISA_ON)
                  && (s_est.f_tono >= INMP441_VOTO_TONO_MIN);
    uint8_t off_ri = (s_est.f_risa < INMP441_VOTO_RISA_OFF);
#if INMP441_CICLO_EXIGIDO
    on_ri = on_ri && ciclo_ok;
#endif
    if (!s_est.risa && on_ri)           s_est.risa = 1;
    else if (s_est.risa && off_ri)      s_est.risa = 0;
}

/* ========================================================================= */
/* API pública                                                                */
/* ========================================================================= */
HAL_StatusTypeDef inmp441_init(I2S_HandleTypeDef *hi2s)
{
    s_hi2s     = hi2s;
    s_win_idx  = 0;
    s_raw_sum  = 0;
    s_raw_sq   = 0;
    hpf_init();
    s_pending  = -1;
    s_overruns = 0;
    s_error    = 0;
    s_ovr_vista = 0;
    s_est.errores = 0;
    inmp441_calibrar();
    return HAL_I2S_Receive_DMA(hi2s, s_dma_buf, INMP441_DMA_HALFWORDS / 2U);
}

int inmp441_process(inmp441_result_t *out)
{
    int32_t off;

    __disable_irq();
    off = s_pending;
    s_pending = -1;
    __enable_irq();

    if (off < 0) return 0;

    procesar_mitad(&s_dma_buf[off]);

    if (s_win_idx >= INMP441_WIN_SAMPLES) {
        s_win_idx = 0;
        analizar_ventana(out);
        return 1;
    }
    return 0;
}

void inmp441_discard(void)
{
    s_win_idx = 0;
    s_raw_sum = 0;
    s_raw_sq  = 0;
    s_pending = -1;
}

void inmp441_reset_llanto(void)
{
    s_ep_len = 0;
    s_ep_gap = 0;
    s_ep_fuertes = 0;
    for (uint32_t i = 0; i < RING_N; i++) { s_largos[i] = 0; s_cortos[i] = 0; }
    s_largos_i = 0;
    s_cortos_i = 0;
    s_last_voc = 0;
    s_risa_hasta = 0;
    s_f0_prev = 0.0f;

    /* votación de 15 s */
    s_voto_idx = 0;
    s_voto_n   = 0;
    s_bloque_n_vent  = 0;
    s_bloque_n_tonal = 0;
    s_bloque_ep_max  = 0;

    s_est.llanto     = 0;
    s_est.risa       = 0;
    s_est.llanto_2s  = 0;
    s_est.clase      = 0;
    s_est.ciclo      = 0;
    s_est.voto_n     = 0;
    s_est.f_llanto   = 0.0f;
    s_est.f_risa     = 0.0f;
    s_est.f_tono     = 0.0f;
    s_est.ep_len     = 0;
    s_est.score      = 0;
}

void inmp441_calibrar(void)
{
    s_calib_n = 0;
    s_est.piso  = 0.0f;
    s_est.listo = 0;
    s_est.ruidoso = 0;

    /* historia del piso móvil: se reinicia */
    s_piso_idx = 0;
    s_piso_n   = 0;
    s_piso_bloque_sum = 0.0f;
    s_piso_bloque_n   = 0;
    /* Nota: s_piso_congelado lo controla el exterior, no se toca aquí. */

    inmp441_reset_llanto();
}

const inmp441_estado_t *inmp441_estado(void)
{
    return &s_est;
}

void inmp441_pico_reset(void)
{
    s_est.pk_per    = 0.0f;
    s_est.pk_f0     = 0.0f;
    s_est.pk_rms    = 0.0f;
    s_est.pk_ep     = 0;
    s_est.pk_tonal  = 0;
    s_est.pk_voc    = 0;
    s_est.pk_fuerte = 0;
    s_est.pk_vent   = 0;
}

void inmp441_piso_congelar(uint8_t congelar)
{
    s_piso_congelado = congelar ? 1U : 0U;
    s_est.piso_congelado = s_piso_congelado;
}

int inmp441_update(void)
{
    if (s_error) {
        s_error = 0;
        s_est.errores++;
        HAL_I2S_DMAStop(s_hi2s);
        HAL_I2S_Receive_DMA(s_hi2s, s_dma_buf, INMP441_DMA_HALFWORDS / 2U);
        inmp441_discard();
        return 0;
    }

    inmp441_result_t r;
    if (!inmp441_process(&r)) return 0;

    s_est.rms          = r.rms;
    s_est.rms_bruto    = r.rms_bruto;
    s_est.freq_hz      = r.freq_hz;
    s_est.f0_hz        = r.f0_hz;
    s_est.periodicidad = r.periodicidad;
    s_est.overruns     = r.overruns;

    if (r.overruns != s_ovr_vista) {
        s_ovr_vista = r.overruns;
        return 1;
    }

    /* 1) arranque: promedio (mediana) de ~3 s de silencio */
    if (!s_est.listo) {
        s_calib_buf[s_calib_n] = r.rms;
        if (++s_calib_n >= INMP441_CALIB_VENTANAS) {
            for (uint32_t i = 1; i < s_calib_n; i++) {
                float v = s_calib_buf[i];
                uint32_t j = i;
                while (j > 0 && s_calib_buf[j - 1] > v) { s_calib_buf[j] = s_calib_buf[j - 1]; j--; }
                s_calib_buf[j] = v;
            }
            float piso = s_calib_buf[s_calib_n / 2U];
            if (piso > INMP441_PISO_MAX) { piso = INMP441_PISO_MAX; s_est.ruidoso = 1; }
            s_est.piso = piso;
            float u = piso * INMP441_FACTOR_PISO;
            if (u < INMP441_RMS_MIN) u = INMP441_RMS_MIN;
            s_est.umbral = u;
            s_est.listo = 1;
        }
        return 1;
    }

    /* 2) piso de ruido móvil: acumular rms por bloque; al cerrar bloque actualizar */
    if (!s_piso_congelado) {
        s_piso_bloque_sum += r.rms;
        if (++s_piso_bloque_n >= INMP441_VENT_POR_BLOQUE) {
            float rms_bloque = s_piso_bloque_sum / (float)s_piso_bloque_n;
            s_piso_bloque_sum = 0.0f;
            s_piso_bloque_n = 0;
            piso_actualizar_bloque(rms_bloque);
        }
    }

    /* 3) umbral y "fuerte" */
    float umbral = s_est.piso * INMP441_FACTOR_PISO;
    if (umbral < INMP441_RMS_MIN) umbral = INMP441_RMS_MIN;
    s_est.umbral = umbral;
    const float fuerte = umbral * INMP441_FUERTE_X;
    s_est.fuerte = fuerte;

    /* 4) "tonal" y continuidad de F0 */
    uint8_t tonal = (r.rms > umbral)
                 && (r.periodicidad >= INMP441_PERIOD_MIN)
                 && (r.f0_hz >= (float)INMP441_F0_MIN_HZ)
                 && (r.f0_hz <= (float)INMP441_F0_MAX_HZ);

    uint8_t vocal = tonal;
    if (tonal && INMP441_F0_SALTO_MAX > 0.0f) {
        if (s_ep_len > 0U && s_f0_prev > 0.0f) {
            if (fabsf(r.f0_hz - s_f0_prev) > INMP441_F0_SALTO_MAX * s_f0_prev) vocal = 0;
            else s_f0_prev = r.f0_hz;
        } else {
            s_f0_prev = r.f0_hz;
        }
    }

    /* 5) acumulación del bloque de votación (aunque sea transición) */
    s_bloque_n_vent++;
    if (tonal) s_bloque_n_tonal++;

    /* 6) episodios (base) */
    s_tick++;
    if (vocal) {
        s_ep_len += 1U + s_ep_gap;
        s_ep_gap = 0;
        if (r.rms >= fuerte) s_ep_fuertes++;
    } else if (s_ep_len > 0U && ++s_ep_gap > INMP441_EP_HUECO_MAX) {
        cerrar_episodio();
    }
    const uint8_t ep_llanto = (s_ep_len >= INMP441_EP_MIN) && (s_ep_fuertes >= INMP441_FUERTES_MIN);
    if (ep_llanto) s_last_voc = s_tick;
    if (s_ep_len > s_bloque_ep_max) s_bloque_ep_max = s_ep_len;

    /* 7) detección RÁPIDA anterior -> llanto_2s (solo telemetría) */
    if (contar(s_cortos, INMP441_RISA_VENT) >= INMP441_RISA_RAFAGAS)
        s_risa_hasta = s_tick + INMP441_RISA_HOLD;
    uint8_t en_risa = (s_tick < s_risa_hasta);

    uint8_t n_largos = contar(s_largos, INMP441_CRY_VENT) + (ep_llanto ? 1U : 0U);
    uint8_t disparo  = (ep_llanto && s_ep_len >= INMP441_EP_LARGO)
                    || (!en_risa && n_largos >= INMP441_CRY_EPISODIOS)
                    || (!en_risa && s_ep_fuertes >= INMP441_FUERTES_RAPIDO);
    if (!s_est.llanto_2s && disparo)
        s_est.llanto_2s = 1;
    else if (s_est.llanto_2s && (s_tick - s_last_voc) > INMP441_LLANTO_HOLD)
        s_est.llanto_2s = 0;

    /* 8) cierre de bloque de votación */
    if (s_bloque_n_vent >= INMP441_VENT_POR_BLOQUE) {
        cerrar_bloque();
        actualizar_votos();
    }

    /* 9) métricas */
    s_est.ep_len = s_ep_len;
    s_est.score  = (int16_t)s_ep_len;

    if (r.periodicidad > s_est.pk_per) { s_est.pk_per = r.periodicidad; s_est.pk_f0 = r.f0_hz; }
    if (r.rms > s_est.pk_rms) s_est.pk_rms = r.rms;
    if (s_ep_len > s_est.pk_ep) s_est.pk_ep = s_ep_len;
    if (tonal) s_est.pk_tonal++;
    if (vocal) { s_est.pk_voc++; if (r.rms >= fuerte) s_est.pk_fuerte++; }
    s_est.pk_vent++;
    return 1;
}