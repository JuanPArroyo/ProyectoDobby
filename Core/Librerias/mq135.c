#include "mq135.h"

/* indice 0-100: 100 con ratio = 1 (aire limpio), 0 con ratio = MQ135_RATIO_MALO.
 * Es logaritmico porque el sensor responde en forma de potencia. */
static float calcular_calidad(float ratio)
{
    if (!(ratio > 0.0f)) return 0.0f;
    float p = 100.0f * logf(ratio / MQ135_RATIO_MALO) / logf(1.0f / MQ135_RATIO_MALO);
    if (!(p >= 0.0f)) p = 0.0f;                 /* tambien atrapa NaN */
    if (p > 100.0f)   p = 100.0f;
    return p;
}

void MQ135_Init(MQ135_t *sensor, float rs_limpio)
{
    if (sensor == NULL) return;
    *sensor = (MQ135_t){0};
    sensor->rl        = MQ135_RL;
    sensor->rs_limpio = (rs_limpio > 0.0f) ? rs_limpio : MQ135_RS_LIMPIO_DEFAULT;
    sensor->t_inicio  = HAL_GetTick();          /* el precalentamiento cuenta desde aqui */
}

/* Rs = RL * (Vc - Vout) / Vout, con Vout = voltaje real en AO */
float MQ135_CalculateRs(const MQ135_t *sensor, uint32_t adc_val)
{
    if (sensor == NULL) return 0.0f;

    float v_pin = ((float)adc_val / MQ135_ADC_MAX_VAL) * MQ135_ADC_VREF;
    float v_out = v_pin * MQ135_DIV_FACTOR;

    if (v_out <= 0.001f) return 999999.0f;       /* AO en 0 V: sensor desconectado */
    if (v_out >= MQ135_VC_SENSOR) return 0.1f;   /* AO en Vcc: saturado */

    return sensor->rl * (MQ135_VC_SENSOR - v_out) / v_out;
}

uint8_t MQ135_IniciarCalibracion(MQ135_t *sensor)
{
    if (sensor == NULL || !sensor->listo || sensor->calibrando) return 0;
    sensor->calibrando = 1;
    sensor->cal_acum = 0.0f;
    sensor->cal_n    = 0;
    sensor->cal_t0   = HAL_GetTick();
    sensor->cal_res  = 0;
    return 1;
}

uint8_t MQ135_CalibracionResultado(MQ135_t *sensor)
{
    if (sensor == NULL) return 0;
    uint8_t r = sensor->cal_res;
    sensor->cal_res = 0;
    return r;
}

/* Muestreo no bloqueante: una lectura cada MQ135_PERIODO_MUESTRA_MS y, al
 * juntar MQ135_MUESTRAS, promedia y calcula Rs, ratio y calidad (cada ~160 ms). */
uint8_t MQ135_Update(MQ135_t *sensor, uint32_t (*leer_adc)(void))
{
    if (sensor == NULL || leer_adc == NULL) return 0;

    uint32_t now = HAL_GetTick();

    if (!sensor->listo &&
        (now - sensor->t_inicio) >= (MQ135_PRECALENTAMIENTO_S * 1000U)) {
        sensor->listo = 1;
    }

    if ((now - sensor->t_muestra) < MQ135_PERIODO_MUESTRA_MS) return 0;
    sensor->t_muestra = now;

    sensor->acum += leer_adc();
    if (++sensor->n < MQ135_MUESTRAS) return 0;

    uint32_t prom = sensor->acum / sensor->n;
    sensor->acum = 0;
    sensor->n    = 0;

    sensor->adc_raw = prom;
    sensor->voltage = ((float)prom / MQ135_ADC_MAX_VAL) * MQ135_ADC_VREF * MQ135_DIV_FACTOR;
    sensor->rs      = MQ135_CalculateRs(sensor, prom);

    /* calibracion en curso: promedia Rs; si la lectura sale del rango fisico, aborta */
    if (sensor->calibrando) {
        if (sensor->rs >= 999999.0f || sensor->rs <= 0.1f) {
            sensor->calibrando = 0;
            sensor->cal_res = 2;
        } else {
            sensor->cal_acum += sensor->rs;
            sensor->cal_n++;
            if ((now - sensor->cal_t0) >= MQ135_CAL_DURACION_MS && sensor->cal_n > 0U) {
                sensor->rs_limpio = sensor->cal_acum / (float)sensor->cal_n;
                sensor->calibrando = 0;
                sensor->cal_res = 1;
            }
        }
    }

    sensor->ratio   = (sensor->rs_limpio > 0.0f) ? (sensor->rs / sensor->rs_limpio) : 0.0f;
    sensor->calidad = calcular_calidad(sensor->ratio);
    return 1;
}
