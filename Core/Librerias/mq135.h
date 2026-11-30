/**
 * mq135.h - Sensor de calidad de aire MQ-135: indice de calidad 0-100 %.
 *
 * El MQ-135 responde a amoniaco, alcohol, humo, benceno y CO2 a la vez, asi que
 * no se mide CO2 en ppm: se compara su resistencia Rs con la que tiene en aire
 * limpio (Rs_limpio, que se calibra una vez).
 *     ratio   = Rs / Rs_limpio        (1 = aire limpio, baja cuando el aire empeora)
 *     calidad = 100 % con ratio = 1,  0 % con ratio = MQ135_RATIO_MALO (escala logaritmica)
 *
 * Uso (lo hace kiddi.c):
 *   static uint32_t leer(void) { return ADC_Read(&hadc1); }
 *   MQ135_Init(&mq, 0.0f);                  // 0 = usar MQ135_RS_LIMPIO_DEFAULT
 *   ...
 *   MQ135_Update(&mq, leer);                // en cada vuelta del while(1)
 *   if (mq.listo) { usar mq.calidad }       // 0-100, ya paso el precalentamiento
 *
 * Calibracion en aire limpio (ver instrucciones): MQ135_IniciarCalibracion(&mq),
 * y cuando MQ135_CalibracionResultado() devuelva 1, mq.rs_limpio tiene el valor
 * nuevo. Como aun no se guarda en flash, copia ese valor a MQ135_RS_LIMPIO_DEFAULT.
 *
 * Esta libreria no conoce el ADC: recibe una funcion que devuelve el codigo
 * crudo de 12 bits.
 */
#ifndef MQ135_H
#define MQ135_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stddef.h>
#include <math.h>

/* ---------------- Parámetros eléctricos (AJUSTAR A TU HARDWARE) ---------------- */
#define MQ135_ADC_VREF      3.3f     // Referencia del ADC (VDDA del STM32): mide el pin 3V3 con multimetro
#define MQ135_VC_SENSOR     4.76f    // Alimentación del módulo MQ-135 (calefactor + RL): medir en el modulo
#define MQ135_DIV_FACTOR    1.5f     // (R1+R2)/R2 si hay divisor en serie entre AO y el pin ADC.
                                     // Usa 1.0 si AO va directo al pin. VERIFICAR comparando
                                     // >mq_v (Teleplot) con el multimetro en AO.
#define MQ135_ADC_MAX_VAL   4095.0f  // ADC de 12 bits (0 - 4095)
#define MQ135_RL            28.84f   // kOhm medidos entre AO y GND (RL del módulo || resistencia del divisor)

/* ---------------- Indice de calidad de aire ---------------- */
#define MQ135_RS_LIMPIO_DEFAULT  1140.0f  // kOhm. Equivale a la calibracion anterior (R0 1712 x 0,628).
                                          // REEMPLAZAR por el valor que imprime el comando 'g'.
#define MQ135_RATIO_MALO         0.60f    // Rs/Rs_limpio que se considera 0 % (aire malo). Ajustar con la prueba de aire malo.
#define MQ135_PRECALENTAMIENTO_S 120U     // el calefactor necesita ~2 min; para calibrar espera bastante mas (ver instrucciones)
#define MQ135_MUESTRAS           8U       // lecturas que se promedian
#define MQ135_PERIODO_MUESTRA_MS 20U      // una lectura cada 20 ms (no bloqueante)
#define MQ135_CAL_DURACION_MS    10000U   // la calibracion promedia Rs durante este tiempo

typedef struct {
    float    rl;          // Resistencia de carga (kOhm)
    uint32_t adc_raw;     // Codigo ADC promediado
    float    voltage;     // Voltaje en AO (V), compensado por el divisor
    float    rs;          // Resistencia actual del sensor (kOhm)
    float    rs_limpio;   // Rs medida en aire limpio (kOhm): la referencia del 100 %
    float    ratio;       // rs / rs_limpio
    float    calidad;     // indice 0-100 %
    uint8_t  listo;       // 1 = ya paso el precalentamiento: la calidad es confiable
    uint8_t  calibrando;  // 1 mientras dura una calibracion
    /* --- internos --- */
    uint8_t  cal_res;     // 0 nada, 1 ok, 2 fallo (se lee con MQ135_CalibracionResultado)
    float    cal_acum;
    uint32_t cal_n;
    uint32_t cal_t0;
    uint32_t acum;
    uint8_t  n;
    uint32_t t_muestra;
    uint32_t t_inicio;
} MQ135_t;

/* rs_limpio <= 0 usa MQ135_RS_LIMPIO_DEFAULT. */
void  MQ135_Init(MQ135_t *sensor, float rs_limpio);

/* Rs = RL * (Vc - Vout) / Vout, con Vout = voltaje real en AO. */
float MQ135_CalculateRs(const MQ135_t *sensor, uint32_t adc_val);

/* Muestrea cada MQ135_PERIODO_MUESTRA_MS, promedia MQ135_MUESTRAS lecturas y
 * actualiza rs, ratio y calidad. Maneja tambien 'listo' y la calibracion.
 * Devuelve 1 cuando se calculo un valor nuevo. */
uint8_t MQ135_Update(MQ135_t *sensor, uint32_t (*leer_adc)(void));

/* Empieza a promediar Rs durante MQ135_CAL_DURACION_MS y lo guarda como
 * aire limpio. Devuelve 0 si no se puede (precalentando o ya calibrando). */
uint8_t MQ135_IniciarCalibracion(MQ135_t *sensor);

/* 0 = nada nuevo, 1 = calibracion terminada bien, 2 = fallo (lectura fuera de
 * rango: sensor desconectado o saturado). Devuelve cada resultado una sola vez. */
uint8_t MQ135_CalibracionResultado(MQ135_t *sensor);

#ifdef __cplusplus
}
#endif

#endif /* MQ135_H */
