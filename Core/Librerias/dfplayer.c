/**
 * dfplayer.c - DFPlayer Mini (UART 9600 8N1).
 *
 * Trama de 10 bytes: 7E FF 06 CMD FB P1 P2 CHK_H CHK_L EF
 *   FB  = 0 (sin respuesta de confirmacion)
 *   CHK = 0 - (FF + 06 + CMD + FB + P1 + P2), 16 bits, byte alto primero
 */
#include "dfplayer.h"

#define DF_CMD_SIGUIENTE   0x01
#define DF_CMD_ANTERIOR    0x02
#define DF_CMD_VOLUMEN     0x06
#define DF_CMD_RESET       0x0C
#define DF_CMD_REANUDAR    0x0D
#define DF_CMD_PAUSA       0x0E
#define DF_CMD_CARPETA_MP3 0x12

#define DF_EVT_FIN_PISTA   0x3D
#define DF_EVT_ERROR       0x40

static UART_HandleTypeDef *s_huart = NULL;
static uint8_t  s_rx[10];
static uint8_t  s_rx_n = 0;
static uint32_t s_rx_t = 0;

/* estado de la libreria */
static uint8_t  s_etapa = 0;            /* 0 esperando arranque, 1 volumen enviado, 2 listo */
static uint32_t s_t_init = 0;           /* instante de dfplayer_init */
static uint32_t s_t_etapa = 0;
static uint8_t  s_vol = DF_VOL_INICIAL; /* ultimo volumen enviado */
static uint8_t  s_vol_obj = DF_VOL_INICIAL;
static uint16_t s_fade_ms = 150;
static uint32_t s_t_fade = 0;
static uint8_t  s_pausar_al_cero = 0;
static uint8_t  s_sonando = 0;
static uint8_t  s_repetir = 0;
static uint16_t s_pista = 0;            /* ultima pista pedida con play_mp3 (0 = desconocida) */
static uint32_t s_t_fin = 0;
static uint8_t  s_hubo_envio = 0;
static uint32_t s_errores = 0;
static uint32_t s_fines = 0;            /* eventos de fin de pista recibidos (diagnostico) */

static void enviar(uint8_t cmd, uint16_t param)
{
    if (s_huart == NULL) return;

    uint8_t f[10];
    f[0] = 0x7E;
    f[1] = 0xFF;
    f[2] = 0x06;
    f[3] = cmd;
    f[4] = 0x00;
    f[5] = (uint8_t)(param >> 8);
    f[6] = (uint8_t)(param & 0xFFU);

    uint16_t sum = 0;
    for (uint8_t i = 1; i <= 6U; i++) sum += f[i];
    uint16_t chk = (uint16_t)(0U - sum);

    f[7] = (uint8_t)(chk >> 8);
    f[8] = (uint8_t)(chk & 0xFFU);
    f[9] = 0xEF;

    HAL_UART_Transmit(s_huart, f, 10, 100);
    s_hubo_envio = 1;                      /* bloqueo de ~10 ms: se lo avisa a quien pregunte */
}

HAL_StatusTypeDef dfplayer_init(UART_HandleTypeDef *huart)
{
    if (huart == NULL) return HAL_ERROR;

    huart->Init.BaudRate = 9600;                 /* el DFPlayer solo habla a 9600 */
    if (HAL_UART_Init(huart) != HAL_OK) return HAL_ERROR;

    s_huart = huart;
    s_rx_n  = 0;
    s_etapa = 0;
    s_t_init = HAL_GetTick();
    s_vol = s_vol_obj = DF_VOL_INICIAL;
    s_pausar_al_cero = 0;
    s_sonando = 0;
    s_repetir = 0;
    s_pista   = 0;
    s_hubo_envio = 0;
    s_errores = 0;
    s_fines = 0;
    return HAL_OK;
}

/* ---- Comandos (se ignoran hasta que el DFPlayer este listo) ---------------- */
void dfplayer_reset(void)                 { enviar(DF_CMD_RESET, 0); }

void dfplayer_volumen(uint8_t v)
{
    if (s_etapa < 2U) return;
    if (v > 30U) v = 30U;
    s_vol = s_vol_obj = v;
    s_pausar_al_cero = 0;                      /* un volumen directo cancela el fundido */
    enviar(DF_CMD_VOLUMEN, v);
}

void dfplayer_play_mp3(uint16_t n)
{
    if (s_etapa < 2U) return;
    s_pista = n;
    s_sonando = 1;
    enviar(DF_CMD_CARPETA_MP3, n);
}

void dfplayer_pausa(void)
{
    if (s_etapa < 2U) return;
    s_sonando = 0;
    enviar(DF_CMD_PAUSA, 0);
}

void dfplayer_reanuda(void)
{
    if (s_etapa < 2U) return;
    s_sonando = 1;
    enviar(DF_CMD_REANUDAR, 0);
}

void dfplayer_siguiente(void)
{
    if (s_etapa < 2U) return;
    s_pista = 0;                               /* ya no se sabe cual suena: no se repite a ciegas */
    s_sonando = 1;
    enviar(DF_CMD_SIGUIENTE, 0);
}

void dfplayer_anterior(void)
{
    if (s_etapa < 2U) return;
    s_pista = 0;
    s_sonando = 1;
    enviar(DF_CMD_ANTERIOR, 0);
}

/* ---- Fundidos y repeticion ------------------------------------------------- */
void dfplayer_volumen_fade(uint8_t objetivo, uint16_t paso_ms)
{
    if (objetivo > 30U) objetivo = 30U;
    s_vol_obj = objetivo;
    s_fade_ms = (paso_ms == 0U) ? 1U : paso_ms;
    s_pausar_al_cero = 0;
}

void dfplayer_apagar_fade(uint16_t paso_ms)
{
    s_vol_obj = 0;
    s_fade_ms = (paso_ms == 0U) ? 1U : paso_ms;
    s_pausar_al_cero = 1;
}

void dfplayer_repetir(uint8_t on) { s_repetir = on ? 1U : 0U; }

/* ---- Estado ---------------------------------------------------------------- */
uint8_t  dfplayer_listo(void)           { return (s_etapa >= 2U) ? 1U : 0U; }
uint8_t  dfplayer_sonando(void)         { return s_sonando; }
uint8_t  dfplayer_volumen_actual(void)  { return s_vol; }
uint8_t  dfplayer_fade_activo(void)     { return (s_vol != s_vol_obj || s_pausar_al_cero) ? 1U : 0U; }
uint32_t dfplayer_errores(void)         { return s_errores; }
uint32_t dfplayer_fines(void)           { return s_fines; }

uint8_t dfplayer_hubo_envio(void)
{
    uint8_t h = s_hubo_envio;
    s_hubo_envio = 0;
    return h;
}

uint8_t dfplayer_ocupado(void)
{
#ifdef BusyDf_Pin
    return (HAL_GPIO_ReadPin(BusyDf_GPIO_Port, BusyDf_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
#else
    return 0U;
#endif
}

int dfplayer_leer_evento(dfplayer_evento_t *ev)
{
    if (s_huart == NULL || ev == NULL) return 0;

    if (__HAL_UART_GET_FLAG(s_huart, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(s_huart);
        s_rx_n = 0;
    }

    while (__HAL_UART_GET_FLAG(s_huart, UART_FLAG_RXNE)) {
        uint8_t b = (uint8_t)(s_huart->Instance->DR & 0xFFU);
        s_rx_t = HAL_GetTick();

        if (s_rx_n == 0U && b != 0x7EU) continue;   /* esperar inicio de trama */
        s_rx[s_rx_n++] = b;

        if (s_rx_n == 10U) {
            s_rx_n = 0;
            if (s_rx[9] == 0xEFU) {
                ev->cmd   = s_rx[3];
                ev->param = (uint16_t)(((uint16_t)s_rx[5] << 8) | s_rx[6]);
                return 1;
            }
        }
    }

    /* trama a medias que no se completo: descartarla */
    if (s_rx_n != 0U && (HAL_GetTick() - s_rx_t) > 50U) s_rx_n = 0;
    return 0;
}

/* ---- Tarea periodica ------------------------------------------------------- */
void dfplayer_update(void)
{
    if (s_huart == NULL) return;
    uint32_t now = HAL_GetTick();

    /* 1) arranque sin bloquear: ~2 s, luego fija el volumen inicial y espera 300 ms */
    if (s_etapa == 0U) {
        if ((now - s_t_init) >= DF_ARRANQUE_MS) {
            enviar(DF_CMD_VOLUMEN, DF_VOL_INICIAL);
            s_vol = s_vol_obj = DF_VOL_INICIAL;
            s_t_etapa = now;
            s_etapa = 1;
        }
    } else if (s_etapa == 1U) {
        if ((now - s_t_etapa) >= 300U) s_etapa = 2;
    }

    /* 2) eventos del DFPlayer: fin de pista (repetir) y errores */
    dfplayer_evento_t ev;
    if (dfplayer_leer_evento(&ev)) {
        if (ev.cmd == DF_EVT_FIN_PISTA) {
            s_fines++;
            uint8_t duplicado = ((now - s_t_fin) < 500U);   /* algunos modulos lo avisan dos veces */
            s_t_fin = now;
            s_sonando = 0;
            if (s_etapa >= 2U && !duplicado && s_repetir && s_pista != 0U) {
                enviar(DF_CMD_CARPETA_MP3, s_pista);
                s_sonando = 1;
            }
        } else if (ev.cmd == DF_EVT_ERROR) {
            s_errores++;
        }
    }

    if (s_etapa < 2U) return;

    /* 3) fundido de volumen: un paso de a 1 cada s_fade_ms */
    if (s_vol != s_vol_obj) {
        if ((now - s_t_fade) >= s_fade_ms) {
            s_t_fade = now;
            if (s_vol < s_vol_obj) s_vol++; else s_vol--;
            enviar(DF_CMD_VOLUMEN, s_vol);
        }
    } else if (s_pausar_al_cero && s_vol == 0U) {
        /* el fundido de salida termino: ahora si se pausa la musica */
        s_pausar_al_cero = 0;
        s_sonando = 0;
        enviar(DF_CMD_PAUSA, 0);
    }
}
