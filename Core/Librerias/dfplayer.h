/**
 * dfplayer.h - DFPlayer Mini (UART 9600 8N1) con HAL, sin bloquear la lectura.
 *
 * Uso:
 *   dfplayer_init(&huart1);          // una vez; pone la UART a 9600 (lo exige el DFPlayer)
 *   ...
 *   dfplayer_update();               // en cada vuelta del while(1)
 *   if (dfplayer_listo()) {          // ya paso el arranque (~2 s) y se fijo el volumen inicial
 *       dfplayer_play_mp3(1);        // reproduce /MP3/0001.mp3 de la SD
 *       dfplayer_volumen_fade(20, 200);   // sube de a 1 cada 200 ms (no bloquea)
 *   }
 *
 * Cableado:
 *   PA9  (TX)  -> RX del DFPlayer, con una resistencia de 1k en serie
 *   PA10 (RX)  <- TX del DFPlayer
 *   VCC 5 V, GND comun, altavoz en SPK_1 / SPK_2
 *   (el pin BUSY es opcional: sin el, dfplayer_sonando() sigue el estado por software)
 *
 * SD en FAT32 con la carpeta MP3 y los archivos 0001.mp3, 0002.mp3, ...
 *
 * Cada comando son 10 bytes a 9600 baudios: bloquea ~10 ms. Para que quien use
 * esta libreria pueda descartar el audio del INMP441 sin que ella lo conozca,
 * dfplayer_hubo_envio() avisa si se mando algun comando desde la ultima consulta.
 * Hasta que dfplayer_listo() sea 1, los comandos (menos reset) se ignoran.
 */
#ifndef DFPLAYER_H
#define DFPLAYER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define DF_ARRANQUE_MS   2000U   /* el DFPlayer tarda ~2 s en leer la SD tras energizar */
#define DF_VOL_INICIAL   10U     /* volumen (0-30) con el que queda listo */

typedef struct {
    uint8_t  cmd;     /* 0x3F = inicio listo, 0x3D = termino la pista, 0x40 = error, 0x41 = ACK */
    uint16_t param;   /* en 0x3D: numero de pista; en 0x40: codigo de error */
} dfplayer_evento_t;

/* Configura la UART a 9600 y arranca la cuenta de los 2 s de espera. */
HAL_StatusTypeDef dfplayer_init(UART_HandleTypeDef *huart);

/* Llamar en cada vuelta: secuencia de arranque, fundidos de volumen,
 * eventos del DFPlayer (fin de pista, errores) y repeticion de la pista. */
void dfplayer_update(void);

void dfplayer_reset(void);
void dfplayer_volumen(uint8_t v);          /* 0-30, inmediato (cancela cualquier fundido) */
void dfplayer_play_mp3(uint16_t n);        /* /MP3/000n.mp3 */
void dfplayer_pausa(void);
void dfplayer_reanuda(void);
void dfplayer_siguiente(void);
void dfplayer_anterior(void);

/* Fundidos de volumen sin bloquear: 1 paso (de a 1 en el volumen) cada 'paso_ms'. */
void dfplayer_volumen_fade(uint8_t objetivo, uint16_t paso_ms);
void dfplayer_apagar_fade(uint16_t paso_ms);   /* baja a 0 y al llegar pausa la musica */

/* 1 = al terminar la pista se vuelve a reproducir la misma. */
void dfplayer_repetir(uint8_t on);

/* ---- Estado ---- */
uint8_t dfplayer_listo(void);              /* 1 si ya paso el arranque */
uint8_t dfplayer_sonando(void);            /* seguimiento por software (play/pausa/fin de pista) */
uint8_t dfplayer_volumen_actual(void);     /* ultimo volumen enviado */
uint8_t dfplayer_fade_activo(void);        /* 1 mientras un fundido sigue en curso */
uint8_t dfplayer_hubo_envio(void);         /* 1 si se envio algun comando desde la ultima llamada (y lo borra) */
uint32_t dfplayer_errores(void);           /* eventos 0x40 recibidos */
uint32_t dfplayer_fines(void);             /* eventos 0x3D (fin de pista) recibidos: sirve para comprobar que el modulo los envia */

/* 1 si esta sonando (pin BUSY en bajo), 0 si no. Necesita la etiqueta BusyDf en CubeMX;
 * sin ella devuelve siempre 0 (usa dfplayer_sonando()). */
uint8_t dfplayer_ocupado(void);

/* Lee lo que haya respondido el DFPlayer sin esperar.
 * Devuelve 1 si completo una trama valida y la deja en 'ev'.
 * Ojo: dfplayer_update() ya consume estos eventos; no llames a esta a la vez. */
int dfplayer_leer_evento(dfplayer_evento_t *ev);

#ifdef __cplusplus
}
#endif

#endif /* DFPLAYER_H */
