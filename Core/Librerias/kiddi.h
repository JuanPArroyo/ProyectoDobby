/**
 * kiddi.h - Comportamiento de KIDDI32 (estacion de monitoreo infantil).
 *
 * En el main:
 *   #include "kiddi.h"
 *   ...
 *   kiddi_init();            // USER CODE BEGIN 2: despues de todos los MX_xxx_Init()
 *   while (1) {
 *       kiddi_update();      // nada mas: aqui vive todo el comportamiento
 *   }
 *
 * Estados:   ARRANQUE -> VIGILANCIA -> CONSOLANDO -> ENFRIAMIENTO -> VIGILANCIA
 *            (CONSOLANDO tambien puede entrar por el modo demo 'd' durante 200 s)
 *
 * Comandos por Bluetooth (un caracter, ver kiddi.c / '?'):
 *   A auto | M manual | d demo (200 s) | N modo noche | 1-9 pista
 *   p pausa | r sigue | n sig | b ant | + - volumen | s servo | l luces
 *   c calibrar microfono | g calibrar aire limpio | ? ayuda
 *
 * Cualquier comando manual cancela el modo demo y vuelve al automatico.
 *
 * Pulsador fisico (opcional): alterna demo/auto con antirrebote.
 *   Se habilita con KIDDI_BTN_FORZAR_HABILITADO = 1 en kiddi_cfg.h
 *   (por defecto 0, no requiere hardware adicional).
 */
#ifndef KIDDI_H
#define KIDDI_H

#include "main.h"

typedef enum {
    KIDDI_ARRANQUE = 0,   /* espera al DFPlayer y mide el ruido de fondo */
    KIDDI_VIGILANCIA,     /* escucha; luz tenue; sin musica */
    KIDDI_CONSOLANDO,     /* musica + luz calida + balanceo del servo (o demo forzada) */
    KIDDI_ENFRIAMIENTO    /* fundido de salida y regreso a vigilancia */
} kiddi_estado_t;

void           kiddi_init(void);
void           kiddi_update(void);
kiddi_estado_t kiddi_estado(void);

#endif /* KIDDI_H */