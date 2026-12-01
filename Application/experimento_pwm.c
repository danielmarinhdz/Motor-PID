#include "experimento_pwm.h"
#include "main.h"
#include "control_velocidad.h"
#include "maquina_estados.h"
#include "calculo_rpm.h"

#include <stdio.h>
#include <string.h>

#ifndef HAL_UART_MODULE_ENABLED
#error "Activa USART2 en CubeMX: los datos del .log salen por ahi"
#endif

/* huart2 lo crea CubeMX en main.c al activar USART2; aqui solo lo usamos. */
extern UART_HandleTypeDef huart2;

/* ---------------------------------------------------------------------------
 * Constantes
 * ------------------------------------------------------------------------- */
#define TS_MS            CONTROL_VELOCIDAD_PERIODO_MS   /* periodo de muestreo = periodo del control */
#define MS_A_MUESTRAS(ms) ((ms) / TS_MS)                /* duracion en ms -> numero de muestras      */
#define TIMEOUT_TX_MS    20u

/* Codigo de cada prueba (sale en el encabezado del .log como modo=). */
#define MODO_ESCALON     1u   /* lazo abierto, consigna en % de PWM */
#define MODO_PRBS9       2u   /* lazo abierto, consigna en % de PWM */
#define MODO_ESCALON_PI  3u   /* lazo cerrado, consigna en RPM      */

/* Escalon (abierto y cerrado): 1 s en 0, luego 4 s en el nivel alto. */
#define ESC_CERO         MS_A_MUESTRAS(1000u)
#define ESC_ALTO         MS_A_MUESTRAS(4000u)
#define ESC_TOTAL        (ESC_CERO + ESC_ALTO)
#define ESC_INICIO       ESC_CERO                          /* muestra del salto */

/* PRBS9: 1.5 s en BAJO para que el motor se estabilice y luego la secuencia
 * 3 veces seguidas (3N): la 1a se descarta, la 2a identifica, la 3a valida. */
#define PRBS_CALENTAR     MS_A_MUESTRAS(1500u)
#define PRBS_BITS         511u                             /* PRBS9: 2^9 - 1    */
#define PRBS_REPETICIONES 3u
#define PRBS_TOTAL        (PRBS_CALENTAR + PRBS_REPETICIONES * PRBS_BITS * EXPERIMENTO_PRBS_BIT_MUESTRAS)
#define PRBS_INICIO       PRBS_CALENTAR                    /* muestra del primer bit */

/* Memoria para la prueba mas larga (4 bytes por muestra). Se calcula sola. */
#define MAX_MUESTRAS     ((PRBS_TOTAL > ESC_TOTAL) ? PRBS_TOTAL : ESC_TOTAL)

/* Revisiones en tiempo de compilacion: si algo esta mal, no compila. */
_Static_assert(MAX_MUESTRAS <= 20000u,
               "La prueba no cabe en la RAM (max. ~80 KB): baja EXPERIMENTO_PRBS_BIT_MUESTRAS");
_Static_assert((EXPERIMENTO_NIVEL_BAJO >= 0) && (EXPERIMENTO_NIVEL_ALTO <= 100) &&
               (EXPERIMENTO_NIVEL_BAJO < EXPERIMENTO_NIVEL_ALTO),
               "Los niveles de PWM deben cumplir 0 <= BAJO < ALTO <= 100");
_Static_assert((EXPERIMENTO_REF_RPM > 0) && (EXPERIMENTO_REF_RPM <= (int)CONTROL_VELOCIDAD_RPM_MAX),
               "EXPERIMENTO_REF_RPM debe estar entre 1 y CONTROL_VELOCIDAD_RPM_MAX");

/* ---------------------------------------------------------------------------
 * Estado del modulo (solo se usa fuera de ISR)
 * ------------------------------------------------------------------------- */
typedef enum {
    ESPERANDO,   /* motor parado, esperando el boton                  */
    CORRIENDO,   /* prueba en curso: guardando muestras en RAM        */
    VOLCANDO     /* prueba terminada: mandando las muestras por serie */
} fase_t;

typedef enum {
    AVISO_NINGUNO,
    AVISO_CORRIENDO,
    AVISO_ABORT
} aviso_t;

static fase_t   fase = ESPERANDO;
static uint8_t  modo = MODO_ESCALON;   /* prueba en curso / la que sigue        */
static uint32_t corrida = 0u;          /* numero de prueba completa o en curso  */
static uint32_t n = 0u;                /* muestras guardadas                    */
static uint32_t n_total = 0u;          /* muestras que lleva la prueba          */
static uint32_t perdidas = 0u;         /* ciclos que se rellenaron interpolando */
static uint16_t cuenta_previa = 0u;
static uint32_t idx_envio = 0u;        /* 0 = falta el encabezado; k+1 = siguiente muestra */
static aviso_t  aviso = AVISO_NINGUNO;

static uint16_t cuentas[MAX_MUESTRAS];     /* cuenta del encoder en la muestra k     */
static int16_t  consignas[MAX_MUESTRAS];   /* % de PWM (abierto) o RPM (cerrado)     */

/* PRBS9: registro de 9 bits, polinomio x^9 + x^5 + 1 (periodo 511), semilla 0x1FF. */
static uint16_t lfsr = 0x1FFu;
static uint8_t  bit_actual = 0u;

/* ---------------------------------------------------------------------------
 * Funciones privadas
 * ------------------------------------------------------------------------- */

/* Prueba con la que arranca el modulo, segun el modo de control. */
static uint8_t primera_prueba(void)
{
#if CONTROL_VELOCIDAD_MODO == MODO_LAZO_ABIERTO
    return MODO_ESCALON;
#else
    return MODO_ESCALON_PI;
#endif
}

/* Prueba que toca despues de terminar la actual. */
static uint8_t siguiente_prueba(void)
{
    if (modo == MODO_ESCALON) {
        return MODO_PRBS9;
    }
    if (modo == MODO_PRBS9) {
        return MODO_ESCALON;
    }
    return MODO_ESCALON_PI;   /* lazo cerrado: siempre el escalon del PI */
}

/* Devuelve el siguiente bit de la PRBS9 y avanza el registro. */
static uint8_t siguiente_bit(void)
{
    uint8_t bit = (uint8_t)((lfsr >> 8) & 1u);
    uint16_t realimentacion = (uint16_t)(((lfsr >> 8) ^ (lfsr >> 4)) & 1u);
    lfsr = (uint16_t)(((lfsr << 1) | realimentacion) & 0x1FFu);
    return bit;
}

/* Aplica la consigna a traves de la API publica de control_velocidad.
 * - Lazo abierto: consigna = % de PWM. Se pasa como la referencia equivalente
 *   (% * RPM_MAX / 100), que control_velocidad vuelve a convertir en el mismo %.
 * - Lazo cerrado: consigna = referencia en RPM; el PI calcula el PWM. */
static void aplicar_consigna(int16_t consigna)
{
#if CONTROL_VELOCIDAD_MODO == MODO_LAZO_ABIERTO
    (void)control_velocidad_fijar_referencia((float)consigna * CONTROL_VELOCIDAD_RPM_MAX / 100.0f);
#else
    (void)control_velocidad_fijar_referencia((float)consigna);
#endif
}

/* Consigna que toca aplicar despues de medir la muestra k.
 * Se llama UNA vez por k y en orden (la PRBS9 avanza un bit cada BIT_MUESTRAS). */
static int16_t perfil(uint32_t k)
{
    switch (modo) {
    case MODO_ESCALON:
        return (k < ESC_CERO) ? 0 : EXPERIMENTO_NIVEL_ALTO;

    case MODO_ESCALON_PI:
        return (k < ESC_CERO) ? 0 : EXPERIMENTO_REF_RPM;

    case MODO_PRBS9:
    default:
        if (k < PRBS_CALENTAR) {
            return EXPERIMENTO_NIVEL_BAJO;
        }
        if (((k - PRBS_CALENTAR) % EXPERIMENTO_PRBS_BIT_MUESTRAS) == 0u) {
            bit_actual = siguiente_bit();
        }
        return bit_actual ? EXPERIMENTO_NIVEL_ALTO : EXPERIMENTO_NIVEL_BAJO;
    }
}

/* Guarda la muestra k (cuenta medida) y decide/aplica la consigna que sigue. */
static void registrar(uint16_t cuenta)
{
    cuentas[n] = cuenta;
    consignas[n] = perfil(n);
    aplicar_consigna(consignas[n]);
    n++;
}

static void enviar(const char *texto, uint16_t largo)
{
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)texto, largo, TIMEOUT_TX_MS);
}

static void enviar_texto(const char *texto)
{
    enviar(texto, (uint16_t)strlen(texto));
}

/* Arranca una prueba nueva; la muestra 0 es la cuenta actual. */
static void empezar_prueba(uint16_t cuenta)
{
    corrida++;
    n = 0u;
    n_total = (modo == MODO_PRBS9) ? PRBS_TOTAL : ESC_TOTAL;
    perdidas = 0u;
    lfsr = 0x1FFu;
    bit_actual = 0u;
    cuenta_previa = cuenta;
    fase = CORRIENDO;
    aviso = AVISO_CORRIENDO;
    registrar(cuenta);
}

/* Escribe en 'linea' el encabezado EXP,INICIO,... y devuelve su largo. */
static int armar_encabezado(char *linea, size_t tam)
{
    uint32_t inicio = (modo == MODO_PRBS9) ? PRBS_INICIO : ESC_INICIO;
    uint32_t bit_muestras = (modo == MODO_PRBS9) ? EXPERIMENTO_PRBS_BIT_MUESTRAS : 0u;

    return snprintf(linea, tam,
                    "EXP,INICIO,run=%lu,modo=%u,bajo=%d,alto=%d,ref=%d,ts_ms=%u,n=%lu,"
                    "ini=%lu,cpv=%d,sgn=%d,bitm=%lu,perdidas=%lu\r\n",
                    (unsigned long)corrida, (unsigned)modo,
                    (int)EXPERIMENTO_NIVEL_BAJO, (int)EXPERIMENTO_NIVEL_ALTO,
                    (int)EXPERIMENTO_REF_RPM, (unsigned)TS_MS, (unsigned long)n,
                    (unsigned long)inicio,
                    (int)CALCULO_RPM_CUENTAS_POR_VUELTA, (int)CALCULO_RPM_SIGNO,
                    (unsigned long)bit_muestras, (unsigned long)perdidas);
}

/* ---------------------------------------------------------------------------
 * Funciones publicas
 * ------------------------------------------------------------------------- */

void experimento_pwm_iniciar(void)
{
    fase = ESPERANDO;
    modo = primera_prueba();
    corrida = 0u;
    aviso = AVISO_NINGUNO;
    aplicar_consigna(0);   /* el motor arranca con referencia 0 */
}

int experimento_pwm_activo(void)
{
    return (fase != ESPERANDO) ? 1 : 0;
}

void experimento_pwm_muestrear(uint16_t cuenta, uint32_t periodos)
{
    switch (fase) {
    case VOLCANDO:
        return;   /* mientras se mandan los datos no se mide nada */

    case ESPERANDO:
        /* Arranca cuando el boton azul lleva la maquina de estados a RUN. */
        if (maquina_estados_obtener() == ESTADO_RUN) {
            empezar_prueba(cuenta);
        }
        return;

    case CORRIENDO:
    default:
        break;
    }

    /* Se presiono el boton a la mitad: el motor ya esta apagado. Se descarta
     * la prueba y la siguiente pulsacion repite la misma. */
    if (maquina_estados_obtener() != ESTADO_RUN) {
        aplicar_consigna(0);
        corrida--;
        fase = ESPERANDO;
        aviso = AVISO_ABORT;
        return;
    }

    /* Normalmente periodos = 1. Si el while(1) se atraso, se rellenan las
     * muestras que faltan interpolando la cuenta, y se anotan como perdidas. */
    int32_t delta = (int16_t)(uint16_t)(cuenta - cuenta_previa);
    for (uint32_t i = 1u; (i <= periodos) && (n < n_total); ++i) {
        registrar((uint16_t)(cuenta_previa + (delta * (int32_t)i) / (int32_t)periodos));
    }
    if (periodos > 1u) {
        perdidas += periodos - 1u;
    }
    cuenta_previa = cuenta;

    /* Prueba completa: apagar el motor y pasar a mandar los datos. */
    if (n >= n_total) {
        aplicar_consigna(0);
        (void)control_velocidad_detener();   /* RUN -> IDLE, motor apagado */
        idx_envio = 0u;
        fase = VOLCANDO;
    }
}

void experimento_pwm_actualizar(void)
{
    char linea[160];
    int largo = 0;

    /* 1. Avisos cortos para capturar_serial.py (prueba empezo / se aborto). */
    if (aviso != AVISO_NINGUNO) {
        enviar_texto((aviso == AVISO_CORRIENDO) ? "EXP,CORRIENDO\r\n" : "EXP,ABORT\r\n");
        aviso = AVISO_NINGUNO;
        return;
    }
    if (fase != VOLCANDO) {
        return;
    }

    /* 2. Volcado: una linea por llamada (encabezado, muestras, FIN), para no
     *    bloquear el while(1) mucho tiempo seguido. */
    if (idx_envio == 0u) {
        largo = armar_encabezado(linea, sizeof(linea));
        idx_envio = 1u;
    } else if (idx_envio <= n) {
        uint32_t k = idx_envio - 1u;
        largo = snprintf(linea, sizeof(linea), "EXP,%lu,%d,%u\r\n",
                         (unsigned long)k, (int)consignas[k], (unsigned)cuentas[k]);
        idx_envio++;
    } else {
        enviar_texto("EXP,FIN\r\n");
        modo = siguiente_prueba();   /* la siguiente pulsacion hace la otra prueba */
        fase = ESPERANDO;
        return;
    }

    if (largo > 0) {
        enviar(linea, (uint16_t)largo);
    }
}
