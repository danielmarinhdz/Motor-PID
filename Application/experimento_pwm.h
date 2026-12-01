#ifndef EXPERIMENTO_PWM_H
#define EXPERIMENTO_PWM_H

#include <stdint.h>

/* Capa Application. Unico trabajo: correr las pruebas del motor, guardar las
 * muestras en RAM y, al terminar, mandarlas por el puerto serie para que
 * capturar_serial.py las guarde en un .log (que luego se abre en MATLAB).
 *
 * Que prueba se corre depende de CONTROL_VELOCIDAD_MODO (control_velocidad.h):
 *
 *   LAZO ABIERTO (identificacion de la planta -> G(s) en MATLAB)
 *     1a pulsacion del boton azul -> ESCALON: 1 s en 0 %, luego 4 s en NIVEL_ALTO.
 *     2a pulsacion del boton azul -> PRBS9: 1.5 s en NIVEL_BAJO, luego 3 veces
 *                                   la secuencia de 511 bits entre BAJO y ALTO.
 *     (despues vuelve a alternar: escalon, PRBS9, escalon, ...)
 *
 *   LAZO CERRADO (resultados del PI)
 *     Cada pulsacion -> ESCALON DE REFERENCIA: 1 s en 0 RPM, luego 4 s en
 *                       EXPERIMENTO_REF_RPM. El PI decide el PWM.
 *
 * COMO FUNCIONA
 *   - En CADA ciclo de control (10 ms) guarda en RAM la cuenta del encoder y
 *     la consigna aplicada. Durante la prueba NO manda nada por el puerto
 *     serie, asi el muestreo queda parejo.
 *   - Al terminar apaga el motor y manda todo por USART2 (115200 8N1):
 *
 *       EXP,INICIO,run=1,modo=1,bajo=38,alto=74,ref=200,ts_ms=10,n=500,ini=100,cpv=685,sgn=-1,bitm=0,perdidas=0
 *       EXP,0,0,51234        <- EXP,<muestra k>,<consigna>,<cuenta del encoder>
 *       ...
 *       EXP,FIN
 *
 *     t = k x ts_ms. La consigna es la que se aplica DESPUES de medir la
 *     muestra k y hasta la k+1:
 *       modo=1 (escalon) y modo=2 (PRBS9): consigna = % de PWM.
 *       modo=3 (escalon del PI):           consigna = referencia en RPM.
 *     Las RPM se calculan en MATLAB a partir de la cuenta:
 *       rpm[k] = sgn * (cuenta[k] - cuenta[k-1]) / cpv * 60 / (ts_ms / 1000)
 *     (la resta en 16 bits, para que el desbordamiento 65535 -> 0 no estorbe).
 *   - Presionar el boton a la mitad aborta ("EXP,ABORT"); la siguiente
 *     pulsacion repite la MISMA prueba.
 *
 * Solo usa la API publica de control_velocidad y maquina_estados.
 */

/* ---------------------------------------------------------------------------
 * VALORES DE LA PRUEBA: cada integrante pone aqui los suyos, compila y flashea.
 * ------------------------------------------------------------------------- */
//Valores de PWM de Daniel : 38% y 74%
#define EXPERIMENTO_NIVEL_BAJO   38   /* [% de PWM] nivel bajo de la PRBS9           */
#define EXPERIMENTO_NIVEL_ALTO   74   /* [% de PWM] escalon y nivel alto de la PRBS9 */

/* Referencia del escalon en LAZO CERRADO [RPM], entre 0 y CONTROL_VELOCIDAD_RPM_MAX. */
#define EXPERIMENTO_REF_RPM      200

/* Duracion de cada bit de la PRBS9, en ciclos de control. Con 3 ciclos de
 * 10 ms son 30 ms por bit (del orden de la constante de tiempo del motor). */
#define EXPERIMENTO_PRBS_BIT_MUESTRAS  3

/* Deja el modulo en espera y la referencia en 0.
 * Cuando: una vez en main.c, DESPUES de control_velocidad_iniciar(). */
void experimento_pwm_iniciar(void);

/* Gancho de muestreo. Lo llama control_velocidad_ejecutar() cada vez que pasan
 * uno o mas ciclos de control (nunca desde una ISR), ANTES de actuar.
 * Recibe: cuenta = cuenta del encoder tomada por la ISR de TIM2;
 *         periodos = ciclos transcurridos desde la ultima llamada (normalmente 1). */
void experimento_pwm_muestrear(uint16_t cuenta, uint32_t periodos);

/* Envio por serie, una linea por llamada. Cuando: en cada vuelta del while(1),
 * nunca desde una ISR. Regresa de inmediato si no hay nada que enviar. */
void experimento_pwm_actualizar(void);

/* Devuelve: 1 mientras una prueba corre o se estan enviando los datos, 0 si no.
 * Para que main.c silencie la telemetria normal y no se mezcle con los datos. */
int experimento_pwm_activo(void);

#endif
