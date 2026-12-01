#!/usr/bin/env python3
"""Captura los datos que manda la Nucleo por USART2 y los guarda en un archivo .log
(el que despues se abre en MATLAB).

Uso (Windows, desde la carpeta Experimento_PWM):
    LAZO ABIERTO (identificacion, escalon + PRBS9):
        python capturar_serial.py COM12 --salida datos_Daniel.log
    LAZO CERRADO (escalon de referencia con el PI, una sola prueba):
        python capturar_serial.py COM12 --salida datos_Daniel_PI.log --pruebas 1

Despues de lanzar el comando:
    1. Presiona el boton azul -> corre la prueba y luego la placa manda los datos.
    2. Espera a "Prueba completa (1 de N)".
    3. Si faltan pruebas, presiona el boton azul otra vez.
    4. Al completar las N pruebas el script se cierra solo.
Ctrl+C termina antes (lo ya recibido queda guardado).

Solo se guardan las lineas que empiezan con "EXP,"; la telemetria normal
("est=RUN rpm=...") se ignora.
"""
import argparse
import os
import sys

try:
    import serial
except ImportError:
    sys.exit("Falta pyserial. Instala con:  python -m pip install pyserial")

# Codigos de prueba que manda el firmware en el encabezado (modo=...).
NOMBRE_MODO = {
    "1": "ESCALON (lazo abierto)",
    "2": "PRBS9 (lazo abierto)",
    "3": "ESCALON DEL PI (lazo cerrado)",
}


def leer_argumentos():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("puerto", help="puerto de la Nucleo, p. ej. COM12")
    ap.add_argument("--salida", required=True, help="archivo de salida, p. ej. datos_Daniel.log")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--pruebas", type=int, default=2,
                    help="terminar tras N pruebas completas (por defecto 2)")
    ap.add_argument("--sobrescribir", action="store_true",
                    help="reemplazar el archivo si ya existe")
    return ap.parse_args()


def abrir_puerto(puerto, baud):
    try:
        return serial.Serial(puerto, baud, timeout=1)
    except serial.SerialException as e:
        sys.exit(f"No pude abrir {puerto}: {e}\n"
                 "Revisa el numero de COM y cierra cualquier otro monitor serie (VS Code, PuTTY...).")


def modo_del_encabezado(linea):
    """De 'EXP,INICIO,run=1,modo=2,...' devuelve '2'."""
    campos = dict(p.split("=", 1) for p in linea.split(",")[2:] if "=" in p)
    return campos.get("modo", "?")


def capturar(ser, archivo, pruebas):
    """Guarda las lineas EXP en 'archivo' hasta juntar 'pruebas' pruebas completas.
    Devuelve cuantas pruebas completas se guardaron."""
    completas = 0
    muestras = 0

    while completas < pruebas:
        linea = ser.readline().decode("ascii", errors="replace").strip()
        if not linea.startswith("EXP,"):
            continue                      # telemetria u otra cosa: no va al .log

        archivo.write(linea + "\n")
        archivo.flush()                   # si se corta, lo recibido ya quedo en disco

        campo = linea.split(",")[1]
        if campo.isdigit():               # EXP,<k>,<consigna>,<cuenta>
            muestras += 1
            if muestras % 500 == 0:
                print(f"  recibiendo datos... {muestras} muestras")
        elif campo == "CORRIENDO":
            print("Prueba en curso (el motor esta girando)...")
        elif campo == "INICIO":
            modo = modo_del_encabezado(linea)
            print(f"La placa esta mandando los datos de la prueba {NOMBRE_MODO.get(modo, modo)}...")
            muestras = 0
        elif campo == "ABORT":
            print("Prueba abortada (se presiono el boton a la mitad). Presiona otra vez para repetirla.")
        elif campo == "FIN":
            completas += 1
            print(f"Prueba completa ({completas} de {pruebas}).")
            if completas < pruebas:
                print("Presiona el boton azul para la siguiente prueba.")

    return completas


def main():
    args = leer_argumentos()

    if os.path.exists(args.salida) and not args.sobrescribir:
        sys.exit(f"{args.salida} ya existe. Usa otro nombre o agrega --sobrescribir para reemplazarlo.")

    ser = abrir_puerto(args.puerto, args.baud)
    print(f"Escuchando {args.puerto} a {args.baud}. Guardando en {args.salida}")
    print("Presiona el boton azul de la Nucleo para empezar la prueba.")

    with ser, open(args.salida, "w", encoding="utf-8") as archivo:
        try:
            completas = capturar(ser, archivo, args.pruebas)
        except KeyboardInterrupt:
            print(f"\nCancelado. Lo recibido hasta ahora quedo guardado en {args.salida}")
            return
    print(f"Listo. {completas} prueba(s) completa(s) guardadas en {args.salida}")


if __name__ == "__main__":
    main()
