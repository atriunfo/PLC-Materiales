#!/usr/bin/env python3
"""
ia_banco.py - Programa de la PC de análisis (IA) - Práctica 2 MM440
TECNM Campus Culiacán - Laboratorio de Automatización

Banco: S7-1214C + MICROMASTER 440 + motor de 4 polos SIN carga, con un
encoder de 400 pulsos/vuelta en el eje. En el PLC, FB_IA_Enlace copia los
datos del banco en DB_IA; este programa los lee, los compara con lo que
aprendió y escribe su resultado y el latido.

Comandos:
  leer       Lee DB_IA una vez y muestra los valores (prueba de comunicación).
  registrar  Graba datos a 10 Hz en un CSV y envía el latido (sin modelo).
  entrenar   Calcula la línea base RPM = a*Hz + b con los datos "normales".
  vigilar    Compara en vivo con la línea base; escribe resultado y latido.

Con --simulado no hace falta PLC: un modelo del banco genera los datos y
--falla permite provocar fallas para ver cómo responde el programa.

SEGURIDAD: el programa solo escribe los bytes 14...27 de DB_IA (PC_a_PLC).
Nunca escribe órdenes, consignas ni otros DB. El PLC solo MUESTRA lo que
escribe este programa: Marcha, Paro y Reset no dependen de él.

Ver LEEME.md para la preparación en TIA y el procedimiento completo.
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import random
import statistics
import struct
import sys
import time
from collections import Counter, deque
from dataclasses import asdict, dataclass, fields
from datetime import datetime
from pathlib import Path

# ---------------------------------------------------------------------------
# Distribución de DB_IA (acceso estándar). Debe coincidir con UDT_MM440.udt.
#   PLC_a_PC  bytes 0...13   el PLC escribe; la PC solo lee
#   PC_a_PLC  bytes 14...27  la PC escribe; el PLC solo lo muestra
# '>' = big-endian (orden de bytes del S7); B = byte de bits; x = relleno;
# f = Real (4 bytes); h = Int (2 bytes con signo).
# ---------------------------------------------------------------------------
OFFSET_PLC_A_PC = 0
OFFSET_PC_A_PLC = 14
FMT_PLC_A_PC = ">Bxffhh"  # bits 0.0-0.7 | Consigna_Hz | RPM | AO_Raw | Corriente_Raw
FMT_PC_A_PLC = ">hBxffh"  # Latido | Anomalia, Modelo_Listo | Puntaje | RPM_Esperadas | Codigo
TAM_PLC_A_PC = struct.calcsize(FMT_PLC_A_PC)  # 14
TAM_PC_A_PLC = struct.calcsize(FMT_PC_A_PLC)  # 14

# Códigos de diagnóstico: los mismos de UDT_IA_PC_a_PLC y Lista_IA_Codigo del HMI.
COD_NORMAL = 0
COD_RPM_BAJAS = 1
COD_RPM_CERO = 2
COD_RPM_ALTAS = 3
COD_CORRIENTE_ALTA = 4  # reservado: requiere medir la corriente (AOUT1 -> %IW66)
COD_SIN_DATOS = 9
NOMBRE_CODIGO = {
    COD_NORMAL: "sin observaciones",
    COD_RPM_BAJAS: "RPM bajas",
    COD_RPM_CERO: "RPM cero con marcha",
    COD_RPM_ALTAS: "RPM altas",
    COD_CORRIENTE_ALTA: "corriente alta",
    COD_SIN_DATOS: "sin datos",
}

RPM_POR_HZ_SINCRONO = 30.0  # 4 polos: 1800 rpm síncronas a 60 Hz
RPM_POR_HZ_GUIA = 1750.0 / 60.0  # conversión nominal que usa la guía HMI


# ---------------------------------------------------------------------------
# Datos
# ---------------------------------------------------------------------------
@dataclass
class Muestra:
    t: float  # s desde el inicio del programa (o tiempo simulado)
    marcha: bool  # Q0.0
    giro: bool  # Q0.1
    reset: bool  # Q0.2
    listo: bool  # I1.0
    sin_falla: bool  # I1.1
    usar_hmi: bool  # referencia desde el HMI
    rpm_config_ok: bool  # HSC_OK y PPR > 0
    ia_en_linea: bool  # lo calcula FB_IA_Enlace con el latido
    consigna_hz: float
    rpm: float
    ao_raw: int
    corriente_raw: int


CAMPOS_MUESTRA = [f.name for f in fields(Muestra)]
CAMPOS_BOOL = {f.name for f in fields(Muestra) if f.type in ("bool", bool)}
CAMPOS_INT = {f.name for f in fields(Muestra) if f.type in ("int", int)}


@dataclass
class Resultado:
    anomalia: bool = False
    modelo_listo: bool = False
    puntaje: float = 0.0  # 0 normal ... 1 muy anómalo (0.5 = en el límite)
    rpm_esperadas: float = 0.0
    codigo: int = COD_SIN_DATOS


def decodificar(datos: bytes, t: float) -> Muestra:
    bits, consigna, rpm, ao, corriente = struct.unpack(FMT_PLC_A_PC, bytes(datos))

    def bit(n: int) -> bool:
        return bool((bits >> n) & 1)

    return Muestra(t, bit(0), bit(1), bit(2), bit(3), bit(4), bit(5), bit(6), bit(7),
                   consigna, rpm, ao, corriente)


def codificar(latido: int, r: Resultado) -> bytes:
    bits = (1 if r.anomalia else 0) | (2 if r.modelo_listo else 0)
    # El PLC no debe recibir NaN ni infinito.
    puntaje = r.puntaje if math.isfinite(r.puntaje) else 0.0
    esperadas = r.rpm_esperadas if math.isfinite(r.rpm_esperadas) else 0.0
    return struct.pack(FMT_PC_A_PLC, latido, bits, puntaje, esperadas, r.codigo)


def decodificar_resultado(datos: bytes) -> tuple[int, Resultado]:
    latido, bits, puntaje, esperadas, codigo = struct.unpack(FMT_PC_A_PLC, bytes(datos))
    return latido, Resultado(bool(bits & 1), bool(bits & 2), puntaje, esperadas, codigo)


def siguiente_latido(latido: int) -> int:
    return (latido + 1) % 32768  # Int del S7: da la vuelta sin pasar a negativo


# ---------------------------------------------------------------------------
# Acceso al PLC real (python-snap7, PUT/GET)
# ---------------------------------------------------------------------------
class ErrorComunicacion(Exception):
    """Falla de lectura o escritura con el PLC (se reintenta)."""


class PlcSnap7:
    tiempo_real = True

    def __init__(self, ip: str, rack: int, slot: int, db: int):
        try:
            import snap7
        except ImportError:
            sys.exit("Falta python-snap7. Instálalo con:  pip install python-snap7")
        self.ip, self.rack, self.slot, self.db = ip, rack, slot, db
        self.cliente = snap7.client.Client()
        self._t0 = time.monotonic()
        try:
            self.cliente.connect(ip, rack, slot)
        except Exception as e:
            sys.exit(f"No se pudo conectar con el PLC {ip}: {e}\n"
                     "Revisa cable/switch, IP, que la PC esté en la misma subred y que la CPU "
                     "tenga habilitado 'Permitir acceso vía PUT/GET'.")
        # Lectura de prueba de los 28 bytes: falla si el número de DB es otro,
        # si el DB es más corto o si tiene acceso optimizado.
        try:
            self.cliente.db_read(db, 0, TAM_PLC_A_PC + TAM_PC_A_PLC)
        except Exception as e:
            self.cerrar()
            sys.exit(f"No se pudo leer DB{db} (28 bytes): {e}\n"
                     "Comprueba el número de DB_IA en TIA (Propiedades > General), que tenga "
                     "acceso estándar (no optimizado) y que el proyecto esté descargado.")

    def _llamar(self, funcion, *argumentos):
        """Convierte cualquier error de la biblioteca en ErrorComunicacion."""
        try:
            return funcion(*argumentos)
        except Exception as e:
            raise ErrorComunicacion(str(e)) from e

    def reconectar(self) -> None:
        try:
            self.cliente.disconnect()
        except Exception:
            pass
        try:
            self.cliente.connect(self.ip, self.rack, self.slot)
            print("[comunicación] reconectado")
        except Exception as e:
            print(f"[comunicación] sin conexión: {e}")

    def leer(self) -> Muestra:
        datos = self._llamar(self.cliente.db_read, self.db, OFFSET_PLC_A_PC, TAM_PLC_A_PC)
        return decodificar(datos, time.monotonic() - self._t0)

    def leer_resultado(self) -> tuple[int, Resultado]:
        datos = self._llamar(self.cliente.db_read, self.db, OFFSET_PC_A_PLC, TAM_PC_A_PLC)
        return decodificar_resultado(datos)

    def escribir(self, datos: bytes) -> None:
        # Una sola petición con los 14 bytes de PC_a_PLC. Nunca bytes 0...13.
        self._llamar(self.cliente.db_write, self.db, OFFSET_PC_A_PLC, bytearray(datos))

    def cerrar(self) -> None:
        try:
            self.cliente.disconnect()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Banco simulado: imita al PLC (con FB_IA_Enlace) y al banco del laboratorio
# ---------------------------------------------------------------------------
class PlcSimulado:
    """MM440 con rampa, motor de 4 polos sin carga y encoder de 400 p/rev.

    El tiempo es virtual: cada lectura avanza un periodo, así que una sesión
    de varios minutos se simula en segundos. Fallas que se pueden provocar:
      encoder    canal A desconectado: el HSC no cuenta (RPM = 0)
      filtro     filtro de I0.0 demasiado lento: pierde pulsos sobre ~3 kHz
      ppr_doble  DB_Ajustes.PPR = 200 en lugar de 400: RPM al doble
      ppr_mitad  DB_Ajustes.PPR = 800 en lugar de 400: RPM a la mitad
    """

    tiempo_real = False
    FALLAS = ("ninguna", "encoder", "filtro", "ppr_doble", "ppr_mitad")
    RAMPA_HZ_POR_S = 6.0  # MM440: P1120 = P1121 = 10 s de 0 a 60 Hz
    DESLIZAMIENTO = 0.006  # motor sin carga, ~0.6 %
    PPR_REAL = 400.0
    LIMITE_FILTRO_HZ = 3000.0
    VIGILANCIA_S = 3.0  # igual que Tiempo_Vigilancia de FB_IA_Enlace

    def __init__(self, periodo: float, falla: str = "ninguna", falla_desde: float = 0.0,
                 semilla: int = 1):
        self.periodo = periodo
        self.falla = falla
        self.falla_desde = falla_desde
        self.rng = random.Random(semilla)
        self.t = 0.0
        self.f_salida = 0.0  # frecuencia real de salida del MM440 (sigue la rampa)
        self.guion = self._guion()
        self.duracion_guion = sum(seg[0] for seg in self.guion)
        self.latido: int | None = None
        self.t_latido = -1e9
        self.latido_visto = False
        self.ultimo_resultado = bytes(TAM_PC_A_PLC)

    @staticmethod
    def _guion() -> list[tuple[float, bool, float, bool]]:
        """(duración s, marcha, consigna Hz, giro): barrido de 6 a 60 Hz en ambos sentidos."""
        g = [(3.0, False, 0.0, False)]
        for giro in (False, True):
            for hz in range(6, 61, 6):
                g.append((15.0, True, float(hz), giro))
            g.append((12.0, False, 0.0, giro))
        return g

    def _paso_guion(self, t: float) -> tuple[bool, float, bool]:
        acumulado = 0.0
        for duracion, marcha, hz, giro in self.guion:
            acumulado += duracion
            if t < acumulado:
                return marcha, hz, giro
        return False, 0.0, False

    def reconectar(self) -> None:
        pass

    def leer(self) -> Muestra:
        self.t += self.periodo
        marcha, consigna, giro = self._paso_guion(self.t)
        if consigna > 0:
            consigna += self.rng.uniform(-0.03, 0.03)  # ruido del potenciómetro
        objetivo = consigna if marcha else 0.0
        paso = self.RAMPA_HZ_POR_S * self.periodo
        self.f_salida += max(-paso, min(paso, objetivo - self.f_salida))

        rpm_eje = RPM_POR_HZ_SINCRONO * self.f_salida * (1.0 - self.DESLIZAMIENTO)
        f_encoder = rpm_eje * self.PPR_REAL / 60.0
        # El HSC mide en ventanas de 100 ms: resolución de 10 Hz (1.5 rpm).
        f_medida = max(0.0, round(f_encoder * 0.1 + self.rng.uniform(-0.5, 0.5)) / 0.1)
        ppr_config = 400.0
        if self.t >= self.falla_desde:
            if self.falla == "encoder":
                f_medida = 0.0
            elif self.falla == "filtro":
                f_medida = min(f_medida, self.LIMITE_FILTRO_HZ)
            elif self.falla == "ppr_doble":
                ppr_config = 200.0
            elif self.falla == "ppr_mitad":
                ppr_config = 800.0
        rpm = f_medida * 60.0 / ppr_config

        ia_en_linea = self.latido_visto and (self.t - self.t_latido) < self.VIGILANCIA_S
        return Muestra(t=self.t, marcha=marcha, giro=giro, reset=False, listo=True,
                       sin_falla=True, usar_hmi=False, rpm_config_ok=True,
                       ia_en_linea=ia_en_linea, consigna_hz=consigna, rpm=rpm,
                       ao_raw=round(consigna / 60.0 * 27648), corriente_raw=0)

    def leer_resultado(self) -> tuple[int, Resultado]:
        return decodificar_resultado(self.ultimo_resultado)

    def escribir(self, datos: bytes) -> None:
        latido = struct.unpack(FMT_PC_A_PLC, datos)[0]
        if self.latido is not None and latido != self.latido:
            self.t_latido = self.t
            self.latido_visto = True
        self.latido = latido
        self.ultimo_resultado = bytes(datos)

    def cerrar(self) -> None:
        pass


# ---------------------------------------------------------------------------
# Régimen permanente: solo se juzga cuando el motor ya terminó la rampa
# ---------------------------------------------------------------------------
class DetectorRegimen:
    """Decide si el motor está en régimen permanente.

    Condiciones: marcha activa desde hace al menos t_min_marcha_s, consigna
    por encima de hz_min, y durante la última ventana la consigna y las RPM
    casi no cambiaron. Durante la rampa las RPM cambian mucho, así que no se
    juzga. Se usa igual al entrenar y al vigilar. Un hueco en los datos
    (corte de comunicación) reinicia la ventana.
    """

    MAX_HUECO_S = 1.0

    def __init__(self, periodo: float, ventana_s: float = 1.5, t_min_marcha_s: float = 2.0,
                 max_var_hz: float = 0.2, max_var_rpm: float = 15.0, hz_min: float = 5.0):
        self.n = max(3, round(ventana_s / periodo))
        self.t_min_marcha_s = t_min_marcha_s
        self.max_var_hz = max_var_hz
        self.max_var_rpm = max_var_rpm
        self.hz_min = hz_min
        self.hz: deque[float] = deque(maxlen=self.n)
        self.rpm: deque[float] = deque(maxlen=self.n)
        self.giro: deque[bool] = deque(maxlen=self.n)
        self.t_inicio_marcha: float | None = None
        self.t_ultimo: float | None = None

    def actualizar(self, m: Muestra) -> bool:
        hueco = self.t_ultimo is not None and m.t - self.t_ultimo > self.MAX_HUECO_S
        self.t_ultimo = m.t
        if not m.marcha or hueco:
            self.t_inicio_marcha = None
            self.hz.clear()
            self.rpm.clear()
            self.giro.clear()
            return False
        if self.t_inicio_marcha is None:
            self.t_inicio_marcha = m.t
        self.hz.append(m.consigna_hz)
        self.rpm.append(m.rpm)
        self.giro.append(m.giro)
        if len(self.hz) < self.n or m.t - self.t_inicio_marcha < self.t_min_marcha_s:
            return False
        if m.consigna_hz < self.hz_min or len(set(self.giro)) > 1:
            return False
        tolerancia_rpm = max(self.max_var_rpm, 0.02 * statistics.fmean(self.rpm))
        return (max(self.hz) - min(self.hz) <= self.max_var_hz
                and max(self.rpm) - min(self.rpm) <= tolerancia_rpm)


# ---------------------------------------------------------------------------
# Línea base: lo que la PC "aprende"
# ---------------------------------------------------------------------------
@dataclass
class LineaBase:
    a: float  # rpm por Hz
    b: float  # rpm
    sigma: float  # dispersión de los datos normales alrededor de la recta, rpm
    tolerancia_rpm: float  # diferencia máxima considerada normal
    hz_min: float  # rango de consigna con el que se entrenó
    hz_max: float
    n_muestras: int
    archivos: list[str]
    fecha: str

    def esperadas(self, hz: float) -> float:
        return self.a * hz + self.b

    def guardar(self, ruta: str) -> None:
        with open(ruta, "w", encoding="utf-8") as f:
            json.dump(asdict(self), f, indent=2, ensure_ascii=False)

    @classmethod
    def cargar(cls, ruta: str) -> "LineaBase":
        with open(ruta, encoding="utf-8") as f:
            return cls(**json.load(f))


def ajustar_recta(xs: list[float], ys: list[float]) -> tuple[float, float, float]:
    """Mínimos cuadrados: y = a*x + b. Devuelve (a, b, sigma de los residuos)."""
    n = len(xs)
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    a = sxy / sxx
    b = my - a * mx
    residuos = [y - (a * x + b) for x, y in zip(xs, ys)]
    sigma = math.sqrt(sum(r * r for r in residuos) / (n - 2))
    return a, b, sigma


class Analizador:
    """Compara cada muestra con la línea base y produce el Resultado."""

    def __init__(self, modelo: LineaBase, detector: DetectorRegimen, n_confirmar: int = 5,
                 margen_hz: float = 1.0):
        self.modelo = modelo
        self.detector = detector
        self.n_confirmar = n_confirmar  # muestras seguidas para confirmar (5 = 0.5 s)
        self.margen_hz = margen_hz
        self.contador = 0
        self.estable = False
        self.residuo = 0.0

    def analizar(self, m: Muestra) -> Resultado:
        r = Resultado(modelo_listo=True, codigo=COD_NORMAL)
        self.estable = self.detector.actualizar(m)
        self.residuo = 0.0
        mod = self.modelo
        dentro = mod.hz_min - self.margen_hz <= m.consigna_hz <= mod.hz_max + self.margen_hz

        if not m.rpm_config_ok:  # HSC_OK = FALSE o PPR <= 0: no hay medición válida
            self.contador = 0
            r.codigo = COD_SIN_DATOS
            return r
        if m.marcha and dentro:
            r.rpm_esperadas = mod.esperadas(m.consigna_hz)
        if not self.estable:  # parado o en rampa: no se juzga
            self.contador = 0
            return r
        if not dentro:  # fuera del rango entrenado: no se extrapola
            self.contador = 0
            r.codigo = COD_SIN_DATOS
            return r

        esperadas = r.rpm_esperadas
        self.residuo = m.rpm - esperadas
        tol = mod.tolerancia_rpm
        if m.rpm < 0.1 * esperadas:
            codigo, puntaje = COD_RPM_CERO, 1.0
        else:
            puntaje = min(1.0, abs(self.residuo) / (2.0 * tol))
            if self.residuo < -tol:
                codigo = COD_RPM_BAJAS
            elif self.residuo > tol:
                codigo = COD_RPM_ALTAS
            else:
                codigo = COD_NORMAL
        r.puntaje = puntaje

        # Confirmación: la condición debe repetirse n_confirmar muestras seguidas.
        self.contador = self.contador + 1 if codigo != COD_NORMAL else 0
        if self.contador >= self.n_confirmar:
            r.anomalia = True
            r.codigo = codigo
        return r


# ---------------------------------------------------------------------------
# Utilidades
# ---------------------------------------------------------------------------
def crear_plc(args: argparse.Namespace):
    if args.simulado:
        print(f"Modo SIMULADO (falla: {args.falla}, desde t = {args.falla_desde:g} s)")
        return PlcSimulado(args.periodo, args.falla, args.falla_desde, args.semilla)
    if args.db is None:
        sys.exit("Indica el número de DB_IA con --db (TIA: DB_IA > Propiedades > General > Número).")
    return PlcSnap7(args.ip, args.rack, args.slot, args.db)


def ejecutar(plc, periodo: float, duracion: float | None, procesar) -> None:
    """Lee una muestra cada 'periodo' s y llama procesar(muestra).

    Si procesar devuelve bytes, se escriben en PC_a_PLC. Termina al cumplir
    'duracion' (None = sin límite) o con Ctrl+C.
    """
    t_siguiente = time.monotonic()
    t_inicio = None
    try:
        while True:
            try:
                m = plc.leer()
                if t_inicio is None:
                    t_inicio = m.t
                if duracion is not None and m.t - t_inicio >= duracion:
                    break
                datos = procesar(m)
                if datos is not None:
                    plc.escribir(datos)
            except ErrorComunicacion as e:
                # Sin lectura no hay latido: el PLC mostrará "IA fuera de línea".
                print(f"[comunicación] {e}. Reintento en 2 s...")
                time.sleep(2.0)
                plc.reconectar()
                t_siguiente = time.monotonic()
                continue
            if plc.tiempo_real:
                t_siguiente += periodo
                espera = t_siguiente - time.monotonic()
                if espera > 0:
                    time.sleep(espera)
                else:
                    t_siguiente = time.monotonic()  # nos atrasamos: no acumular
    except KeyboardInterrupt:
        print("\nDetenido por el usuario.")


def fila_csv(m: Muestra, etiqueta: str) -> list:
    valores = []
    for nombre in CAMPOS_MUESTRA:
        v = getattr(m, nombre)
        if isinstance(v, bool):
            v = int(v)
        elif isinstance(v, float):
            v = round(v, 3)
        valores.append(v)
    return valores + [etiqueta]


def leer_csv(ruta: str) -> list[tuple[Muestra, str]]:
    filas = []
    with open(ruta, newline="", encoding="utf-8") as f:
        for d in csv.DictReader(f):
            valores = {}
            for nombre in CAMPOS_MUESTRA:
                v = d[nombre]
                if nombre in CAMPOS_BOOL:
                    valores[nombre] = v.strip() in ("1", "True", "true")
                elif nombre in CAMPOS_INT:
                    valores[nombre] = int(float(v))
                else:
                    valores[nombre] = float(v)
            filas.append((Muestra(**valores), d.get("etiqueta", "")))
    return filas


def periodo_de(filas: list[tuple[Muestra, str]], por_defecto: float) -> float:
    difs = [b[0].t - a[0].t for a, b in zip(filas, filas[1:]) if b[0].t > a[0].t]
    return statistics.median(difs) if difs else por_defecto


# ---------------------------------------------------------------------------
# Comandos
# ---------------------------------------------------------------------------
def cmd_leer(args: argparse.Namespace) -> None:
    plc = crear_plc(args)
    m = plc.leer()
    latido, r = plc.leer_resultado()
    plc.cerrar()
    print("DB_IA.PLC_a_PC (lo que escribe el PLC):")
    for nombre in CAMPOS_MUESTRA[1:]:
        print(f"  {nombre:<15} {getattr(m, nombre)}")
    print("DB_IA.PC_a_PLC (lo que escribe la PC):")
    print(f"  {'latido':<15} {latido}")
    for nombre, valor in asdict(r).items():
        print(f"  {nombre:<15} {valor}")
    print("Comprueba que estos valores coinciden con la tabla de observación de TIA.")


def cmd_registrar(args: argparse.Namespace) -> None:
    plc = crear_plc(args)
    duracion = args.duracion
    if duracion is None and args.simulado:
        duracion = plc.duracion_guion
    latido = 0
    n = 0
    Path(args.salida).parent.mkdir(parents=True, exist_ok=True)
    with open(args.salida, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CAMPOS_MUESTRA + ["etiqueta"])

        def procesar(m: Muestra):
            nonlocal latido, n
            w.writerow(fila_csv(m, args.etiqueta))
            n += 1
            if plc.tiempo_real and n % round(5.0 / args.periodo) == 0:
                print(f"t={m.t:7.1f} s  marcha={int(m.marcha)}  consigna={m.consigna_hz:5.1f} Hz  "
                      f"RPM={m.rpm:7.1f}  IA en línea={int(m.ia_en_linea)}  muestras={n}")
                f.flush()
            if args.solo_leer:
                return None
            latido = siguiente_latido(latido)
            # Durante el registro no hay modelo: el HMI muestra "IA SIN MODELO".
            return codificar(latido, Resultado(modelo_listo=False, codigo=COD_SIN_DATOS))

        print(f"Registrando en {args.salida} con etiqueta '{args.etiqueta}'. Ctrl+C para terminar.")
        ejecutar(plc, args.periodo, duracion, procesar)
    plc.cerrar()
    print(f"Listo: {n} muestras guardadas en {args.salida}")


def cmd_entrenar(args: argparse.Namespace) -> None:
    archivos = sorted({p for patron in args.archivos for p in (glob.glob(patron) or [patron])})
    xs: list[float] = []
    ys: list[float] = []
    for ruta in archivos:
        filas = leer_csv(ruta)
        detector = DetectorRegimen(periodo_de(filas, args.periodo))
        usadas = 0
        for m, etiqueta in filas:
            if detector.actualizar(m) and m.rpm_config_ok and etiqueta == args.etiqueta:
                xs.append(m.consigna_hz)
                ys.append(m.rpm)
                usadas += 1
        print(f"  {ruta}: {len(filas)} muestras, {usadas} en régimen permanente con etiqueta "
              f"'{args.etiqueta}'")

    if len(xs) < 100:
        sys.exit(f"Datos insuficientes: {len(xs)} muestras en régimen (mínimo 100). "
                 "Registra más pasos de velocidad, de al menos 5 s cada uno.")
    if max(xs) - min(xs) < 20.0:
        sys.exit(f"El rango de consigna es muy corto ({min(xs):.1f}...{max(xs):.1f} Hz). "
                 "Registra un barrido de al menos 20 Hz, idealmente de 6 a 60 Hz.")

    a, b, sigma = ajustar_recta(xs, ys)
    # Una pasada para quitar valores aislados (p. ej. un tirón del acoplamiento).
    limite = max(5.0 * sigma, 10.0)
    pares = [(x, y) for x, y in zip(xs, ys) if abs(y - (a * x + b)) <= limite]
    descartadas = len(xs) - len(pares)
    if descartadas:
        xs, ys = [p[0] for p in pares], [p[1] for p in pares]
        a, b, sigma = ajustar_recta(xs, ys)
    tolerancia = max(args.tolerancia_min, args.k_sigma * sigma)

    modelo = LineaBase(a=a, b=b, sigma=sigma, tolerancia_rpm=tolerancia,
                       hz_min=min(xs), hz_max=max(xs), n_muestras=len(xs),
                       archivos=archivos, fecha=datetime.now().isoformat(timespec="seconds"))
    modelo.guardar(args.modelo)

    deslizamiento = 1.0 - a / RPM_POR_HZ_SINCRONO
    print()
    print(f"Muestras usadas: {len(xs)}" + (f" ({descartadas} descartadas por aisladas)" if descartadas else ""))
    print(f"Rango entrenado: {modelo.hz_min:.1f} ... {modelo.hz_max:.1f} Hz")
    print(f"Línea base: RPM = {a:.3f} * Hz {b:+.1f}")
    print(f"  síncrono teórico (4 polos): {RPM_POR_HZ_SINCRONO:.3f} * Hz  -> "
          f"deslizamiento medio aprox. {100 * deslizamiento:.2f} %")
    print(f"  a 60 Hz el modelo espera {modelo.esperadas(60.0):.0f} rpm; la guía HMI usa 1750 "
          f"(nominal con carga). Sin carga es normal medir más.")
    print(f"Dispersión (sigma): {sigma:.2f} rpm  ->  tolerancia: {tolerancia:.1f} rpm")
    print(f"Modelo guardado en {args.modelo}")


def cmd_vigilar(args: argparse.Namespace) -> None:
    modelo = LineaBase.cargar(args.modelo)
    print(f"Modelo: RPM = {modelo.a:.3f} * Hz {modelo.b:+.1f}, tolerancia {modelo.tolerancia_rpm:.1f} rpm, "
          f"rango {modelo.hz_min:.1f}...{modelo.hz_max:.1f} Hz")
    plc = crear_plc(args)
    duracion = args.duracion
    if duracion is None and args.simulado:
        duracion = plc.duracion_guion
    analizador = Analizador(modelo, DetectorRegimen(args.periodo), n_confirmar=args.confirmar)
    latido = 0
    n = 0
    evaluadas = 0
    anomalias: Counter[int] = Counter()
    ultimo_estado = None
    if args.registro:
        Path(args.registro).parent.mkdir(parents=True, exist_ok=True)
    archivo = open(args.registro, "w", newline="", encoding="utf-8") if args.registro else None
    escritor = csv.writer(archivo) if archivo else None
    if escritor:
        escritor.writerow(CAMPOS_MUESTRA + ["etiqueta", "estable", "rpm_esperadas", "residuo",
                                            "puntaje", "anomalia", "codigo"])

    def procesar(m: Muestra):
        nonlocal latido, n, evaluadas, ultimo_estado
        r = analizador.analizar(m)
        n += 1
        if analizador.estable and r.codigo != COD_SIN_DATOS:
            evaluadas += 1
        if r.anomalia:
            anomalias[r.codigo] += 1
        if escritor:
            escritor.writerow(fila_csv(m, args.etiqueta) + [
                int(analizador.estable), round(r.rpm_esperadas, 1), round(analizador.residuo, 1),
                round(r.puntaje, 3), int(r.anomalia), r.codigo])
        estado = (m.marcha, analizador.estable, r.anomalia, r.codigo)
        periodico = plc.tiempo_real and n % round(5.0 / args.periodo) == 0
        if estado != ultimo_estado or periodico:
            fase = "régimen" if analizador.estable else ("transitorio" if m.marcha else "parado")
            aviso = f"ANOMALÍA: {NOMBRE_CODIGO[r.codigo]}" if r.anomalia else NOMBRE_CODIGO[r.codigo]
            print(f"t={m.t:7.1f} s  {fase:<11} consigna={m.consigna_hz:5.1f} Hz  RPM={m.rpm:7.1f}  "
                  f"esperadas={r.rpm_esperadas:7.1f}  dif={analizador.residuo:+7.1f}  -> {aviso}")
            ultimo_estado = estado
        if args.solo_leer:
            return None
        latido = siguiente_latido(latido)
        return codificar(latido, r)

    print("Vigilando. Ctrl+C para terminar.")
    try:
        ejecutar(plc, args.periodo, duracion, procesar)
    finally:
        if archivo:
            archivo.close()
        plc.cerrar()
    print()
    print(f"Resumen: {n} muestras, {evaluadas} evaluadas en régimen permanente.")
    if anomalias:
        for codigo, cuenta in sorted(anomalias.items()):
            print(f"  anomalía '{NOMBRE_CODIGO[codigo]}' (código {codigo}): {cuenta} muestras")
    else:
        print("  sin anomalías confirmadas.")


def construir_argumentos() -> argparse.ArgumentParser:
    comun = argparse.ArgumentParser(add_help=False)
    g = comun.add_argument_group("conexión con el PLC")
    g.add_argument("--ip", default="192.168.0.1", help="IP del S7-1214C (por defecto 192.168.0.1)")
    g.add_argument("--rack", type=int, default=0)
    g.add_argument("--slot", type=int, default=1, help="S7-1200: rack 0, slot 1")
    g.add_argument("--db", type=int, help="número de DB_IA (obligatorio con PLC real)")
    g.add_argument("--periodo", type=float, default=0.1, help="s entre muestras (0.1 = 10 Hz)")
    g.add_argument("--solo-leer", action="store_true",
                   help="no escribir nada en el PLC (sin latido ni resultados)")
    s = comun.add_argument_group("banco simulado (sin PLC)")
    s.add_argument("--simulado", action="store_true", help="usar el banco simulado")
    s.add_argument("--falla", choices=PlcSimulado.FALLAS, default="ninguna")
    s.add_argument("--falla-desde", type=float, default=0.0, help="s simulados en que aparece la falla")
    s.add_argument("--semilla", type=int, default=1)

    p = argparse.ArgumentParser(
        description="PC de análisis (IA) del banco S7-1214C + MM440. Ver LEEME.md.")
    sub = p.add_subparsers(dest="comando", required=True)

    sub.add_parser("leer", parents=[comun], help="leer DB_IA una vez (prueba de comunicación)")

    r = sub.add_parser("registrar", parents=[comun], help="grabar datos en un CSV")
    r.add_argument("--salida", required=True, help="archivo CSV de salida")
    r.add_argument("--etiqueta", default="normal",
                   help="qué se está grabando: normal, encoder, ppr_doble, ... (por defecto normal)")
    r.add_argument("--duracion", type=float, help="s de registro (por defecto hasta Ctrl+C)")

    e = sub.add_parser("entrenar", help="calcular la línea base con datos normales")
    e.add_argument("archivos", nargs="+", help="CSV de registro (admite comodines: datos/normal_*.csv)")
    e.add_argument("--modelo", default="modelo.json", help="archivo de salida del modelo")
    e.add_argument("--etiqueta", default="normal", help="etiqueta de los datos a usar")
    e.add_argument("--periodo", type=float, default=0.1)
    e.add_argument("--tolerancia-min", type=float, default=15.0, help="rpm mínimas de tolerancia")
    e.add_argument("--k-sigma", type=float, default=4.0, help="tolerancia = max(mínima, k * sigma)")

    v = sub.add_parser("vigilar", parents=[comun], help="comparar en vivo con la línea base")
    v.add_argument("--modelo", default="modelo.json")
    v.add_argument("--registro", help="CSV opcional con cada muestra y su resultado")
    v.add_argument("--etiqueta", default="", help="etiqueta para el CSV de registro")
    v.add_argument("--duracion", type=float, help="s de vigilancia (por defecto hasta Ctrl+C)")
    v.add_argument("--confirmar", type=int, default=5,
                   help="muestras seguidas para confirmar una anomalía (5 = 0.5 s)")
    return p


def main() -> None:
    args = construir_argumentos().parse_args()
    {"leer": cmd_leer, "registrar": cmd_registrar,
     "entrenar": cmd_entrenar, "vigilar": cmd_vigilar}[args.comando](args)


if __name__ == "__main__":
    main()
