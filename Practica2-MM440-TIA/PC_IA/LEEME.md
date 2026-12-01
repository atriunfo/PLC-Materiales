# PC de análisis (IA) — Práctica 2 MM440

TECNM Campus Culiacán · Laboratorio de Automatización
Banco: S7-1214C + MICROMASTER 440 + motor de 4 polos **sin carga**, con encoder de 400 pulsos/vuelta en el eje.

`ia_banco.py` lee los datos del banco que el PLC deja en `DB_IA`, aprende cómo se comporta el motor cuando todo está bien y avisa en el TP700 cuando ve algo distinto.

> **La IA solo informa.** El programa escribe únicamente los bytes 14…27 de `DB_IA`
> (latido y resultado). No escribe órdenes, consignas ni otros DB. Marcha, Paro, Reset,
> Listo y SinFalla funcionan igual con o sin la PC. Un aviso de anomalía **no es una protección**.

Estado: probado con el banco simulado y contra un PLC S7 emulado con python-snap7 3.7.
**Falta probarlo con la S7-1214C real.**

---

## 1. Requisitos

- PC con Python 3.10 o superior (Windows o Linux) en la misma red que el PLC, por ejemplo con IP 192.168.0.10.
- Instalar la biblioteca de comunicación:
  ```
  pip install -r requirements.txt
  ```
  En Windows, si `python` no se reconoce, usa `py` en lugar de `python` en todos los comandos.

## 2. Preparación en TIA Portal

1. Genera los bloques desde las fuentes de la carpeta superior, en este orden:
   `UDT_MM440.udt` → `DB_Globales.db` → `FB_MM440.scl` → `FB_IA_Enlace.scl`.
2. Llama a `FB_IA_Enlace` en OB1 **después** de `FB_MM440`. La llamada completa está en el encabezado de `FB_IA_Enlace.scl`.
3. Anota el **número de `DB_IA`** (DB_IA → Propiedades → General). Debe tener acceso estándar (no optimizado), como viene en la fuente.
   Conviene que `DB_IA` sea el único DB con acceso estándar: así, si se escribe mal el número, la lectura falla en lugar de tocar otro DB.
4. En la CPU: Propiedades → Protección y seguridad → Mecanismos de conexión → activa **«Permitir acceso vía comunicación PUT/GET del interlocutor remoto»**.
   PUT/GET no tiene contraseña: úsalo solo en la red aislada del laboratorio.
5. Compila y carga, con el motor detenido.
6. En el TP700, crea las variables y listas de textos de la tabla «IA» que aparecen en el encabezado de `FB_IA_Enlace.scl`.

## 3. Uso paso a paso

Los ejemplos usan `--db 10`; pon el número real de tu `DB_IA`. Si el PLC no tiene la IP 192.168.0.1, agrega `--ip`.

### Paso 0 — Probar sin hardware (opcional)
```
python ia_banco.py registrar --simulado --salida sim/normal_1.csv
python ia_banco.py entrenar "sim/normal_*.csv" --modelo sim/modelo.json
python ia_banco.py vigilar --simulado --modelo sim/modelo.json
python ia_banco.py vigilar --simulado --falla encoder --falla-desde 100 --modelo sim/modelo.json
```
Fallas simuladas disponibles: `encoder`, `filtro`, `ppr_doble`, `ppr_mitad`.

### Paso 1 — Probar la comunicación
```
python ia_banco.py leer --db 10
```
Compara lo que muestra con una tabla de observación en TIA: Marcha, consigna, RPM, etc.

### Paso 2 — Grabar datos normales
```
python ia_banco.py registrar --db 10 --salida datos/normal_01.csv
```
Mientras graba:
- En el TP700 debe aparecer **«IA SIN MODELO»**. Eso confirma que el latido llega al PLC.
- Haz un **barrido de 6 a 60 Hz en pasos de 6 Hz** (con el potenciómetro o escribiendo RPM en el HMI) y espera **al menos 10 s** en cada paso.
- Repite el barrido en **reversa**: detén el motor, cambia el selector y arranca de nuevo.
- Termina con Ctrl+C.

Graba 2 o 3 sesiones (`normal_02.csv`, …), mejor en días distintos o con el motor frío y caliente.

### Paso 3 — Entrenar (calcular la línea base)
```
python ia_banco.py entrenar "datos/normal_*.csv" --modelo modelo.json
```
Revisa el resumen. En un motor de 4 polos sin carga se espera algo como:
- `RPM ≈ 29.8 × Hz`, con un deslizamiento menor al 1 %;
- unas 1790 rpm a 60 Hz. La guía usa 1750 porque es el valor nominal **con carga**; sin carga es normal medir más (875 rpm solicitadas → unas 895 medidas);
- una dispersión (sigma) de pocas rpm.

### Paso 4 — Vigilar
```
python ia_banco.py vigilar --db 10 --modelo modelo.json --registro datos/vigilancia_01.csv
```
El TP700 muestra «IA: NORMAL» o «IA: ANOMALÍA» con su código. Si cierras el programa, a los 3 s aparece «IA FUERA DE LÍNEA» y el banco sigue funcionando igual.

## 4. Cómo decide

| Concepto | Regla |
|---|---|
| Régimen permanente | Marcha activa desde hace ≥ 2 s, consigna ≥ 5 Hz, mismo sentido de giro y, en los últimos 1.5 s, la consigna varió ≤ 0.2 Hz y las RPM ≤ máx(15 rpm, 2 %). Solo se juzga en régimen: durante rampas, con el motor parado o fuera del rango entrenado, no. |
| RPM esperadas | `a × Hz + b`, la recta aprendida con los datos normales |
| Tolerancia | máx(15 rpm, 4 × sigma) |
| Confirmación | La condición debe repetirse 5 muestras seguidas (0.5 s) |
| Puntaje | \|diferencia\| / (2 × tolerancia), máximo 1. Un valor de 0.5 está justo en el límite. |

## 5. Códigos (banco sin carga)

| Código | Texto | Causas probables sin carga |
|---|---|---|
| 0 | Sin observaciones | — |
| 1 | RPM bajas | Pulsos perdidos: filtro de I0.0 demasiado lento, señal del encoder débil o con ruido, PPR configurado mayor que el real, acoplamiento que patina |
| 2 | RPM cero con marcha | Encoder desconectado o sin alimentación, HSC sin configurar, filtro muy lento, acoplamiento suelto… **o el motor realmente no gira**. Hay que revisar. |
| 3 | RPM altas | PPR configurado menor que el real, conteo ×2/×4, ruido eléctrico que agrega pulsos |
| 4 | Corriente alta | Reservado: requiere medir la corriente (AOUT1 del MM440 → %IW66) |
| 9 | Sin datos | `HSC_OK = FALSE`, o consigna fuera del rango con que se entrenó |

## 6. Fallas que se pueden provocar sin riesgo

Con el banco sin carga, estas fallas sirven para ver la detección. Haz cada cambio **con el motor detenido**, arranca, observa y después **restablece** el valor y verifica que vuelva «IA: NORMAL».
Si quieres grabarlas para clasificarlas más adelante, usa `registrar --etiqueta <nombre>`.

| Falla | Cómo provocarla | Resultado esperado |
|---|---|---|
| PPR al doble | `DB_Ajustes.PPR = 200` desde una tabla de observación | Código 3 |
| PPR a la mitad | `DB_Ajustes.PPR = 800` | Código 1 |
| Filtro de I0.0 lento | Pon el filtro de I0.0 en su valor por defecto (6.4 ms), compila y carga | Código 2 |
| Encoder desconectado | **Con el banco desenergizado**, desconecta el canal A; energiza y arranca | Código 2 |
| HSC no validado | `DB_Ajustes.HSC_OK = FALSE` | Código 9 (sin datos) |

**No** frenes el eje con la mano, no toques el acoplamiento mientras gira y no desconectes cables con el equipo energizado.

## 7. Limitaciones

- El modelo solo conoce el comportamiento **sin carga**. Si luego se acopla una carga, las RPM bajan por el deslizamiento (hasta unas 40 rpm a 60 Hz), lo que daría código 1: **vuelve a entrenar** con la nueva condición.
- El canal A del encoder no indica el sentido de giro; el sentido que se ve es el ordenado (Q0.1).
- Sin medición de corriente, el código 4 no se usa.
- Para la comunicación se usa PUT/GET. Para una red que no sea la del laboratorio, conviene OPC UA.

## 8. Archivos

| Archivo | Contenido |
|---|---|
| `ia_banco.py` | Programa: `leer`, `registrar`, `entrenar`, `vigilar` (`python ia_banco.py <comando> -h` muestra la ayuda) |
| `requirements.txt` | Dependencia: python-snap7 |
| `LEEME.md` | Este documento |
