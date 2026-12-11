# PC de análisis (IA) — Práctica 2 MM440 · versión 2 (con carga)

TECNM Campus Culiacán · Laboratorio de Automatización
Banco: S7-1214C + MICROMASTER 440 (220 V) + motor Siemens GP10 de 1 HP, cargado con el generador **ME-5003** y el
**módulo de resistencias iTK**. El encoder (400 pulsos/vuelta) está en el eje trasero del generador.
El montaje y el cableado de la carga están en `../Carga_ME5003.pdf`.

`ia_banco.py` lee los datos del banco que el PLC deja en `DB_IA`, incluida la **carga que el operador captura en el
TP700**. Aprende cuántas RPM son normales para cada velocidad y cada carga, y avisa en el TP700 cuando ve algo distinto.

> **La IA solo informa.** El programa escribe únicamente los bytes 16…33 de `DB_IA` (latido y resultado).
> No escribe órdenes, consignas ni otros DB. Marcha, Paro, Reset, Listo y SinFalla funcionan igual con o sin
> la PC. Un aviso de anomalía **no es una protección**.

Estado: probado con el banco simulado y contra un PLC S7 emulado con python-snap7 3.7.
**Falta probarlo con la S7-1214C real.**

---

## Qué cambió en la versión 2

| Parte | Cambio |
|---|---|
| `UDT_MM440.udt` | `UDT_HMI_Motor` agrega `Carga_Unidades`; `DB_IA` pasa de 28 a **34 bytes** (`Carga_Unidades` y `Carga_Estimada`) |
| `FB_IA_Enlace.scl` (1.1) | Entrada `Carga_Unidades`, salida `Carga_Estimada_Mostrada` |
| TP700 | Campo para capturar la carga; campo con la carga estimada; código 5 en la lista de textos |
| `ia_banco.py` | Modelo con carga, código 5, juicio con el promedio de 1.5 s, tolerancia de 4 rpm |

Los CSV y modelos de la versión 1 se siguen pudiendo leer: un CSV sin columna de carga se toma como carga 0.

## 1. Requisitos

- PC con Python 3.10 o superior (Windows o Linux) en la misma red que el PLC, por ejemplo con IP 192.168.0.10.
- `pip install -r requirements.txt` (python-snap7). En Windows, si `python` no se reconoce, usa `py`.

## 2. Preparación en TIA Portal

1. Genera los bloques desde las fuentes de la carpeta superior, en este orden:
   `UDT_MM440.udt` → `DB_Globales.db` → `FB_MM440.scl` → `FB_IA_Enlace.scl`.
   Al generar de nuevo los DB, TIA les devuelve sus valores de arranque.
2. En OB1, después de `FB_MM440`, llama a `FB_IA_Enlace` con el pin nuevo
   `Carga_Unidades := "DB_HMI".Carga_Unidades` (llamada completa en el encabezado de `FB_IA_Enlace.scl`).
3. Anota el **número de `DB_IA`** (Propiedades → General). Debe tener acceso estándar. Conviene que sea el único DB
   con acceso estándar: así, un número equivocado da error en lugar de tocar otro DB.
4. CPU: Propiedades → Protección y seguridad → Mecanismos de conexión → **«Permitir acceso vía comunicación PUT/GET
   del interlocutor remoto»**. Solo en la red aislada del laboratorio.
5. En el MM440: **P1300 = 0** (V/f) y **P1335 = 0** (sin compensación de deslizamiento). Si el variador compensa el
   deslizamiento, la carga casi no se nota en las RPM y la IA no puede verla.
6. TP700 (tabla «IA» del encabezado de `FB_IA_Enlace.scl`):
   - **Campo de entrada/salida `Carga_Unidades`** → `"DB_HMI".Carga_Unidades`, límites 0–10, título «CARGA (unidades)».
   - Campo de salida `IA_Carga_Estimada` → `"DB_IA_Enlace".Carga_Estimada_Mostrada` (−1 = sin estimación).
   - En `Lista_IA_Codigo`, agrega **5 = CARGA CAPTURADA NO ACTÚA**.
7. Compila y carga, con el motor detenido.

## 3. La carga y su captura

Una unidad = una resistencia de 1200 Ω del módulo = 0.1 A y 12 W a 120 V. La tabla de combinaciones (0 a 10
unidades) está en `Carga_ME5003.pdf`, sección 5. **Nunca más de 10 unidades (1.0 A).**

Antes de cada prueba, con el motor detenido:
1. Conecta en el módulo la combinación de resistencias.
2. **Captura en el TP700 las unidades conectadas.**
3. Arranca.

Si la captura no coincide con lo conectado, la IA dará avisos falsos o aprenderá mal.

## 4. Uso paso a paso

Los ejemplos usan `--db 10`; pon el número real de tu `DB_IA`. Si el PLC no tiene la IP 192.168.0.1, agrega `--ip`.

### Paso 0 — Probar sin hardware (opcional)
```
python ia_banco.py registrar --simulado --salida sim/normal_1.csv
python ia_banco.py registrar --simulado --semilla 2 --salida sim/normal_2.csv
python ia_banco.py entrenar "sim/normal_*.csv" --modelo sim/modelo.json
python ia_banco.py vigilar --simulado --modelo sim/modelo.json
python ia_banco.py vigilar --simulado --falla carga_abierta --falla-desde 100 --modelo sim/modelo.json
```
El banco simulado recorre de 6 a 60 Hz en ambos sentidos con 0, 3, 6 y 10 unidades.
Fallas simuladas: `encoder`, `filtro`, `ppr_doble`, `ppr_mitad`, `carga_abierta`, `rozamiento`.

### Paso 1 — Probar la comunicación
```
python ia_banco.py leer --db 10
```
Compara con una tabla de observación en TIA: marcha, consigna, RPM y **carga_u** (lo capturado en el TP700).

### Paso 2 — Grabar datos normales, con varias cargas
Una sesión por nivel de carga, por ejemplo 0, 3, 6 y 10 unidades (más niveles es mejor):
```
python ia_banco.py registrar --db 10 --salida datos/normal_u0.csv
python ia_banco.py registrar --db 10 --salida datos/normal_u3.csv
...
```
En cada sesión:
- En el TP700 debe aparecer **«IA SIN MODELO»**, lo que confirma que llega el latido.
- Haz un **barrido de 6 a 60 Hz en pasos de 6 Hz**, esperando **al menos 10 s** en cada paso.
- Repite el barrido en reversa.

Usa la etiqueta `normal` (la de por defecto) para todo lo que esté bien conectado; la carga va en su propia columna.

### Paso 3 — Entrenar
```
python ia_banco.py entrenar "datos/normal_*.csv" --modelo modelo.json
```
El resumen muestra la línea base `RPM = a·Hz + b + c·(unidades·Hz)`. En este banco se espera:

| Término | Valor esperado | Significado |
|---|---|---|
| `a` | ≈ 30 rpm/Hz | Velocidad síncrona del motor de 4 polos |
| `b` | unas rpm negativas | Deslizamiento por fricción (ventilador, rodamientos, generador) |
| `c` | negativo, ≈ −0.02 | Cada unidad de carga resta ≈ 1.25 rpm a 60 Hz y la mitad a 30 Hz |

Si `c` sale positivo, alguna sesión se capturó con la carga equivocada.

### Paso 4 — Vigilar
```
python ia_banco.py vigilar --db 10 --modelo modelo.json --registro datos/vigilancia_01.csv
```
El TP700 muestra «IA: NORMAL» o «IA: ANOMALÍA» con su código, y la **carga estimada**: las unidades que explican las
RPM medidas. Debe parecerse a la capturada; a menos de 20 Hz no se estima porque la diferencia es muy pequeña.

## 5. Cómo decide

| Concepto | Regla |
|---|---|
| Régimen permanente | Marcha ≥ 2 s, consigna ≥ 5 Hz, mismo giro y misma carga, y en los últimos 1.5 s la consigna varió ≤ 0.2 Hz y las RPM ≤ 6 rpm (`--max-var-rpm`) |
| RPM esperadas | `a·Hz + b + c·(unidades·Hz)` con la carga capturada |
| Juicio | Con el promedio de la ventana de 1.5 s |
| Tolerancia | máx(4 rpm, 4 × sigma) (`--tolerancia-min`, `--k-sigma`) |
| Confirmación | 5 muestras seguidas (0.5 s) |
| Carga estimada | `(RPM − a·Hz − b) / (c·Hz)`, desde 20 Hz |
| Sin juicio | Parado, en rampa, fuera del rango de Hz entrenado o con una carga fuera de lo entrenado (código 9) |

## 6. Códigos

| Código | Texto | Causas probables |
|---|---|---|
| 0 | Sin observaciones | — |
| 1 | RPM bajas | Más carga o más fricción que la capturada: rozamiento, desalineación, rodamiento; carga capturada menor que la conectada; pulsos perdidos (filtro de I0.0, encoder) |
| 2 | RPM cero con marcha | Encoder desconectado, HSC sin configurar, acople del encoder suelto… **o el motor realmente no gira** |
| 3 | RPM altas | PPR configurado menor que el real, conteo ×2/×4, ruido eléctrico |
| 4 | Corriente alta | Reservado: requiere medir la corriente (AOUT1 del MM440 → %IW66) |
| 5 | Carga capturada no actúa | Las RPM corresponden a menos carga: fusible F1 fundido, campo del generador apagado, interruptor o cable del módulo abierto, o captura mayor que lo conectado |
| 9 | Sin datos | `HSC_OK = FALSE`, consigna o carga fuera de lo entrenado |

Con poca carga a baja velocidad (por ejemplo, 3 unidades a 30 Hz) la diferencia es menor que la tolerancia y no se
detecta: es el límite de una carga ligera.

## 7. Fallas que se pueden provocar sin riesgo

Haz cada cambio **con el motor detenido**, arranca, observa y después **restablece** y verifica que vuelva «IA: NORMAL».
Para grabarlas, usa `registrar --etiqueta <nombre>`.

| Falla | Cómo | Resultado esperado |
|---|---|---|
| Carga que no actúa | Captura 6–10 unidades y deja el **campo del generador apagado** (o retira el fusible F1) | Código 5 (más claro con 10 unidades y a 40–60 Hz) |
| Captura equivocada | Conecta 6 unidades y captura 0 | Código 1 a 60 Hz |
| PPR al doble / a la mitad | `DB_Ajustes.PPR = 200` / `800` | Código 3 / código 1 |
| Filtro de I0.0 lento | Filtro de I0.0 en su valor por defecto (6.4 ms); compila y carga | Código 2 |
| Encoder desconectado | **Con el banco desenergizado**, desconecta el canal A | Código 2 |
| HSC no validado | `DB_Ajustes.HSC_OK = FALSE` | Código 9 |

No frenes el eje con la mano ni toques el acoplamiento girando: el rozamiento solo se prueba en la simulación.

## 8. Archivos

| Archivo | Contenido |
|---|---|
| `ia_banco.py` | Programa: `leer`, `registrar`, `entrenar`, `vigilar` (`python ia_banco.py <comando> -h` muestra la ayuda) |
| `requirements.txt` | Dependencia: python-snap7 |
| `LEEME.md` | Este documento |
