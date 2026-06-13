"""
═══════════════════════════════════════════════════════════════════════════
  BandoneAR · RPL  —  Raspberry Pi Pico IZQUIERDA (maestro intermedio)
  MicroPython · Equipo 106 · UNLaM 2026
═══════════════════════════════════════════════════════════════════════════

  ROL DE ESTE NODO EN LA ARQUITECTURA
  -----------------------------------
      [Encoder fuelle] ─┐
      [Matriz izq.]   ──┤
                        ├──► (RPL) ──UART──► (RPI0 · cerebro) ──► MIDI/Audio
      [RPR] ──UART──────┘

  La RPL es el "maestro intermedio". Concentra TODAS las entradas y se las
  manda a la RPI0, que es la que interpreta y genera el sonido. La RPL
  cumple cuatro tareas, separadas en este archivo en clases independientes:

      1. Leer el ENCODER del fuelle (cuadratura A/B) y contar pulsos.   → HU#1, HU#8
      2. Leer su propia MATRIZ DE BOTONES (lado izquierdo / bajos).      → HU#4
      3. RECIBIR por UART los botones de la RPR (esclavo) y reenviarlos. → HU#16
      4. ENVIAR todo por UART a la RPI0.

  IMPORTANTE — DÓNDE SE INTERPRETA QUÉ:
  La RPL NO calcula dirección, velocidad ni notas MIDI. Solo cuenta pulsos
  y detecta botones. La interpretación (abre/cierra, volumen, mapeo de
  notas, comportamiento bisonoro) la hace la RPI0. Esto mantiene a la RPL
  liviana y deja la lógica musical centralizada en el cerebro.

  REQUISITOS DEL BACKLOG QUE CUBRE ESTE CÓDIGO:
      · HU#1  — el encoder registra variaciones continuas del movimiento.
      · HU#4  — identifica individualmente qué botón del teclado izquierdo se accionó.
      · HU#8  — entrega los datos para reconocer si el fuelle abre o cierra.
      · HU#9  — DEBOUNCE: cada pulsación se reporta una sola vez, sin
                repeticiones falsas por falsos contactos del pulsador.
      · HU#16 — consolida la botonera de ambos lados (recibe la de la RPR).

  ─────────────────────────────────────────────────────────────────────────
  ASIGNACIÓN DE PINES (GPIO de la Pico)
  ─────────────────────────────────────────────────────────────────────────
      Encoder CLK (A) .......... GP2
      Encoder DT  (B) .......... GP3
      UART1 → RPI0  TX ......... GP4   (va al RX de la RPI0)
      UART1 → RPI0  RX ......... GP5   (reservado, futuro)
      UART0 ← RPR   TX ......... GP0   (va al RX de la RPR)
      UART0 ← RPR   RX ......... GP1   (recibe del TX de la RPR)
      Matriz · filas (salidas) . GP6, GP7, GP8, GP9, GP10
      Matriz · columnas (entr.). GP11, GP12, GP13, GP14, GP15, GP16, GP17
      GND común con RPR y RPI0 . GND   (masa común obligatoria)

  ─────────────────────────────────────────────────────────────────────────
  PROTOCOLO UART (texto, una línea por evento, terminada en \\n)
  ─────────────────────────────────────────────────────────────────────────
      E:<posición>\\n     → contador del encoder (entero con signo)
      BL:<máscara_hex>\\n  → botones izquierda: bit en 1 = botón presionado
      BR:<máscara_hex>\\n  → botones derecha (reenviado tal cual desde la RPR)

  ─────────────────────────────────────────────────────────────────────────
  USO EN WOKWI vs. HARDWARE REAL
  ─────────────────────────────────────────────────────────────────────────
  Poné la bandera WOKWI en True para simular y en False para la placa real.
      · WOKWI=True  → no se inicializan los UART (no hay nada del otro lado
                      en el simulador); todo se ve por el monitor serie USB.
                      El encoder es lo único que da datos reales; la matriz
                      barre sin error aunque no esté cableada todavía.
      · WOKWI=False → se activan los UART hacia la RPR y la RPI0.
═══════════════════════════════════════════════════════════════════════════
"""

import time
from machine import Pin

# Solo importamos UART si lo vamos a usar (hardware real).
try:
    from machine import UART
except ImportError:
    UART = None


# ═══════════════════════════════════════════════════════════════════════════
#  CONFIGURACIÓN  (lo único que normalmente vas a tocar)
# ═══════════════════════════════════════════════════════════════════════════

WOKWI = True            # True = simulador · False = placa real

BAUDRATE = 115200       # velocidad de los enlaces UART (igual en los 3 nodos)

# Pines del encoder del fuelle.
PIN_ENC_A = 2
PIN_ENC_B = 3

# Pines de la matriz de botones del lado izquierdo (bajos).
# El bandoneón rioplatense tradicional tiene ~33 botones de ese lado;
# con 5 filas × 7 columnas tenemos capacidad para 35. Ajustá según tu
# disposición física final (HU#2: respetar la distribución tradicional).
PINES_FILAS    = (6, 7, 8, 9, 10)             # salidas (se activan de a una)
PINES_COLUMNAS = (11, 12, 13, 14, 15, 16, 17) # entradas (con pull-up)

DEBOUNCE_MS = 8         # tiempo de estabilización antifalsos contactos (HU#9)

INTERVALO_ENC_MS = 10   # cada cuánto, como máximo, reportamos el encoder


# ═══════════════════════════════════════════════════════════════════════════
#  CLASE 1 · EncoderFuelle  —  cuenta pulsos por cuadratura (HU#1, HU#8)
# ═══════════════════════════════════════════════════════════════════════════
class EncoderFuelle:
    """Decodifica el encoder A/B por sondeo (polling) usando una tabla de
    transición de cuadratura. Cuenta cada pulso y mantiene una posición
    acumulada que sube al abrir el fuelle y baja al cerrarlo.

    Usamos polling (no interrupción) porque en el simulador es más estable
    y, al sondear en cada vuelta del loop, no perdemos pulsos a la velocidad
    de un fuelle. En hardware real con un encoder de muy alta resolución se
    puede migrar a interrupción (.irq) para máxima fidelidad."""

    # Tabla de transición de cuadratura (decodificación robusta "x4").
    # Índice = (estado_anterior << 2) | estado_nuevo.
    #   +1 → giró hacia ABRE   ·   -1 → giró hacia CIERRA   ·   0 → rebote (ignora)
    # Las transiciones imposibles dan 0, así los rebotes del contacto se anulan.
    _TABLA = (
        0, -1, +1,  0,
        +1,  0,  0, -1,
        -1,  0,  0, +1,
         0, +1, -1,  0,
    )

    def __init__(self, pin_a, pin_b):
        self._a = Pin(pin_a, Pin.IN, Pin.PULL_UP)
        self._b = Pin(pin_b, Pin.IN, Pin.PULL_UP)
        self.posicion = 0
        # Estado inicial (A,B) como referencia.
        self._estado_prev = (self._a.value() << 1) | self._b.value()

    def actualizar(self):
        """Sondea el encoder. Devuelve True si la posición cambió."""
        estado = (self._a.value() << 1) | self._b.value()
        if estado != self._estado_prev:
            self.posicion += EncoderFuelle._TABLA[(self._estado_prev << 2) | estado]
            self._estado_prev = estado
            return True
        return False


# ═══════════════════════════════════════════════════════════════════════════
#  CLASE 2 · MatrizBotones  —  barrido + antirrebote (HU#4, HU#9)
# ═══════════════════════════════════════════════════════════════════════════
class MatrizBotones:
    """Lee una matriz de pulsadores (filas × columnas) con diodos.

    Funcionamiento del barrido: las FILAS son salidas y las COLUMNAS son
    entradas con pull-up. Activamos una fila por vez poniéndola en BAJO; si
    un botón de esa fila está presionado, conecta la fila con su columna a
    través del diodo y esa columna se lee en BAJO. Los diodos evitan el
    'ghosting' (lecturas fantasma) al presionar varias teclas a la vez,
    permitiendo acordes (relacionado con HU#17).

    Antirrebote (HU#9): un pulsador mecánico 'rebota' al cerrar/abrir y puede
    generar varios flancos en pocos milisegundos. Para no reportar una misma
    pulsación como muchas, exigimos que la lectura se mantenga ESTABLE durante
    DEBOUNCE_MS antes de darla por válida."""

    def __init__(self, pines_filas, pines_columnas, debounce_ms=8):
        # Filas como salida, en ALTO (inactivas) por defecto.
        self._filas = [Pin(p, Pin.OUT, value=1) for p in pines_filas]
        # Columnas como entrada con pull-up (leen ALTO si nadie las baja).
        self._columnas = [Pin(p, Pin.IN, Pin.PULL_UP) for p in pines_columnas]

        self.n_filas = len(pines_filas)
        self.n_cols  = len(pines_columnas)
        self.total   = self.n_filas * self.n_cols

        self.debounce_ms = debounce_ms

        self.estado   = 0                  # máscara estable (la "oficial")
        self._crudo   = 0                  # última lectura cruda
        self._t_cambio = time.ticks_ms()   # cuándo cambió la lectura cruda

    def _leer_crudo(self):
        """Barre la matriz una vez y devuelve la máscara de bits cruda."""
        mascara = 0
        for fi, fila in enumerate(self._filas):
            fila.value(0)                  # activamos la fila (BAJO)
            time.sleep_us(3)               # breve estabilización de la señal
            base = fi * self.n_cols
            for ci, col in enumerate(self._columnas):
                if col.value() == 0:       # columna en BAJO → botón presionado
                    mascara |= 1 << (base + ci)
            fila.value(1)                  # desactivamos la fila (ALTO)
        return mascara

    def actualizar(self):
        """Barre y aplica el antirrebote. Devuelve la nueva máscara estable
        si hubo un cambio confirmado, o None si no cambió nada."""
        crudo = self._leer_crudo()
        ahora = time.ticks_ms()

        if crudo != self._crudo:
            # La lectura cambió: reiniciamos el reloj de estabilización.
            self._crudo = crudo
            self._t_cambio = ahora
            return None

        # La lectura cruda se mantuvo. ¿Lleva estable el tiempo suficiente
        # y difiere del estado que teníamos por oficial?
        if crudo != self.estado and \
           time.ticks_diff(ahora, self._t_cambio) >= self.debounce_ms:
            self.estado = crudo
            return crudo
        return None


# ═══════════════════════════════════════════════════════════════════════════
#  CLASE 3 · EnlaceSerie  —  UART hacia RPI0 y desde RPR (con bandera WOKWI)
# ═══════════════════════════════════════════════════════════════════════════
class EnlaceSerie:
    """Centraliza la comunicación. En hardware real abre dos UART:
        · UART1 (GP4/GP5)  → envía TODO a la RPI0.
        · UART0 (GP0/GP1)  ← recibe los botones de la RPR.
    En Wokwi no abre ningún UART (no hay nada del otro lado) y todo se
    refleja por el monitor serie USB para poder depurar igual."""

    def __init__(self, wokwi):
        self.wokwi = wokwi
        self._uart_rpi0 = None
        self._uart_rpr  = None
        self._buf_rpr   = b""

        if not wokwi and UART is not None:
            # Enlace de salida hacia el cerebro (RPI0).
            self._uart_rpi0 = UART(1, baudrate=BAUDRATE, tx=Pin(4), rx=Pin(5))
            # Enlace de entrada desde la RPR (esclavo).
            self._uart_rpr  = UART(0, baudrate=BAUDRATE, tx=Pin(0), rx=Pin(1))

    def enviar(self, linea):
        """Manda una línea a la RPI0 (y la espeja por USB para depurar)."""
        print(linea, end="")               # visible en Wokwi y en consola real
        if self._uart_rpi0 is not None:
            self._uart_rpi0.write(linea)

    def recibir_de_rpr(self):
        """Lee lo que mandó la RPR y devuelve la lista de líneas completas."""
        if self._uart_rpr is None:
            return []
        lineas = []
        datos = self._uart_rpr.read()
        if datos:
            self._buf_rpr += datos
            while b"\n" in self._buf_rpr:
                cruda, self._buf_rpr = self._buf_rpr.split(b"\n", 1)
                texto = cruda.decode("utf-8", "ignore").strip()
                if texto:
                    lineas.append(texto)
        return lineas


# ═══════════════════════════════════════════════════════════════════════════
#  PROGRAMA PRINCIPAL
# ═══════════════════════════════════════════════════════════════════════════
def main():
    # En Wokwi conviene esperar un segundo para que el monitor serie esté
    # listo antes de imprimir (si no, los primeros mensajes se pierden).
    time.sleep(1)

    enlace  = EnlaceSerie(WOKWI)
    encoder = EncoderFuelle(PIN_ENC_A, PIN_ENC_B)
    matriz  = MatrizBotones(PINES_FILAS, PINES_COLUMNAS, DEBOUNCE_MS)

    print("BandoneAR · RPL iniciada")
    print("Modo: {}".format("WOKWI (simulador)" if WOKWI else "HARDWARE real"))
    print("Encoder: gira para simular el fuelle. Botones: {} teclas.".format(matriz.total))
    print("-" * 52)

    t_enc = time.ticks_ms()

    while True:
        ahora = time.ticks_ms()

        # ── 1) ENCODER DEL FUELLE ──────────────────────────────────────────
        # Sondeamos siempre (para no perder pulsos), pero limitamos el envío
        # a INTERVALO_ENC_MS para no saturar el enlace con la RPI0.
        cambio_enc = encoder.actualizar()
        if cambio_enc and time.ticks_diff(ahora, t_enc) >= INTERVALO_ENC_MS:
            enlace.enviar("E:{}\n".format(encoder.posicion))
            t_enc = ahora

        # ── 2) MATRIZ DE BOTONES IZQUIERDA ─────────────────────────────────
        mascara = matriz.actualizar()
        if mascara is not None:
            enlace.enviar("BL:{:X}\n".format(mascara))

        # ── 3) BOTONES DE LA RPR (reenvío a la RPI0) ───────────────────────
        for linea in enlace.recibir_de_rpr():
            if linea.startswith("BR:"):
                enlace.enviar(linea + "\n")

        # Pausa mínima: mantiene el loop rápido sin quemar CPU.
        time.sleep_ms(1)


# Punto de entrada.
main()