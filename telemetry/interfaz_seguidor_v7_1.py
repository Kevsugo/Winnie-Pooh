"""
Interfaz del SEGUIDOR DE LÍNEA dual-core: control en PARALELO de DOS motores DC (M.I.M. + PID + Adaline por motor)
+ regleta de 16 sensores (Raspberry Pi Pico + TB6612FNG + 2 encoders). Firmware: seguidor_linea.c.

Requisitos:
    pip install pyqtgraph pyserial PyQt5 numpy      (pyqtgraph >= 0.13; también sirve PySide6)

Uso:
    python interfaz_paralelo_2motores.py
    1. Elige el puerto de la Pico y pulsa "Conectar".
    2. "Control manual" arranca con setpoint 0 en ambos motores.
    3. Cada motor tiene su pestaña de controles (SP, ganancias G1+G2+G3=1, PID, Adaline, filtros).
       "Sincronizar motores" aplica todo cambio a ambos a la vez (prefijo '*' del firmware);
       al activarlo, el motor 2 copia los parámetros del motor 1 (incluido el PID).
       Los PID iniciales de cada motor coinciden con los del firmware (KP/TI/TD_INICIAL).
    4. "Perfil automático" corre el perfil del firmware con los parámetros que haya en pantalla.
       Esc = PARAR.
    5. REGLETA: con los sensores sobre BLANCO pulsa "Capturar blanco", sobre NEGRO "Capturar negro".
       Marca "Regleta en vivo" para ver los 16 sensores y la posición (pestaña "Seguidor").
    6. "Seguir línea" corre la cascada posición -> giro -> consigna de cada rueda. Los parámetros del
       seguidor (grupo "Seguidor de línea") se aplican al instante, incluso con el robot andando.

La telemetría se interpreta POR NOMBRE a partir de la cabecera que envía el firmware
(k,ref_1,rpm_1,...,ref_2,...), de modo que agregar campos al firmware no rompe la interfaz.
Campos por motor: ref,rpm,rpmf,u,err,a1,a2,a3,w0..w4,mm,rv,virt,pos,ss  (y opcionalmente dc,cnt).
Campos globales (al final): lpos,lest,elin,giro,vbase,fase.

Comandos por motor que envía esta interfaz (prefijo 1, 2 o *):
    S setpoint | G g1,g2,g3 | K Kp | I Ti | D Td | A alfa | L aprende | F realimentación (0 mm / 1 rv / 2 subpasos PIO)
    M tamaño de la media móvil | N Adaline normalizada (NLMS) | V sesgo (bias) | U peso de u_T[k-1] fijo=1
    W reinicia pesos | R reinicia todo | Z posición a cero
Globales: T<ms>, Q<1|2|4>, B<ppr>.
Seguidor: GV GN GC GK GI GD GA GM GS GP GT GB GE + valor, G? | Regleta: v4 v5 v8 v9.
(N, V, U y M requieren el firmware con las variantes de la Adaline y la media móvil configurable.)
"""

import csv
import io
import json
import os
import re
import sys
import time

import numpy as np
import pyqtgraph as pg
import serial
from pyqtgraph.Qt import QtWidgets, QtCore, QtGui
from serial.tools import list_ports

try:                                    # métricas de las corridas (archivo metricas_corrida.py, misma carpeta)
    from metricas_corrida import metricas as calc_metricas
except ImportError:                     # la interfaz sigue funcionando sin él
    calc_metricas = None

# ----------------------------- Constantes -----------------------------
N_MOT = 2
TS = 0.005              # periodo de muestreo por defecto (se actualiza con "# CFG ts_ms=...")
RPM_LIM = 2800
PWM_MAX = 4095.0
MAX_PTS = 60_000        # tope de muestras en memoria (~25 min a 25 ms)
BAUD = 115200           # USB CDC: el valor no importa, pero hay que darlo
M_MAX = 32              # FILTRO_MAX del firmware

G_INICIAL = (0.5, 0.3, 0.2)
# PID inicial por motor (mismos valores que MOTOR_PAR en el firmware motores.c)
#   Motor 1: Kp 1.113, Ti 0.10 s, Td 7.15 ms   (G(z) = (0.1979 z + 0.09294)/(z^2 - 0.6824 z + 0.1038))
#   Motor 2: Kp 1.0,   Ti 0.10 s, Td 20 ms     (G(z) = (0.1755 z + 0.08239)/(z^2 - 0.7069 z + 0.1031))
KP_INICIAL = (1.113, 1.0)
TI_INICIAL = (0.10, 0.10)
TD_INICIAL = (0.00715, 0.02)
ALFA_INICIAL = 0.1
M_INICIAL = 5

PANEL_MIN_W = 440
N_W = 5
NOMBRES_W = ["W0", "W1", "W2", "W3", "W4"]
DESC_W = ["sesgo (x0 = 1)", "e[k]", "e[k-1]", "e[k-2]", "u_T[k-1]"]
COLORES_W = ["#f5a524", "#4cc9f0", "#34d399", "#f472b6", "#9b8cff"]
NOMBRES_G = ["G1", "G2", "G3"]
DESC_G = ["M.I.M. (modelo inverso)", "PID", "Adaline"]
COLORES_G = ["#f5a524", "#34d399", "#f472b6"]
COLOR_TOTAL = "#9b8cff"
COLOR_M = ["#4cc9f0", "#f5a524"]

C_REF, C_RAW, C_MM, C_RV, C_VIRT, C_F = "#f5a524", "#5b6272", "#34d399", "#f472b6", "#9b8cff", "#4cc9f0"
C_SS = "#ffd166"
C_LIN = "#22c55e"
NUM_SENS = 16
POS_MAX_MM = 45.0
FASES = ["SIGUE", "INERCIA", "BÚSQUEDA", "PARADA"]
EST_LIN = ["SIN CALIBRAR", "LÍNEA", "PERDIDA"]
# Parámetros del seguidor: (clave del comando, etiqueta, min, max, paso, decimales, valor inicial, sufijo)
# Los valores iniciales son los del firmware (g_seg); al conectar se leen del firmware con "G?".
SEG_PARAMS = [
    ("V", "Velocidad de crucero", 0, 2800, 50, 0, 620, " RPM"),
    ("N", "Velocidad mínima (curvas)", 0, 2800, 50, 0, 300, " RPM"),
    ("C", "Frenado en curva (0 = fija)", 0, 20, 0.05, 3, 0.0, ""),
    ("A", "Rampa de aceleración", 10, 20000, 100, 0, 3000, " RPM/s"),
    ("M", "Límite por rueda", 0, 2800, 50, 0, 2800, " RPM"),
    ("P", "Pivote en búsqueda", 0, 2800, 50, 0, 400, " RPM"),
    ("T", "Inercia (brecha)", 0, 5000, 10, 0, 120, " ms"),
    ("B", "Tiempo de búsqueda", 0, 20000, 100, 0, 15000, " ms"),
    ("E", "Banda muerta de |e|", 0, 1, 0.01, 2, 0.15, ""),
]
SEG_ECO = {"v": "V", "vmin": "N", "kcurv": "C", "Kp": "K", "Ki": "I", "Kd": "D", "acel": "A", "vlim": "M",
           "pivote": "P", "inercia": "T", "busqueda": "B", "banda": "E"}

pg.setConfigOptions(antialias=True, background="#1b1e26", foreground="#8b93a4")

QSS = """
QWidget { background:#15171c; color:#d8dce3; font-size:13px; }
QLabel { background:transparent; }
QGroupBox { border:1px solid #262a33; border-radius:8px; margin-top:12px;
            padding:12px 8px 8px 8px; font-weight:600; }
QGroupBox::title { subcontrol-origin:margin; left:10px; padding:0 4px; color:#8b93a4; }
QPushButton { background:#232733; border:1px solid #2e3340; border-radius:6px; padding:6px 10px; }
QPushButton:hover { background:#2b3040; }
QPushButton:disabled { color:#5b6272; background:#1b1e26; border-color:#232733; }
QPushButton#primario { background:#2563eb; border-color:#2563eb; color:white; font-weight:600; }
QPushButton#primario:hover { background:#3b74f0; }
QPushButton#primario:disabled { background:#1d2a4a; border-color:#1d2a4a; color:#5f6f95; }
QPushButton#parar { background:#dc2626; border-color:#dc2626; color:white; font-weight:700; padding:10px; }
QPushButton#parar:hover { background:#ef4444; }
QPushButton#parar:disabled { background:#3a2326; border-color:#3a2326; color:#7a5b5e; }
QComboBox, QDoubleSpinBox { background:#1d2028; border:1px solid #2e3340; border-radius:6px; padding:4px 6px; }
QComboBox QAbstractItemView { background:#1d2028; selection-background-color:#2563eb; }
QSlider::groove:horizontal { height:6px; background:#2a2f3b; border-radius:3px; }
QSlider::handle:horizontal { background:#4cc9f0; width:16px; margin:-6px 0; border-radius:8px; }
QFrame#tarjeta { background:#1b1e26; border:1px solid #262a33; border-radius:10px; }
QLabel#tit { color:#8b93a4; font-size:11px; }
QLabel#valor { font-size:17px; font-weight:600; }
QLabel#peso { font-family:Consolas,Menlo,monospace; font-size:14px; font-weight:600; }
QLabel#suma { color:#8b93a4; font-family:Consolas,Menlo,monospace; }
QPlainTextEdit { background:#111318; border:1px solid #262a33; border-radius:8px;
                 font-family:Consolas,Menlo,monospace; font-size:12px; color:#aab2c0; }
QTableWidget { background:#111318; border:1px solid #262a33; gridline-color:#262a33; }
QHeaderView::section { background:#1b1e26; border:0; padding:4px; color:#8b93a4; }
QScrollBar:vertical { background:#15171c; width:10px; margin:0; }
QScrollBar::handle:vertical { background:#2e3340; border-radius:5px; min-height:30px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height:0; }
QTabWidget::pane { border:none; }
QTabBar::tab { background:#1b1e26; border:1px solid #262a33; padding:6px 16px;
               border-top-left-radius:6px; border-top-right-radius:6px; margin-right:2px; }
QTabBar::tab:selected { background:#232733; color:#4cc9f0; }
"""


# ----------------------------- Utilidades -----------------------------
def tarjeta(titulo, inicial="—"):
    f = QtWidgets.QFrame()
    f.setObjectName("tarjeta")
    lay = QtWidgets.QVBoxLayout(f)
    lay.setContentsMargins(10, 6, 10, 6)
    lay.setSpacing(0)
    t = QtWidgets.QLabel(titulo)
    t.setObjectName("tit")
    v = QtWidgets.QLabel(inicial)
    v.setObjectName("valor")
    lay.addWidget(t)
    lay.addWidget(v)
    return f, v


def spin(lo, hi, paso, dec, valor, sufijo=""):
    s = QtWidgets.QDoubleSpinBox()
    s.setRange(lo, hi)
    s.setSingleStep(paso)
    s.setDecimals(dec)
    s.setValue(valor)
    s.setKeyboardTracking(False)
    s.setMinimumWidth(110)
    s.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
    if sufijo:
        s.setSuffix(sufijo)
    return s


def etiqueta(texto):
    lb = QtWidgets.QLabel(texto)
    lb.setWordWrap(True)
    lb.setMinimumWidth(0)
    return lb


def normalizar(g):
    g = [max(0.0, float(x)) for x in g]
    s = sum(g)
    if s < 1e-6:
        return list(G_INICIAL)
    return [x / s for x in g]


def reparto_ganancias(g, i, v):
    """Pone la ganancia i en v y reparte el resto entre las otras dos: la suma es siempre 1."""
    v = min(1.0, max(0.0, v))
    otros = [j for j in range(3) if j != i]
    resto = 1.0 - v
    s_otros = sum(g[j] for j in otros)
    nuevo = list(g)
    nuevo[i] = v
    for j in otros:
        nuevo[j] = g[j] * resto / s_otros if s_otros > 1e-9 else resto / 2.0
    return nuevo


def metricas(ref, x, raw, dt, max_lag=15):
    """MAE, sesgo, ruido (σ de la 1ª diferencia / √2) y retardo respecto a la señal sin filtrar."""
    ok = np.isfinite(ref) & np.isfinite(x) & np.isfinite(raw)
    ref, x, raw = ref[ok], x[ok], raw[ok]
    if x.size < 2 * max_lag + 5:
        return None
    mae = float(np.mean(np.abs(ref - x)))
    sesgo = float(np.mean(x - ref))
    ruido = float(np.std(np.diff(x)) / np.sqrt(2.0))
    mejor, lag_ok = None, 0
    for lag in range(-max_lag, max_lag + 1):          # lag > 0: x va detrás de raw
        if lag >= 0:
            d = x[lag:] - raw[:x.size - lag]
        else:
            d = x[:lag] - raw[-lag:]
        e = float(np.mean(d * d))
        if mejor is None or e < mejor:
            mejor, lag_ok = e, lag
    return mae, sesgo, ruido, lag_ok * dt * 1000.0


# ----------------------------- Panel de un motor -----------------------------
class PanelMotor(QtWidgets.QWidget):
    """Todos los controles de UN motor. Cada cambio se envía con el prefijo de ese motor
    (o '*' si la ventana tiene activada la sincronización)."""

    def __init__(self, m, win):
        super().__init__()
        self.m = m
        self.win = win
        self.g = list(G_INICIAL)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 6, 0)
        lay.setSpacing(8)

        # ---- Setpoint
        g = QtWidgets.QGroupBox("Setpoint (modo manual)")
        l = QtWidgets.QVBoxLayout(g)
        self.sp = spin(-RPM_LIM, RPM_LIM, 50, 0, 0, " RPM")
        self.sl = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.sl.setRange(-RPM_LIM, RPM_LIM)
        self.sl.setSingleStep(50)
        self.sl.setPageStep(100)
        self.sp.valueChanged.connect(self._sp_desde_spin)
        self.sl.valueChanged.connect(self._sp_desde_slider)
        l.addWidget(self.sp)
        l.addWidget(self.sl)
        rej = QtWidgets.QGridLayout()
        for i, v in enumerate((-1000, -500, 0, 500, 1000, 1500)):
            b = QtWidgets.QPushButton(f"{v:+d}" if v else "0")
            b.clicked.connect(lambda _=False, x=v: self.sp.setValue(x))
            rej.addWidget(b, i // 3, i % 3)
        l.addLayout(rej)
        lay.addWidget(g)
        self.t_sp = QtCore.QTimer(self)
        self.t_sp.setSingleShot(True)
        self.t_sp.setInterval(100)
        self.t_sp.timeout.connect(self.enviar_sp)

        # ---- Ganancias
        g = QtWidgets.QGroupBox("Ganancias (suman 1)")
        l = QtWidgets.QGridLayout(g)
        self.spin_g = []
        for i in range(3):
            pto = QtWidgets.QLabel("●")
            pto.setStyleSheet(f"color:{COLORES_G[i]}")
            nom = etiqueta(f"{NOMBRES_G[i]}  <span style='color:#8b93a4'>{DESC_G[i]}</span>")
            s = spin(0.0, 1.0, 0.05, 3, self.g[i])
            s.valueChanged.connect(lambda v, k=i: self._g_cambio(k, v))
            l.addWidget(pto, i, 0)
            l.addWidget(nom, i, 1)
            l.addWidget(s, i, 2)
            self.spin_g.append(s)
        l.setColumnStretch(1, 1)
        self.lbl_suma = etiqueta("")
        self.lbl_suma.setObjectName("suma")
        l.addWidget(self.lbl_suma, 3, 0, 1, 3)
        pre = QtWidgets.QGridLayout()
        lista = [("G=(1,0,0) Solo M.I.M.", (1, 0, 0)), ("G=(0,1,0) Solo PID", (0, 1, 0)),
                 ("G=(0,0,1) Solo Adaline", (0, 0, 1)), ("M.I.M. + PID", (0.5, 0.5, 0)),
                 ("Por defecto", G_INICIAL), ("Iguales", (1 / 3, 1 / 3, 1 / 3))]
        for i, (txt, val) in enumerate(lista):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(lambda _=False, v=val: self.preset_g(v))
            pre.addWidget(b, i // 2, i % 2)
        l.addLayout(pre, 4, 0, 1, 3)
        lay.addWidget(g)
        self._mostrar_g()

        # ---- PID
        g = QtWidgets.QGroupBox("PID")
        l = QtWidgets.QGridLayout(g)
        self.kp = spin(0, 50, 0.1, 3, KP_INICIAL[m])
        self.ti = spin(0, 5, 0.01, 4, TI_INICIAL[m], " s")
        self.td = spin(0, 1, 0.001, 5, TD_INICIAL[m], " s")
        for i, (txt, w) in enumerate((("Kp [PWM/RPM]", self.kp), ("Ti (0 = sin integral)", self.ti),
                                      ("Td", self.td))):
            l.addWidget(etiqueta(txt), i, 0)
            l.addWidget(w, i, 1)
            w.valueChanged.connect(self.enviar_pid)
        l.setColumnStretch(0, 1)
        lay.addWidget(g)

        # ---- Adaline
        g = QtWidgets.QGroupBox("Neurona Adaline")
        l = QtWidgets.QGridLayout(g)
        self.alfa = spin(0, 1, 0.01, 4, ALFA_INICIAL)
        l.addWidget(etiqueta("α (tasa de aprendizaje)"), 0, 0)
        l.addWidget(self.alfa, 0, 1)
        self.chk_aprende = QtWidgets.QCheckBox("Aprendizaje activo")
        self.chk_aprende.setChecked(True)
        self.chk_norm = QtWidgets.QCheckBox("Aprendizaje normalizado (NLMS)")
        self.chk_sesgo = QtWidgets.QCheckBox("Usar sesgo (bias, x0 = 1)")
        self.chk_sesgo.setChecked(True)
        self.chk_w3 = QtWidgets.QCheckBox("Peso de u_T[k-1] fijo = 1 (variante w3 = 1)")
        for i, c in enumerate((self.chk_aprende, self.chk_norm, self.chk_sesgo, self.chk_w3)):
            l.addWidget(c, 1 + i, 0, 1, 2)
            c.toggled.connect(self.enviar_ada)
        self.alfa.valueChanged.connect(self.enviar_ada)
        b_w = QtWidgets.QPushButton("Reiniciar pesos")
        b_w.clicked.connect(lambda: self.enviar_accion("W", "Los pesos se reinician al iniciar el control"))
        b_r = QtWidgets.QPushButton("Reiniciar todo")
        b_r.setToolTip("Reinicia PID (integrador), Adaline (pesos) y filtros")
        b_r.clicked.connect(lambda: self.enviar_accion("R", "Todo se reinicia al iniciar el control"))
        l.addWidget(b_w, 5, 0)
        l.addWidget(b_r, 5, 1)
        l.setColumnStretch(0, 1)
        lay.addWidget(g)

        # ---- Filtros
        g = QtWidgets.QGroupBox("Filtros y realimentación")
        l = QtWidgets.QGridLayout(g)
        self.spm = spin(1, M_MAX, 1, 0, M_INICIAL)
        self.cb_f = QtWidgets.QComboBox()
        self.cb_f.addItems(["Media móvil", "Real–virtual (híbrido)", "Subpasos (PIO)"])
        l.addWidget(etiqueta("M (muestras de la media móvil)"), 0, 0)
        l.addWidget(self.spm, 0, 1)
        l.addWidget(etiqueta("RPM_F realimentada"), 1, 0)
        l.addWidget(self.cb_f, 1, 1)
        l.setColumnStretch(0, 1)
        self.spm.valueChanged.connect(self.enviar_filtros)
        self.cb_f.currentIndexChanged.connect(self.enviar_filtros)
        b_z = QtWidgets.QPushButton("Poner posición en 0")
        b_z.clicked.connect(lambda: self.enviar_accion("Z", "Solo con el control en marcha"))
        l.addWidget(b_z, 2, 0, 1, 2)
        lay.addWidget(g)

        # ---- Pesos en vivo
        g = QtWidgets.QGroupBox("Pesos de la Adaline (en vivo)")
        l = QtWidgets.QGridLayout(g)
        self.v_w = []
        for i in range(N_W):
            pto = QtWidgets.QLabel("●")
            pto.setStyleSheet(f"color:{COLORES_W[i]}")
            nom = etiqueta(f"{NOMBRES_W[i]}  <span style='color:#8b93a4'>{DESC_W[i]}</span>")
            val = QtWidgets.QLabel("—")
            val.setObjectName("peso")
            val.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
            l.addWidget(pto, i, 0)
            l.addWidget(nom, i, 1)
            l.addWidget(val, i, 2)
            self.v_w.append(val)
        self.sp_w = [spin(-10, 10, 0.01, 4, 0) for _ in range(N_W)]
        for i, w in enumerate(self.sp_w):
            l.addWidget(w, i, 3)
        b = QtWidgets.QPushButton("Aplicar pesos")
        b.clicked.connect(lambda: [self.enviar(f"X{i},{w.value():.4f}") for i, w in enumerate(self.sp_w)])
        l.addWidget(b, N_W, 0, 1, 4)
        b = QtWidgets.QPushButton("Copiar pesos en vivo a las casillas")
        b.clicked.connect(lambda: [w.setValue(float(v.text())) for w, v in zip(self.sp_w, self.v_w) if v.text() != "—"])
        l.addWidget(b, N_W + 1, 0, 1, 4)
        l.setColumnStretch(1, 1)
        lay.addWidget(g)
        lay.addStretch(1)

    # ---- envío
    def enviar(self, cmd):
        self.win.enviar_motor(self, cmd)

    def enviar_accion(self, cmd, aviso):
        if self.win.activo():
            self.enviar(cmd)
        else:
            self.win.log(aviso)

    def enviar_sp(self):
        if self.win.modo == "manual":
            self.enviar(f"S{self.sp.value():.1f}")

    def _sp_desde_slider(self, v):
        self.sp.blockSignals(True)
        self.sp.setValue(v)
        self.sp.blockSignals(False)
        self.t_sp.start()

    def _sp_desde_spin(self, v):
        self.sl.blockSignals(True)
        self.sl.setValue(int(v))
        self.sl.blockSignals(False)
        self.t_sp.start()

    def _mostrar_g(self):
        for s, v in zip(self.spin_g, self.g):
            s.blockSignals(True)
            s.setValue(v)
            s.blockSignals(False)
        self.lbl_suma.setText(
            f"Σ = {sum(self.g):.3f}  →  {self.g[0]:.0%} M.I.M. · {self.g[1]:.0%} PID · {self.g[2]:.0%} Adaline")

    def _g_cambio(self, i, v):
        self.g = reparto_ganancias(self.g, i, v)
        self._mostrar_g()
        self.enviar(self.cmd_g())

    def preset_g(self, valores):
        self.g = normalizar(valores)
        self._mostrar_g()
        self.enviar(self.cmd_g())

    def enviar_pid(self, *_):
        for c in self.cmds_pid():
            self.enviar(c)

    def enviar_ada(self, *_):
        for c in self.cmds_ada():
            self.enviar(c)

    def enviar_filtros(self, *_):
        for c in self.cmds_filtros():
            self.enviar(c)

    # ---- comandos (sin prefijo ni '\n')
    def cmd_g(self):
        return f"G{self.g[0]:.4f},{self.g[1]:.4f},{self.g[2]:.4f}"

    def cmds_pid(self):
        return [f"K{self.kp.value():.4f}", f"I{self.ti.value():.5f}", f"D{self.td.value():.5f}"]

    def cmds_ada(self):
        return [f"A{self.alfa.value():.5f}", f"L{int(self.chk_aprende.isChecked())}",
                f"N{int(self.chk_norm.isChecked())}", f"V{int(self.chk_sesgo.isChecked())}",
                f"U{int(self.chk_w3.isChecked())}"]

    def cmds_filtros(self):
        return [f"M{int(self.spm.value())}", f"F{self.cb_f.currentIndex()}"]

    def cmds_todo(self):
        return [self.cmd_g()] + self.cmds_pid() + self.cmds_ada() + self.cmds_filtros()

    # ---- sincronización con el otro motor
    def copiar_de(self, o):
        for a, b in ((self.sp, o.sp), (self.kp, o.kp), (self.ti, o.ti), (self.td, o.td),
                     (self.alfa, o.alfa), (self.spm, o.spm)):
            a.blockSignals(True)
            a.setValue(b.value())
            a.blockSignals(False)
        self.sl.blockSignals(True)
        self.sl.setValue(o.sl.value())
        self.sl.blockSignals(False)
        for a, b in ((self.chk_aprende, o.chk_aprende), (self.chk_norm, o.chk_norm),
                     (self.chk_sesgo, o.chk_sesgo), (self.chk_w3, o.chk_w3)):
            a.blockSignals(True)
            a.setChecked(b.isChecked())
            a.blockSignals(False)
        self.cb_f.blockSignals(True)
        self.cb_f.setCurrentIndex(o.cb_f.currentIndex())
        self.cb_f.blockSignals(False)
        self.g = list(o.g)
        self._mostrar_g()


# ----------------------------- Ventana principal -----------------------------
class DialogoMetricas(QtWidgets.QDialog):
    """Tabla con las métricas de una corrida (pérdidas de línea, velocidad, saturaciones, ...)."""

    def __init__(self, parent, titulo, secciones):
        super().__init__(parent)
        self.setWindowTitle(titulo)
        self.resize(1000, 760)
        lay = QtWidgets.QVBoxLayout(self)
        t = QtWidgets.QTableWidget(0, 3)
        t.setHorizontalHeaderLabels(["Métrica", "Valor", "Detalle"])
        t.verticalHeader().setVisible(False)
        t.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        t.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.NoSelection)
        t.setWordWrap(True)
        h = t.horizontalHeader()
        h.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        h.setSectionResizeMode(1, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        h.setSectionResizeMode(2, QtWidgets.QHeaderView.ResizeMode.Stretch)
        negrita = QtGui.QFont()
        negrita.setBold(True)
        for titulo_s, filas in secciones:
            r = t.rowCount()
            t.insertRow(r)
            it = QtWidgets.QTableWidgetItem(titulo_s)
            it.setFont(negrita)
            it.setForeground(QtGui.QBrush(QtGui.QColor(C_LIN)))
            t.setItem(r, 0, it)
            t.setSpan(r, 0, 1, 3)
            for a, b, nota in filas:
                r = t.rowCount()
                t.insertRow(r)
                t.setItem(r, 0, QtWidgets.QTableWidgetItem(str(a)))
                vi = QtWidgets.QTableWidgetItem(str(b))
                vi.setFont(negrita)
                t.setItem(r, 1, vi)
                t.setItem(r, 2, QtWidgets.QTableWidgetItem(str(nota)))
        lay.addWidget(t)
        bt = QtWidgets.QPushButton("Cerrar")
        bt.clicked.connect(self.close)
        lay.addWidget(bt)


class Ventana(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Seguidor de línea dual-core — control paralelo M.I.M. + PID + Adaline — Raspberry Pi Pico")
        disp = QtWidgets.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1500, disp.width() - 40), min(920, disp.height() - 60))

        self.ser = None
        self.pid_pendiente = False
        self.pid_tx = None
        self.rx = b""
        self.modo = "desc"              # desc | idle | manual | perfil | lectura
        self.formato = "ctrl"           # ctrl | lec
        self.ts = TS
        self.dt = TS
        self.t_acum = 0.0
        self.idx = {}                   # nombre de columna -> índice en buf
        self.nombres = []
        self.buf = None
        self.n = 0
        self.ncols_hdr = 0
        self.dirty = False
        self.blanco = self.negro = False        # calibración de la regleta
        self.cal_ok = False
        self.L = np.zeros(NUM_SENS)             # última lectura de la regleta (v8)
        self.pos_live = 0.0
        self.est_live = "—"
        self.rec_par, self.rec_mot = {}, []     # parámetros de la última corrida descargada
        self.ult_metricas = None                # (titulo, secciones) de la última corrida mostrada

        self._construir_ui()
        self.refrescar_puertos()
        self.set_modo("desc")

        self.t_ser = QtCore.QTimer(self)
        self.t_ser.timeout.connect(self.leer_serial)
        self.t_ser.start(15)
        self.t_ui = QtCore.QTimer(self)
        self.t_ui.timeout.connect(self.render)
        self.t_ui.start(33)
        self.t_met = QtCore.QTimer(self)
        self.t_met.timeout.connect(self.actualizar_metricas)
        self.t_met.start(500)

        Shortcut = getattr(QtGui, "QShortcut", None) or QtWidgets.QShortcut
        Shortcut(QtGui.QKeySequence("Esc"), self).activated.connect(self.parar)

    # ------------------------------ UI ------------------------------
    def _construir_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        raiz = QtWidgets.QHBoxLayout(central)
        raiz.setContentsMargins(12, 12, 12, 12)

        # ---------- Panel izquierdo ----------
        izq = QtWidgets.QVBoxLayout()
        izq.setSpacing(8)
        izq.setContentsMargins(0, 0, 6, 0)
        panel = QtWidgets.QWidget()
        panel.setLayout(izq)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(PANEL_MIN_W)
        scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)

        g = QtWidgets.QGroupBox("Conexión")
        l = QtWidgets.QVBoxLayout(g)
        fila = QtWidgets.QHBoxLayout()
        self.cb_puerto = QtWidgets.QComboBox()
        self.cb_puerto.setSizeAdjustPolicy(QtWidgets.QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cb_puerto.setMinimumContentsLength(10)
        b_act = QtWidgets.QPushButton("↻")
        b_act.setFixedWidth(36)
        b_act.clicked.connect(self.refrescar_puertos)
        fila.addWidget(self.cb_puerto, 1)
        fila.addWidget(b_act)
        self.btn_con = QtWidgets.QPushButton("Conectar")
        self.btn_con.setObjectName("primario")
        self.btn_con.clicked.connect(self.alternar_conexion)
        self.lbl_estado = QtWidgets.QLabel()
        l.addLayout(fila)
        l.addWidget(self.btn_con)
        l.addWidget(self.lbl_estado)
        izq.addWidget(g)

        g = QtWidgets.QGroupBox("Modo")
        l = QtWidgets.QVBoxLayout(g)
        self.btn_manual = QtWidgets.QPushButton("▶  Control manual (m)")
        self.btn_manual.setObjectName("primario")
        self.btn_perfil = QtWidgets.QPushButton("Perfil automático (p)")
        self.btn_lec = QtWidgets.QPushButton("Lectura RPM / sentido (l)")
        self.btn_diag = QtWidgets.QPushButton("Diagnóstico encoders / puentes (d)")
        self.btn_diag.clicked.connect(lambda: self.lanzar("d", "lectura"))
        self.btn_seguir = QtWidgets.QPushButton("🏁  Seguir línea (s)")
        self.btn_seguir.setObjectName("primario")
        self.btn_seguir.clicked.connect(self.iniciar_seguir)
        self.btns_modo = [self.btn_seguir, self.btn_manual, self.btn_perfil, self.btn_lec, self.btn_diag]
        self.btn_manual.clicked.connect(self.iniciar_manual)
        self.btn_perfil.clicked.connect(self.iniciar_perfil)
        self.btn_lec.clicked.connect(lambda: self.lanzar("l", "lectura"))
        for b in self.btns_modo:
            l.addWidget(b)
        self.btn_stop = QtWidgets.QPushButton("■  PARAR  (Esc)")
        self.btn_stop.setObjectName("parar")
        self.btn_stop.clicked.connect(self.parar)
        l.addWidget(self.btn_stop)
        izq.addWidget(g)

        g = QtWidgets.QGroupBox("Regleta de sensores")
        l = QtWidgets.QGridLayout(g)
        self.btn_blanco = QtWidgets.QPushButton("Capturar BLANCO (v4)")
        self.btn_negro = QtWidgets.QPushButton("Capturar NEGRO (v5)")
        self.btn_blanco.clicked.connect(lambda: self.cmd_regleta("v4"))
        self.btn_negro.clicked.connect(lambda: self.cmd_regleta("v5"))
        self.chk_live = QtWidgets.QCheckBox("Regleta en vivo (v8)")
        self.chk_live.toggled.connect(self._live_toggle)
        self.lbl_cal = QtWidgets.QLabel()
        self.lbl_cal.setWordWrap(True)
        l.addWidget(self.btn_blanco, 0, 0)
        l.addWidget(self.btn_negro, 0, 1)
        l.addWidget(self.chk_live, 1, 0, 1, 2)
        l.addWidget(self.lbl_cal, 2, 0, 1, 2)
        self._mostrar_cal()
        izq.addWidget(g)

        g = QtWidgets.QGroupBox("Seguidor de línea (cascada)")
        l = QtWidgets.QGridLayout(g)
        self.sp_seg = {}
        for i, (k, txt, lo, hi, paso, dec, val, suf) in enumerate(SEG_PARAMS):
            sp = spin(lo, hi, paso, dec, val, suf)
            sp.valueChanged.connect(lambda v, k=k: self.enviar_seg(k, v))
            self.sp_seg[k] = sp
            l.addWidget(etiqueta(txt), i, 0)
            l.addWidget(sp, i, 1)
        self.cb_signo = QtWidgets.QComboBox()
        self.cb_signo.addItems(["+1  (línea a la derecha → gira a la derecha)", "−1  (invertido)"])
        self.cb_signo.currentIndexChanged.connect(lambda i: self.enviar_seg("S", 1 if i == 0 else -1))
        n = len(SEG_PARAMS)
        l.addWidget(etiqueta("Sentido del giro"), n, 0)
        l.addWidget(self.cb_signo, n, 1)
        b_leer = QtWidgets.QPushButton("Leer parámetros del robot (G?)")
        b_leer.clicked.connect(self.leer_parametros)
        l.addWidget(b_leer, n + 1, 0, 1, 2)
        l.setColumnStretch(0, 1)
        izq.addWidget(g)

        g = QtWidgets.QGroupBox("V7.1 Competition — planificador")
        l = QtWidgets.QGridLayout(g)
        self.cb_plan = QtWidgets.QComboBox()
        self.cb_plan.addItems(["GQ1 Original", "GQ2 Constante", "GQ3 Dinámico", "GQ4 Competition"])
        self.cb_plan.setCurrentIndex(3)
        l.addWidget(etiqueta("Modo"), 0, 0)
        l.addWidget(self.cb_plan, 0, 1)
        self.sp_plan = {}
        for i, (key, label, lo, hi, step, val) in enumerate([
            ("mid", "Crucero intermedio (RPM)", 0, 2800, 50, 1100),
            ("acc4", "Aceleración salida (RPM/s)", 100, 20000, 100, 6000),
            ("dec4", "Frenado (RPM/s)", 100, 20000, 100, 10000),
            ("rect4", "Confirmación recta (ms)", 10, 200, 5, 40),
            ("pred4", "Predicción (ms)", 0, 80, 5, 35)], 1):
            w = spin(lo, hi, step, 0, val, "")
            self.sp_plan[key] = w
            l.addWidget(etiqueta(label), i, 0)
            l.addWidget(w, i, 1)
        b = QtWidgets.QPushButton("Aplicar plan (robot detenido)")
        b.clicked.connect(self.aplicar_plan)
        l.addWidget(b, 6, 0, 1, 2)
        izq.addWidget(g)

        g = QtWidgets.QGroupBox("Global (ambos motores)")
        self.g_glob = g
        l = QtWidgets.QGridLayout(g)
        self.chk_sync = QtWidgets.QCheckBox("Sincronizar motores (aplicar cambios a ambos)")
        self.chk_sync.toggled.connect(self._sync_toggle)
        l.addWidget(self.chk_sync, 0, 0, 1, 2)
        self.sp_ts = spin(2, 200, 5, 1, TS * 1000, " ms")
        self.cb_q = QtWidgets.QComboBox()
        self.cb_q.addItems(["x1", "x2", "x4"])
        self.cb_q.setCurrentIndex(2)
        self.sp_b = spin(1, 10000, 1, 1, 35.0)
        b_cfg = QtWidgets.QPushButton("Aplicar Ts / decodificación / ppr")
        b_cfg.clicked.connect(self.enviar_cfg)
        for i, (txt, w) in enumerate((("Ts (muestreo)", self.sp_ts), ("Decodificación", self.cb_q),
                                      ("Pulsos/canal/vuelta (x1)", self.sp_b))):
            l.addWidget(etiqueta(txt), 1 + i, 0)
            l.addWidget(w, 1 + i, 1)
        l.addWidget(b_cfg, 4, 0, 1, 2)
        l.setColumnStretch(0, 1)
        izq.addWidget(g)

        g = QtWidgets.QGroupBox("PID por zonas  (Kp · Ki · Kd)")
        l = QtWidgets.QGridLayout(g)
        self.sp_zon = {}
        for z, (nom, ini) in enumerate((("Centro", (250, 0, 15)), ("Media", (400, 0, 30)), ("Extremo", (600, 0, 35)))):
            l.addWidget(etiqueta(nom), z, 0)
            for j, c in enumerate("KID"):
                w = spin(0, 5000, 10 if c != "D" else 1, 1, ini[j])
                w.setMinimumWidth(75)
                w.valueChanged.connect(self.marcar_pid)
                self.sp_zon[z + 1, c] = w
                l.addWidget(w, z, j + 1)
        self.sp_lim = {}
        for i, (k, nom, txt, val) in enumerate((("F", "l1", "Fin del centro", 12), ("H", "l3", "Inicio extremo", 36),
                                                ("O", "mez", "Transición suave", 6))):
            w = spin(0.5, 45, 1, 1, val, " mm")
            w.valueChanged.connect(lambda v, k=k: self.enviar_seg(k, v))
            self.sp_lim[nom] = w
            l.addWidget(etiqueta(txt), 3 + i, 0, 1, 2)
            l.addWidget(w, 3 + i, 2, 1, 2)
        izq.addWidget(g)

        g = QtWidgets.QGroupBox("Neurona del seguidor")
        l = QtWidgets.QGridLayout(g)
        self.sp_mu, self.sp_wmax = spin(0, 0.2, 0.001, 4, 0), spin(0, 2, 0.1, 2, 0.5)
        self.sp_mu.valueChanged.connect(self.marcar_pid)
        self.sp_wmax.valueChanged.connect(self.marcar_pid)
        for i, (txt, w) in enumerate((("μ (0 = sin aprender)", self.sp_mu), ("Límite de pesos", self.sp_wmax))):
            l.addWidget(etiqueta(txt), i, 0)
            l.addWidget(w, i, 1, 1, 2)
        self.sp_nw, self.lb_nw = [], []
        for i, txt in enumerate(("w error", "w derivada", "w sesgo")):
            w, v = spin(-2, 2, 0.05, 3, 0), QtWidgets.QLabel("—")
            l.addWidget(etiqueta(txt), 2 + i, 0)
            l.addWidget(v, 2 + i, 1)
            l.addWidget(w, 2 + i, 2)
            self.sp_nw.append(w)
            self.lb_nw.append(v)
        b = QtWidgets.QPushButton("Aplicar pesos")
        b.clicked.connect(lambda: [self.enviar_seg(k, w.value()) for k, w in zip("XYZ", self.sp_nw)])
        l.addWidget(b, 5, 0, 1, 2)
        b = QtWidgets.QPushButton("Pesos a 0")
        b.clicked.connect(lambda: self.escribir("GR\n"))
        l.addWidget(b, 5, 2)
        izq.addWidget(g)

        self.btn_aplicar_pid = QtWidgets.QPushButton("Aplicar PID por zonas y neurona (verificar)")
        self.btn_aplicar_pid.setObjectName("primario")
        self.btn_aplicar_pid.clicked.connect(self.aplicar_pid)
        izq.addWidget(self.btn_aplicar_pid)
        self.lbl_pid = QtWidgets.QLabel("PID: sin cambios pendientes")
        self.lbl_pid.setWordWrap(True)
        izq.addWidget(self.lbl_pid)

        for txt, cmd in (("💾  GUARDAR en la flash del carro", "GG"), ("Recargar lo guardado", "GL")):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(lambda _=False, c=cmd: self.guardar_robot(c))
            izq.addWidget(b)

        b = QtWidgets.QPushButton("📈  Descargar última corrida")
        b.clicked.connect(lambda: self.guardar_robot("GW"))
        izq.addWidget(b)

        self.tabs_mot = QtWidgets.QTabWidget()
        self.paneles = [PanelMotor(m, self) for m in range(N_MOT)]
        for m, p in enumerate(self.paneles):
            sc = QtWidgets.QScrollArea()
            sc.setWidget(p)
            sc.setWidgetResizable(True)
            sc.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
            sc.setMinimumHeight(520)
            self.tabs_mot.addTab(sc, f"Motor {m + 1}")
        izq.addWidget(self.tabs_mot, 1)

        g = QtWidgets.QGroupBox("Datos")
        l = QtWidgets.QGridLayout(g)
        self.sp_win = spin(5, 120, 5, 0, 20, " s")
        b_lim = QtWidgets.QPushButton("Limpiar")
        b_lim.clicked.connect(self.limpiar)
        b_csv = QtWidgets.QPushButton("Guardar CSV…")
        b_csv.clicked.connect(self.guardar_csv)
        l.addWidget(QtWidgets.QLabel("Ventana"), 0, 0)
        l.addWidget(self.sp_win, 0, 1)
        l.addWidget(b_lim, 1, 0)
        l.addWidget(b_csv, 1, 1)
        b_met = QtWidgets.QPushButton("📊  Métricas de la corrida")
        b_met.clicked.connect(self.ver_metricas)
        b_ana = QtWidgets.QPushButton("Analizar un CSV…")
        b_ana.clicked.connect(self.analizar_csv)
        l.addWidget(b_met, 2, 0)
        l.addWidget(b_ana, 2, 1)
        self.sp_win.valueChanged.connect(lambda _: setattr(self, "dirty", True))
        izq.addWidget(g)

        # ---------- Panel derecho ----------
        der = QtWidgets.QVBoxLayout()
        der.setSpacing(6)
        der.setContentsMargins(0, 0, 0, 0)

        self.cards = []
        titulos = ["RPM_F", "Setpoint", "Error", "PWM total", "MAE (ventana)", "Sentido", "Posición"]
        claves = ["rpmf", "ref", "err", "u", "mae", "sen", "pos"]
        for m in range(N_MOT):
            fila = QtWidgets.QHBoxLayout()
            fila.setSpacing(6)
            lb = QtWidgets.QLabel(f"M{m + 1}")
            lb.setStyleSheet(f"color:{COLOR_M[m]}; font-weight:700; font-size:15px;")
            fila.addWidget(lb)
            d = {}
            for t, k in zip(titulos, claves):
                f, v = tarjeta(t)
                fila.addWidget(f)
                d[k] = v
            self.cards.append(d)
            der.addLayout(fila)

        fila = QtWidgets.QHBoxLayout()
        fila.setSpacing(6)
        lb = QtWidgets.QLabel("Línea")
        lb.setStyleSheet(f"color:{C_LIN}; font-weight:700; font-size:15px;")
        fila.addWidget(lb)
        self.cards_seg = {}
        for t, k in (("Posición", "pos"), ("Estado", "est"), ("Fase", "fase"), ("Giro", "giro"), ("V base", "vb"),
                     ("Rueda izq. / der.", "ruedas")):
            f, v = tarjeta(t)
            fila.addWidget(f)
            self.cards_seg[k] = v
        der.addLayout(fila)

        self.tabs = QtWidgets.QTabWidget()
        self.cv = [dict() for _ in range(N_MOT)]
        self.cs = {}                                # curvas del seguidor
        self.plots = []

        def plot(glw, fila, col, titulo, unidades, ultimo=False, leyenda=True):
            p = glw.addPlot(row=fila, col=col)
            p.showGrid(x=True, y=True, alpha=0.15)
            p.setMenuEnabled(False)
            p.setTitle(titulo, size="10pt")
            if unidades is not None:
                p.setLabel("left", unidades)
            ax = p.getAxis("left")
            ax.enableAutoSIPrefix(False)
            ax.setWidth(60)
            bx = p.getAxis("bottom")
            bx.enableAutoSIPrefix(False)
            if ultimo:
                p.setLabel("bottom", "Tiempo", units="s")
            else:
                bx.setStyle(showValues=False)
            if leyenda:
                p.addLegend(offset=(8, 4))
            if self.plots:
                p.setXLink(self.plots[0])
            self.plots.append(p)
            return p

        def curva(m, clave, p, color, nombre, ancho=2, dash=None, fill=False):
            pen = pg.mkPen(color, width=ancho, dash=dash) if dash else pg.mkPen(color, width=ancho)
            kw = {"fillLevel": 0, "brush": pg.mkBrush(color + "28")} if fill else {}
            self.cv[m][clave] = p.plot(pen=pen, name=nombre, **kw)

        # Pestaña 0: Control (velocidad + PWM)
        glw = pg.GraphicsLayoutWidget()
        self.p_vel, self.p_pwm = [], []
        for m in range(N_MOT):
            p = plot(glw, 0, m, f"Motor {m + 1} — velocidad", "RPM")
            curva(m, "ref", p, C_REF, "Setpoint", dash=[4, 3])
            curva(m, "rpm", p, C_RAW, "RPM sin filtrar", ancho=1)
            curva(m, "rpmf", p, C_F, "RPM_F (realimentada)")
            self.p_vel.append(p)
        for m in range(N_MOT):
            p = plot(glw, 1, m, f"Motor {m + 1} — PWM total", "%", ultimo=True, leyenda=False)
            curva(m, "u", p, COLOR_TOTAL, "u_T", fill=True)
            self.p_pwm.append(p)
        glw.ci.layout.setRowStretchFactor(0, 3)
        glw.ci.layout.setRowStretchFactor(1, 2)
        self.tabs.addTab(glw, "Control")

        # Pestaña 1: Aportes
        glw = pg.GraphicsLayoutWidget()
        self.p_ap = []
        for m in range(N_MOT):
            p = plot(glw, 0, m, f"Motor {m + 1} — aportes al PWM", "%", ultimo=True)
            for i in range(3):
                curva(m, f"a{i + 1}", p, COLORES_G[i], f"{NOMBRES_G[i]}·u{i + 1} {DESC_G[i]}")
            curva(m, "ut", p, COLOR_TOTAL, "u_T (total)", dash=[5, 3])
            p.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#3a4150", width=1)))
            self.p_ap.append(p)
        self.tabs.addTab(glw, "Aportes")

        # Pestaña 2: Pesos y error
        glw = pg.GraphicsLayoutWidget()
        self.p_w, self.p_err = [], []
        for m in range(N_MOT):
            p = plot(glw, 0, m, f"Motor {m + 1} — pesos de la Adaline", "")
            for i in range(N_W):
                curva(m, f"w{i}", p, COLORES_W[i], f"{NOMBRES_W[i]} · {DESC_W[i]}")
            p.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#3a4150", width=1)))
            self.p_w.append(p)
        for m in range(N_MOT):
            p = plot(glw, 1, m, f"Motor {m + 1} — error (SP − RPM_F)", "RPM", ultimo=True, leyenda=False)
            curva(m, "err", p, "#ef4444", "error", fill=True)
            p.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#3a4150", width=1)))
            self.p_err.append(p)
        glw.ci.layout.setRowStretchFactor(0, 3)
        glw.ci.layout.setRowStretchFactor(1, 2)
        self.tabs.addTab(glw, "Pesos y error")

        # Pestaña 3: Comparación de filtros (+ tabla de métricas)
        cont = QtWidgets.QWidget()
        vl = QtWidgets.QVBoxLayout(cont)
        vl.setContentsMargins(0, 0, 0, 0)
        glw = pg.GraphicsLayoutWidget()
        self.p_fil = []
        for m in range(N_MOT):
            p = plot(glw, 0, m, f"Motor {m + 1} — comparación de filtros", "RPM", ultimo=True)
            curva(m, "f_ref", p, C_REF, "Setpoint", dash=[4, 3])
            curva(m, "f_rpm", p, C_RAW, "Sin filtrar", ancho=1)
            curva(m, "f_mm", p, C_MM, "Media móvil")
            curva(m, "f_rv", p, C_RV, "Real–virtual (RPM_H)")
            curva(m, "f_virt", p, C_VIRT, "Modelo (RPM_V)", dash=[2, 2])
            curva(m, "f_ss", p, C_SS, "Subpasos (PIO)")
            self.p_fil.append(p)
        vl.addWidget(glw, 3)
        self.tabla = QtWidgets.QTableWidget(N_MOT * 5, 5)
        self.tabla.setHorizontalHeaderLabels(["Señal", "MAE [RPM]", "Sesgo [RPM]", "Ruido σ [RPM]", "Retardo [ms]"])
        self.tabla.verticalHeader().setVisible(False)
        self.tabla.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.tabla.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.tabla.setMaximumHeight(330)
        self.SENALES = [("Sin filtrar", "rpm"), ("Media móvil", "mm"), ("Real–virtual", "rv"), ("Modelo (virt)", "virt"),
                        ("Subpasos (PIO)", "ss")]
        for m in range(N_MOT):
            for j, (nom, _) in enumerate(self.SENALES):
                self.tabla.setItem(m * len(self.SENALES) + j, 0, QtWidgets.QTableWidgetItem(f"M{m + 1} · {nom}"))
        vl.addWidget(self.tabla, 2)
        self.tabs.addTab(cont, "Filtros")

        # Pestaña 4: Posición
        glw = pg.GraphicsLayoutWidget()
        self.p_pos = []
        for m in range(N_MOT):
            p = plot(glw, 0, m, f"Motor {m + 1} — posición angular", "grados", ultimo=True, leyenda=False)
            curva(m, "pos", p, COLOR_M[m], "PA")
            self.p_pos.append(p)
        self.tabs.addTab(glw, "Posición")

        # Pestaña 5: Seguidor (regleta en vivo + historia)
        glw = pg.GraphicsLayoutWidget()
        ps = glw.addPlot(row=0, col=0)
        ps.setMenuEnabled(False)
        ps.setTitle("Regleta — intensidad de línea L por sensor (v8)", size="10pt")
        ps.showGrid(x=False, y=True, alpha=0.15)
        ps.setLabel("bottom", "Posición", units="mm")
        ps.setLabel("left", "L (0–1023)")
        ps.getAxis("left").setWidth(60)
        ps.setXRange(-POS_MAX_MM - 4, POS_MAX_MM + 4, padding=0)
        ps.setYRange(0, 1100, padding=0)
        ps.getAxis("left").setTickSpacing(500, 250)
        self.xs_sens = np.linspace(-POS_MAX_MM, POS_MAX_MM, NUM_SENS)
        self.barras = pg.BarGraphItem(x=self.xs_sens, height=np.zeros(NUM_SENS), width=4.0,
                                      brush=pg.mkBrush(C_LIN + "99"), pen=pg.mkPen(C_LIN))
        ps.addItem(self.barras)
        self.linea_pos = pg.InfiniteLine(pos=0, angle=90, pen=pg.mkPen("#f5a524", width=3))
        ps.addItem(self.linea_pos)
        self.p_strip = ps
        glw.ci.layout.setRowStretchFactor(0, 3)
        p = plot(glw, 1, 0, "Posición de la línea", "mm", leyenda=False)
        self.cs["lpos"] = p.plot(pen=pg.mkPen(C_LIN, width=2))
        p.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#3a4150", width=1)))
        p.setYRange(-POS_MAX_MM - 3, POS_MAX_MM + 3, padding=0)
        p = plot(glw, 2, 0, "Giro y velocidad base", "RPM", leyenda=False)
        p.addLegend(offset=(-10, 4))
        self.cs["giro"] = p.plot(pen=pg.mkPen("#ef4444", width=2), name="giro (PID de posición)")
        self.cs["vbase"] = p.plot(pen=pg.mkPen("#4cc9f0", width=2), name="v_base")
        p.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#3a4150", width=1)))
        self.p_giro = p
        p = plot(glw, 3, 0, "Consigna y medida de cada rueda (M1 izq., M2 der.)", "RPM", leyenda=False)
        p.addLegend(offset=(-10, 4))
        for m in range(N_MOT):
            self.cs[f"ref{m}"] = p.plot(pen=pg.mkPen(COLOR_M[m], width=1, style=QtCore.Qt.PenStyle.DashLine),
                                        name=f"M{m + 1} consigna")
            self.cs[f"rpmf{m}"] = p.plot(pen=pg.mkPen(COLOR_M[m], width=2), name=f"M{m + 1} medida")
        self.p_ruedas = p
        p = plot(glw, 4, 0, "Fase (0 sigue · 1 inercia · 2 búsqueda · 3 parada)", "", ultimo=True, leyenda=False)
        self.cs["fase"] = p.plot(pen=pg.mkPen("#f472b6", width=2))
        p.setYRange(-0.2, 3.2, padding=0)
        glw.ci.layout.setRowStretchFactor(1, 2)
        glw.ci.layout.setRowStretchFactor(2, 2)
        glw.ci.layout.setRowStretchFactor(3, 3)
        glw.ci.layout.setRowStretchFactor(4, 1)
        self.plots_seg = self.plots[-4:]            # sus ejes X se fijan explícitamente al dibujar la pestaña
        self.tabs.addTab(glw, "Seguidor")

        self.tabs.currentChanged.connect(lambda _: setattr(self, "dirty", True))
        der.addWidget(self.tabs, 1)

        self.txt_log = QtWidgets.QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(500)
        self.txt_log.setMaximumHeight(100)
        der.addWidget(self.txt_log)

        der_w = QtWidgets.QWidget()
        der_w.setLayout(der)
        div = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        div.addWidget(scroll)
        div.addWidget(der_w)
        div.setChildrenCollapsible(False)
        div.setStretchFactor(0, 0)
        div.setStretchFactor(1, 1)
        div.setSizes([PANEL_MIN_W + 40, 1000])
        raiz.addWidget(div)

    # ------------------------- Conexión serie -------------------------
    def refrescar_puertos(self):
        self.cb_puerto.clear()
        elegido = 0
        for i, p in enumerate(list_ports.comports()):
            self.cb_puerto.addItem(f"{p.device} — {p.description}", p.device)
            if p.vid == 0x2E8A:
                elegido = i
        if self.cb_puerto.count():
            self.cb_puerto.setCurrentIndex(elegido)

    def alternar_conexion(self):
        if self.ser:
            self.desconectar()
            return
        dev = self.cb_puerto.currentData()
        if not dev:
            self.log("No hay puerto seleccionado")
            return
        try:
            self.ser = serial.Serial(dev, BAUD, timeout=0, write_timeout=0.2)
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.log(f"No se pudo abrir {dev}: {e}")
            return
        self.rx = b""
        self.rec, self.rec_ts = [], TS
        self.btn_con.setText("Desconectar")
        self.log(f"Conectado a {dev}")
        self.set_modo("idle")
        self.escribir("G?\n")                       # lee los parámetros del seguidor que tiene el robot
        QtCore.QTimer.singleShot(800, lambda: self.escribir("GW\n"))     # y la última corrida
        if self.chk_live.isChecked():
            self.escribir("v8\n")

    def desconectar(self):
        if self.pid_tx is not None:
            self.fin_pid(False, "desconectado")
        self.pid_tx = None
        self.pid_pendiente = False
        self.lbl_pid.setText("PID: desconectado; vuelva a leer al conectar")
        if self.ser:
            try:
                self.ser.write(b"x")
                self.ser.close()
            except (serial.SerialException, OSError):
                pass
        self.ser = None
        self.btn_con.setText("Conectar")
        self.set_modo("desc")
        self.log("Desconectado")

    def escribir(self, texto):
        if self.ser:
            try:
                self.ser.write(texto.encode("ascii"))
            except (serial.SerialException, OSError):
                self.log("El robot no recibe datos: revise que haya terminado de calibrar y reinícielo")

    def leer_serial(self):
        if not self.ser:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.rx += self.ser.read(n)
        except (serial.SerialException, OSError):
            self.log("Conexión perdida")
            self.desconectar()
            return
        while b"\n" in self.rx:
            linea, self.rx = self.rx.split(b"\n", 1)
            self.procesar(linea.decode("ascii", "ignore").strip())
        if len(self.rx) > 20_000:
            self.rx = b""

    # --------------------------- Modos ---------------------------
    def activo(self):
        return self.modo in ("manual", "perfil", "seguir")

    def set_modo(self, modo):
        self.modo = modo
        textos = {"desc": ("Desconectado", "#8b93a4"), "idle": ("Listo", "#22c55e"),
                  "manual": ("Control manual en marcha", "#4cc9f0"),
                  "perfil": ("Perfil automático en marcha", "#f5a524"),
                  "lectura": ("Lectura en marcha", "#f5a524"),
                  "seguir": ("Seguidor de línea en marcha", "#22c55e")}
        txt, color = textos[modo]
        self.lbl_estado.setText(f"<span style='color:{color}'>●</span>  {txt}")
        conectado = self.ser is not None
        for b in self.btns_modo:
            b.setEnabled(conectado and modo == "idle")
        self.btn_stop.setEnabled(conectado)
        for w in (self.sp_ts, self.cb_q, self.sp_b):          # T/Q/B: solo en reposo o manual
            w.setEnabled(conectado and modo in ("idle", "manual"))

    def lanzar(self, cmd, modo):
        if self.pid_tx is not None:
            self.log("PID: espere la verificación")
            return False
        if not self.ser or self.modo != "idle":
            return False
        self.limpiar()
        self.formato = "lec" if cmd == "l" else "ctrl"
        self.dt = 0.1 if self.formato == "lec" else self.ts
        self.escribir(cmd)
        self.set_modo(modo)
        return True

    def iniciar_manual(self):
        if not self.ser or self.modo != "idle":
            return
        for p in self.paneles:                  # arranca siempre con setpoint 0 por seguridad
            for w in (p.sp, p.sl):
                w.blockSignals(True)
                w.setValue(0)
                w.blockSignals(False)
        self.lanzar("m", "manual")

    def iniciar_seguir(self):
        if self.pid_pendiente or self.pid_tx is not None:
            self.log("PID: aplique y verifique los cambios antes de arrancar")
            return
        if not self.ser or self.modo != "idle":
            return
        for p in self.paneles:
            for w in (p.sp, p.sl):
                w.blockSignals(True)
                w.setValue(0)
                w.blockSignals(False)
        self.lanzar("s", "seguir")

    def iniciar_perfil(self):
        self.lanzar("p", "perfil")

    def parar(self):
        if not self.ser:
            return
        self.escribir("x")
        QtCore.QTimer.singleShot(1500, self._forzar_idle)

    def _forzar_idle(self):
        if self.ser and self.modo not in ("idle", "desc"):
            self.set_modo("idle")

    # --------------------------- Envío de parámetros ---------------------------
    def enviar_motor(self, panel, cmd):
        """Envía un comando de un panel: al motor del panel o a ambos ('*') si hay sincronización."""
        if not (self.activo() or self.modo == "idle"):
            return
        sync = self.chk_sync.isChecked()
        self.escribir(f"{'*' if sync else panel.m + 1}{cmd}\n")
        if sync:
            for p in self.paneles:
                if p is not panel:
                    p.copiar_de(panel)

    def enviar_todo(self):
        """Tras arrancar un modo el firmware reinicia sus parámetros: se reenvían los de pantalla."""
        for p in self.paneles:
            self.escribir("".join(f"{p.m + 1}{c}\n" for c in p.cmds_todo()))

    def _sync_toggle(self, on):
        if on:
            self.paneles[1].copiar_de(self.paneles[0])
            if self.activo():
                self.enviar_todo()
            self.log("Sincronización activa: el motor 2 copia los parámetros del motor 1")

    def enviar_cfg(self):
        if self.modo not in ("idle", "manual"):
            return
        self.escribir(f"T{self.sp_ts.value():.1f}\nQ{(1, 2, 4)[self.cb_q.currentIndex()]}\nB{self.sp_b.value():.1f}\n")

    # --------------------------- Regleta y seguidor ---------------------------
    def cmd_regleta(self, cmd):
        if not self.ser:
            return
        if self.modo == "seguir":
            self.log("Detenga el seguidor (Esc) antes de recalibrar")
            return
        self.escribir(cmd + "\n")

    def _live_toggle(self, on):
        if not self.ser:
            return
        self.escribir("v8\n" if on else "v9\n")

    def _mostrar_cal(self, validos=None):
        b = "✔" if self.blanco else "✘"
        n = "✔" if self.negro else "✘"
        extra = f" · {validos}/{NUM_SENS} sensores con contraste" if validos is not None else ""
        color = "#22c55e" if self.cal_ok else "#f5a524"
        self.lbl_cal.setText(f"<span style='color:{color}'>Blanco {b} · Negro {n}{extra}</span>")

    def mostrar_corrida(self):
        if not self.rec:
            self.log("El robot no tiene ninguna corrida guardada")
            return
        self.limpiar()
        self.formato, self.dt = "ctrl", self.rec_ts
        nuevo = len(self.rec[0]) == 17 + NUM_SENS            # firmware con registro ampliado (R2)
        nombres = ["lpos", "giro", "vbase", "ref_1", "ref_2", "rpmf_1", "rpmf_2", "u_1", "u_2",
                   "nw0", "nw1", "nw2", "fase", "zona", "err_1", "err_2", "lest"]
        if nuevo:
            nombres += ["vbo", "sat_u1", "sat_u2", "sat_giro", "vb_rec"] + [f"L{i}" for i in range(NUM_SENS)]
        tiene_plan = "plan" in self.rec_par
        if tiene_plan: nombres += ["plan"]
        self._nueva_tabla(nombres)
        for i, v in enumerate(self.rec):
            if nuevo:
                pos, giro, vb, vbo, r1, r2, y1, y2, u1, u2, w0, w1, w2, fase, zona, est, fl = v[:17]
                fila = [pos / 10.0, giro, vb, r1, r2, y1, y2, u1, u2, w0 / 60.0, w1 / 60.0, w2 / 60.0, fase, zona,
                        r1 - y1, r2 - y2, est,
                        vbo, 1.0 if int(fl) & 1 else 0.0, 1.0 if int(fl) & 2 else 0.0,
                        1.0 if int(fl) & 4 else 0.0, 1.0 if int(fl) & 8 else 0.0] + [x * 4.0 for x in v[17:]]
            else:
                v = list(v)
                v[0] /= 10.0
                v[9:12] = [x / 1000.0 for x in v[9:12]]
                fila = v + [v[3] - v[5], v[4] - v[6], 1 if v[12] == 0 else 2]
            if tiene_plan: fila.append(self.rec_par["plan"])
            self._fila((i + 1) * self.rec_ts, fila)
        self.sp_win.setValue(min(120, len(self.rec) * self.rec_ts))
        self.tabs.setCurrentIndex(5)

        carpeta = os.path.join(os.path.dirname(os.path.abspath(__file__)), "corridas")
        sello = time.strftime("corrida_%Y%m%d_%H%M%S")
        ruta = os.path.join(carpeta, sello + ".csv")
        buf = io.StringIO()
        w = csv.writer(buf, lineterminator="\n")
        w.writerow(["t_s"] + self.nombres)
        w.writerows(self.buf[:self.n].tolist())
        texto_csv = buf.getvalue()
        try:
            os.makedirs(carpeta, exist_ok=True)
            previos = sorted(f for f in os.listdir(carpeta) if f.endswith(".csv"))
            repetida = False
            if previos:                                   # la caja negra devuelve la última corrida cada vez que se conecta
                with open(os.path.join(carpeta, previos[-1]), newline="") as f:
                    repetida = f.read().replace("\r\n", "\n") == texto_csv
            if repetida:
                self.log(f"Esa corrida ya estaba guardada ({previos[-1]}); no se duplica")
            else:
                with open(ruta, "w", newline="") as f:
                    f.write(texto_csv)
                if self.rec_par:
                    with open(ruta[:-4] + "_params.json", "w", encoding="utf-8") as f:
                        json.dump({"seg": self.rec_par, "motores": self.rec_mot, "ts_s": self.rec_ts}, f, indent=1)
                self.log(f"Corrida guardada en {ruta}")
        except OSError as e:
            self.log(f"No se pudo guardar el CSV: {e}")
        self.mostrar_metricas(sello, self.rec_par, self.rec_mot)

    # ---------------- métricas de la corrida ----------------
    def _secciones_params(self, par, mot):
        if not par:
            return []
        etq = [("Velocidad de crucero / mínima", f"{par.get('v', 0):.0f} / {par.get('vmin', 0):.0f} RPM", ""),
               ("Kp por zona (centro, media, extremo)", f"{par.get('kp1', 0):.0f} / {par.get('kp2', 0):.0f} / {par.get('kp3', 0):.0f}", ""),
               ("Kd por zona", f"{par.get('kd1', 0):.0f} / {par.get('kd2', 0):.0f} / {par.get('kd3', 0):.0f}", ""),
               ("Ki por zona", f"{par.get('ki1', 0):.1f} / {par.get('ki2', 0):.1f} / {par.get('ki3', 0):.1f}", ""),
               ("Fronteras de zona / mezcla", f"{par.get('lim1', 0):.0f} / {par.get('lim3', 0):.0f} / {par.get('mezcla', 0):.0f} mm", ""),
               ("Rampa / límite por rueda", f"{par.get('acel', 0):.0f} RPM/s / {par.get('vlim', 0):.0f} RPM", ""),
               ("Pivote / inercia / búsqueda", f"{par.get('pivote', 0):.0f} RPM / {par.get('inercia', 0):.0f} ms / {par.get('busqueda', 0):.0f} ms", ""),
               ("Neurona (mu / wmax)", f"{par.get('mu', 0):.4f} / {par.get('wmax', 0):.2f}", ""),
               ("Periodo de control", f"{par.get('ts_us', 0) / 1000.0:.1f} ms", "")]
        for m in mot:
            etq.append((f"Motor {int(m.get('m', 0))}: G1/G2/G3, media móvil, realim.",
                        f"{m.get('g1', 0):.2f} / {m.get('g2', 0):.2f} / {m.get('g3', 0):.2f}, M={int(m.get('M', 0))}, F={int(m.get('fb', 0))}",
                        f"Kp {m.get('kp', 0):.3f}, Ti {m.get('ti', 0):.3f}, Td {m.get('td', 0):.4f}"))
        return [("Parámetros con los que se hizo la corrida", etq)]

    def mostrar_metricas(self, titulo, par=None, mot=None, cols=None, ts=None):
        if calc_metricas is None:
            self.log("Falta metricas_corrida.py junto a la interfaz: no se pueden calcular las métricas")
            return
        if cols is None:
            if self.buf is None or self.n < 10:
                self.log("No hay una corrida cargada")
                return
            cols = {nom: self.buf[:self.n, i + 1].copy() for i, nom in enumerate(self.nombres)}
            ts = self.rec_ts
        try:
            m = calc_metricas(cols, ts, par)
        except (KeyError, ValueError) as e:
            self.log(f"No se pudieron calcular las métricas: {e}")
            return
        secc = m["secciones"] + self._secciones_params(par or {}, mot or [])
        self.ult_metricas = (titulo, secc)
        d = m["datos"]
        self.log(f"Métricas: {d.get('perdidas', 0)} pérdidas de línea ({d.get('pct_sin_linea', 0):.0f} % del tiempo sin línea), "
                 f"v máx {d.get('v_max_ms', 0):.2f} m/s, saturación PWM M1 {d.get('sat_u1_pct', 0):.1f} % / M2 {d.get('sat_u2_pct', 0):.1f} %")
        self.ver_metricas()

    def ver_metricas(self):
        if self.ult_metricas is None:
            self.log("Todavía no hay una corrida para mostrar (descargue la última corrida o analice un CSV)")
            return
        titulo, secc = self.ult_metricas
        self._dlg_metricas = DialogoMetricas(self, f"Métricas — {titulo}", secc)
        self._dlg_metricas.show()

    def analizar_csv(self):
        ruta, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Analizar corrida", os.path.join(os.path.dirname(os.path.abspath(__file__)), "corridas"), "CSV (*.csv)")
        if not ruta:
            return
        try:
            from metricas_corrida import leer_csv, leer_params
            cols, ts = leer_csv(ruta)
            pj = leer_params(ruta) or {}
        except (OSError, ValueError, KeyError, ImportError) as e:
            self.log(f"No se pudo leer {ruta}: {e}")
            return
        self.mostrar_metricas(os.path.basename(ruta), pj.get("seg"), pj.get("motores"), cols, ts)

    def guardar_robot(self, cmd):
        if cmd in ("GG", "GL") and (self.pid_pendiente or self.pid_tx is not None):
            self.log("PID: aplique y verifique los cambios antes de guardar o recargar")
            return
        if self.modo != "idle":
            self.log("Conecte y detenga el robot antes de guardar o recargar")
            return
        self.escribir(cmd + "\n")

    def marcar_pid(self, *_):
        self.pid_pendiente = True
        self.lbl_pid.setText("PID: cambios pendientes; pulse Aplicar")

    def leer_parametros(self):
        if self.pid_tx is not None or self.pid_pendiente:
            self.log("PID: aplique los cambios pendientes antes de leer")
            return
        self.escribir("G?\n")

    def aplicar_pid(self):
        if not self.ser or self.modo != "idle" or self.pid_tx is not None:
            self.log("PID: conecte y detenga el robot antes de aplicar")
            return
        widgets = {f"{z}{c}": w for (z, c), w in self.sp_zon.items()}
        widgets.update(U=self.sp_mu, J=self.sp_wmax)
        for w in widgets.values():
            w.interpretText()
        esperado = {k: w.value() for k, w in widgets.items()}
        tx = {"esperado": esperado, "recibido": {}, "cola": list(esperado.items()), "leyendo": False}
        self.pid_tx = tx
        self.pid_pendiente = True
        self.lbl_pid.setText("PID: enviando y verificando...")
        self.btn_aplicar_pid.setEnabled(False)
        for w in widgets.values():
            w.setEnabled(False)
        self.log("PID: iniciando aplicación de 11 parámetros")
        def paso():
            if self.pid_tx is not tx:
                return
            if not self.ser or self.modo != "idle":
                self.fin_pid(False, "conexión o reposo perdido")
                return
            if tx["cola"]:
                k, v = tx["cola"].pop(0)
                cmd = f"G{k}{v:.6f}"
                self.log("TX > " + cmd)
                self.escribir(cmd + "\n")
                QtCore.QTimer.singleShot(100, paso)
            else:
                tx["leyendo"] = True
                self.log("TX > G? (lectura de valores activos)")
                self.escribir("G?\n")
                QtCore.QTimer.singleShot(5000, lambda: self.fin_pid(False, "respuesta incompleta o timeout") if self.pid_tx is tx else None)
        paso()

    def verificar_pid(self, linea):
        tx = self.pid_tx
        if tx is None or not tx["leyendo"]:
            return
        d = {k: float(v) for k, v in re.findall(r"(\w+)=([-+0-9.]+)", linea)}
        r = tx["recibido"]
        if linea.startswith("# ZON") and d.get("z") in (1, 2, 3):
            for c in "KID":
                if {"K": "kp", "I": "ki", "D": "kd"}[c] in d:
                    r[f"{int(d['z'])}{c}"] = d[{"K": "kp", "I": "ki", "D": "kd"}[c]]
        elif linea.startswith("# NEU") and "mu" in d:
            r["U"] = d["mu"]
        elif linea.startswith("# LIM") and "wmax" in d:
            r["J"] = d["wmax"]
        if all(k in r for k in tx["esperado"]):
            fallos = []
            for k, v in tx["esperado"].items():
                tol = 0.000051 if k == "U" else 0.0051
                ok = abs(r[k] - v) <= tol
                self.log(f"{'OK' if ok else 'ERROR'} G{k}: solicitado={v:g}, activo={r[k]:g}")
                if not ok:
                    fallos.append(k)
            self.fin_pid(not fallos, "diferencias: " + ", ".join(fallos) if fallos else "11/11 valores confirmados por RP2040")

    def fin_pid(self, ok, mensaje):
        self.pid_tx = None
        self.pid_pendiente = not ok
        self.btn_aplicar_pid.setEnabled(True)
        for w in list(self.sp_zon.values()) + [self.sp_mu, self.sp_wmax]:
            w.setEnabled(True)
        self.lbl_pid.setText(("PID VERIFICADO: " if ok else "PID NO VERIFICADO: ") + mensaje)
        self.log(self.lbl_pid.text())

    def _eco_cfg(self, linea):
        d = {k: float(v) for k, v in re.findall(r"(\w+)=([-+0-9.]+)", linea)}
        def pon(w, v):
            w.blockSignals(True)
            if isinstance(w, QtWidgets.QCheckBox):
                w.setChecked(bool(v))
            elif isinstance(w, QtWidgets.QComboBox):
                w.setCurrentIndex(int(v))
            else:
                w.setValue(v)
            w.blockSignals(False)
        tipo = linea.split()[1]
        if tipo == "ZON":
            for c in "KID":
                if not self.pid_pendiente:
                    pon(self.sp_zon[int(d["z"]), c], d[{"K": "kp", "I": "ki", "D": "kd"}[c]])
        elif tipo == "LIM":
            for k, w in self.sp_lim.items():
                pon(w, d[k])
            if not self.pid_pendiente:
                pon(self.sp_wmax, d["wmax"])
        elif tipo == "NEU":
            if not self.pid_pendiente:
                pon(self.sp_mu, d["mu"])
            for i, k in enumerate(("w_e", "w_de", "w_sesgo")):
                self.lb_nw[i].setText(f"{d[k]:+.3f}")
        elif tipo == "MOT":
            p = self.paneles[int(d["m"]) - 1]
            p.g = [d["g1"], d["g2"], d["g3"]]
            p._mostrar_g()
            for w, k in ((p.kp, "kp"), (p.ti, "ti"), (p.td, "td"), (p.alfa, "alfa"), (p.chk_aprende, "apr"),
                         (p.chk_norm, "nor"), (p.chk_sesgo, "ses"), (p.chk_w3, "w3"), (p.cb_f, "fb"), (p.spm, "M")):
                pon(w, d[k])

    def aplicar_plan(self):
        if not self.ser or self.modo != "idle":
            self.log("Detén el robot antes de aplicar el plan")
            return
        self.escribir("".join(f"G{c}{self.sp_plan[k].value():g}\n" for k,c in zip(("mid","acc4","dec4","rect4","pred4"),"DKIRL")) + f"GQ{self.cb_plan.currentIndex()+1}\nG?\n")

    def enviar_seg(self, clave, valor):
        """Un parámetro del seguidor cambió en pantalla: se aplica al instante en el robot."""
        if self.ser and self.modo in ("idle", "manual", "seguir"):
            self.escribir(f"G{clave}{valor:g}\n")

    def _eco_seg(self, linea):
        """'# SEG v=800 vmin=300 ...' -> actualiza los controles sin reenviar nada."""
        for nombre, val in re.findall(r"(\w+)=([-+0-9.]+)", linea):
            try:
                v = float(val)
            except ValueError:
                continue
            if nombre == "signo":
                self.cb_signo.blockSignals(True)
                self.cb_signo.setCurrentIndex(0 if v >= 0 else 1)
                self.cb_signo.blockSignals(False)
                continue
            k = SEG_ECO.get(nombre)
            if k and k in self.sp_seg:
                sp = self.sp_seg[k]
                sp.blockSignals(True)
                sp.setValue(v)
                sp.blockSignals(False)

    def _linea_regleta(self, partes):
        """DATA,TRACK,<pos>,<estado>,L0..L15"""
        if len(partes) != 4 + NUM_SENS:
            return
        try:
            pos = float(partes[2])
            L = np.array([float(x) for x in partes[4:]])
        except ValueError:
            return
        self.pos_live = pos
        self.est_live = partes[3]
        self.L = L
        self.barras.setOpts(height=L)
        self.linea_pos.setValue(pos)

    # ------------------------------ Datos ------------------------------
    def limpiar(self):
        self.n = 0
        self.t_acum = 0.0
        for d in self.cv:
            for c in d.values():
                c.setData([], [])
        for c in self.cs.values():
            c.setData([], [])
        for d in self.cards:
            for v in d.values():
                v.setText("—")
        for p in self.paneles:
            for v in p.v_w:
                v.setText("—")
        for r in range(self.tabla.rowCount()):
            for c in range(1, 5):
                self.tabla.setItem(r, c, QtWidgets.QTableWidgetItem(""))
        self.dirty = True

    def _nueva_tabla(self, nombres):
        """Define las columnas de datos (sin la de tiempo, que es la 0 de buf)."""
        self.nombres = list(nombres)
        self.idx = {nom: i + 1 for i, nom in enumerate(self.nombres)}
        self.buf = np.full((MAX_PTS, len(self.nombres) + 1), np.nan)
        self.n = 0
        self.t_acum = 0.0

    def _fila(self, t, valores):
        if self.buf is None:
            return
        if self.n >= MAX_PTS:
            corte = MAX_PTS // 10
            self.buf[:self.n - corte] = self.buf[corte:self.n]
            self.n -= corte
        self.buf[self.n, 0] = t
        self.buf[self.n, 1:] = valores
        self.n += 1
        self.dirty = True

    def procesar(self, linea):
        if not linea:
            return
        if linea.startswith("DATA,TRACK,"):
            self._linea_regleta(linea.split(","))
            return
        if linea.startswith(("DATA,", "BEGIN,ADC", "BEGIN,X", "BEGIN,Y", "BEGIN,L", "END,VIS")):
            return                              # diagnósticos v1-v7: no se grafican aquí
        if linea.startswith("CAPTURE,"):
            if "WHITE" in linea:
                self.blanco = True
            elif "BLACK" in linea:
                self.negro = True
            self._mostrar_cal()
            self.log(linea)
            return
        if linea.startswith("CALIBRATION,VALID_SENSORS"):
            p = linea.split(",")
            try:
                validos = int(p[2])
            except (IndexError, ValueError):
                validos = None
            self.cal_ok = self.blanco and self.negro and validos is not None and validos >= 8
            self._mostrar_cal(validos)
            self.log(linea)
            if self.cal_ok and self.chk_live.isChecked():
                self.escribir("v8\n")
            return
        if linea.startswith(("WARNING,", "ERROR,")):
            self.log(linea)
            return
        if linea.startswith("END,TRACK"):
            if self.chk_live.isChecked() and self.ser:
                self.escribir("v8\n")          # 'x' también detiene la regleta en vivo: se reanuda
            return
        if linea.startswith("BEGIN,TRACK"):
            return
        if linea.startswith("RH,"):
            p = linea.split(",")
            self.rec, self.rec_ts = [], int(p[2]) / 1e6
            self.rec_par, self.rec_mot = {}, []
            self.log(f"Descargando la última corrida ({p[1]} muestras)…")
            return
        if linea.startswith("# PLAN "):
            d = dict(re.findall(r"(\w+)=([-+0-9.]+)", linea))
            if "plan" in d:
                self.cb_plan.setCurrentIndex(int(d["plan"])-1)
            for k,w in self.sp_plan.items():
                if k in d: w.setValue(float(d[k]))
            self.log(linea)
            return
        if linea.startswith("RP,"):
            self.rec_par = {k: float(v) for k, v in re.findall(r"(\w+)=([-+0-9.eE]+)", linea)}
            return
        if linea.startswith("RM,"):
            self.rec_mot.append({k: float(v) for k, v in re.findall(r"(\w+)=([-+0-9.eE]+)", linea)})
            return
        if linea.startswith(("R,", "R2,")):
            try:
                v = [float(x) for x in linea.split(",")[1:]]
            except ValueError:
                return
            if (linea.startswith("R,") and len(v) == 14) or (linea.startswith("R2,") and len(v) == 17 + NUM_SENS):
                self.rec.append(v)
            return
        if linea == "RF":
            self.mostrar_corrida()
            return
        if linea.startswith(("# ZON", "# LIM", "# NEU", "# MOT")):
            self._eco_cfg(linea)
            self.log(linea)
            self.verificar_pid(linea)
            return
        if linea.startswith("# SEG"):
            self._eco_seg(linea)
            self.log(linea.lstrip("# ").strip())
            return
        if linea.startswith("#"):
            m = re.search(r"ts_ms=([0-9.]+)", linea)
            if m and "CFG" in linea:
                self.ts = float(m.group(1)) / 1000.0
                if self.formato == "ctrl":
                    self.dt = self.ts
                self.sp_ts.blockSignals(True)
                self.sp_ts.setValue(self.ts * 1000.0)
                self.sp_ts.blockSignals(False)
                mq = re.search(r"mult=(\d)", linea)
                if mq and int(mq.group(1)) in (1, 2, 4):
                    self.cb_q.blockSignals(True)
                    self.cb_q.setCurrentIndex((1, 2, 4).index(int(mq.group(1))))
                    self.cb_q.blockSignals(False)
            elif linea.startswith("# Lectura"):
                self.limpiar()
                self.formato = "lec"
                self.dt = 0.1
                self._nueva_tabla(["rpm_1", "rpmf_1", "rpm_2", "rpmf_2"])
            elif "Listo" in linea:
                self.set_modo("idle")
                return
            self.log(linea.lstrip("# ").strip())
            return
        if linea.startswith("Comandos"):
            self.log(linea)
            return

        partes = linea.split(",")
        if partes[0] == "k":                    # cabecera de una corrida nueva
            self.limpiar()
            self.formato = "ctrl"
            self.dt = self.ts
            self.ncols_hdr = len(partes)
            self._nueva_tabla(partes[1:])
            return
        if partes[0] == "L" and self.formato == "lec" and len(partes) == 4:
            try:
                t, r1, r2 = (float(x) for x in partes[1:])
            except ValueError:
                return
            self._fila(t, [r1, r1, r2, r2])
            return
        try:
            v = [float(x) for x in partes]
        except ValueError:
            self.log(linea)
            return
        if self.formato == "ctrl" and len(v) == self.ncols_hdr and self.buf is not None:
            # el firmware envía 1 de cada k muestras: el tiempo avanza según el índice n recibido
            n_prev = getattr(self, "n_tel", None)
            paso = int(v[0] - n_prev) if n_prev is not None and v[0] > n_prev else 1
            self.n_tel = v[0]
            self.t_acum += self.ts * paso
            self._fila(self.t_acum, v[1:])

    # ----------------------------- Render -----------------------------
    @staticmethod
    def _set(curva, t, y):
        if y is None:
            curva.setData([], [])
        else:
            curva.setData(t, y, connect="finite")

    @staticmethod
    def _ajustar_y(plot, *series, minimo=0.0, incluir_cero=False):
        trozos = [s[np.isfinite(s)] for s in series if s is not None and s.size]
        trozos = [s for s in trozos if s.size]
        if not trozos:
            return
        v = np.concatenate(trozos)
        lo, hi = float(v.min()), float(v.max())
        if incluir_cero:
            lo, hi = min(lo, 0.0), max(hi, 0.0)
        if hi - lo < minimo:
            c = 0.5 * (hi + lo)
            lo, hi = c - 0.5 * minimo, c + 0.5 * minimo
        pad = 0.08 * (hi - lo)
        plot.setYRange(lo - pad, hi + pad, padding=0)

    def render(self):
        if not self.dirty or self.n == 0:
            return
        self.dirty = False
        W = self.sp_win.value()
        N = int(W / self.dt) + 2
        a = self.buf[max(0, self.n - N):self.n]
        t = a[:, 0]
        xmax = max(t[-1], W)
        self.plots[0].setXRange(xmax - W, xmax, padding=0)

        def col(nom, m, f=1.0):
            i = self.idx.get(f"{nom}_{m + 1}")
            return None if i is None else a[:, i] * f

        k = 100.0 / PWM_MAX
        pest = self.tabs.currentIndex()

        def colg(nom):
            i = self.idx.get(nom)
            return None if i is None else a[:, i]

        lpos, lest, giro, vbase, fase = colg("lpos"), colg("lest"), colg("giro"), colg("vbase"), colg("fase")
        if pest == 5:
            for p in self.plots_seg:
                p.setXRange(xmax - W, xmax, padding=0)
            self._set(self.cs["lpos"], t, lpos)
            self._set(self.cs["giro"], t, giro)
            self._set(self.cs["vbase"], t, vbase)
            self._set(self.cs["fase"], t, fase)
            self._ajustar_y(self.p_giro, giro, vbase, minimo=200, incluir_cero=True)
            self._ajustar_y(self.p_ruedas, col("ref", 0), col("ref", 1), col("rpmf", 0), col("rpmf", 1), minimo=200,
                            incluir_cero=True)
        cs = self.cards_seg
        ok = lambda x: x is not None and np.isfinite(x[-1])
        cs["pos"].setText(f"{lpos[-1]:+.1f} mm" if ok(lpos) else "—")
        cs["est"].setText(EST_LIN[int(lest[-1])] if ok(lest) and 0 <= int(lest[-1]) < 3 else "—")
        cs["fase"].setText(FASES[int(fase[-1])] if ok(fase) and 0 <= int(fase[-1]) < 4 else "—")
        cs["giro"].setText(f"{giro[-1]:+.0f}" if ok(giro) else "—")
        cs["vb"].setText(f"{vbase[-1]:.0f}" if ok(vbase) else "—")
        r1, r2 = col("ref", 0), col("ref", 1)
        cs["ruedas"].setText(f"{r1[-1]:.0f} / {r2[-1]:.0f}" if ok(r1) and ok(r2) else "—")
        for i in range(3):
            w = colg(f"nw{i}")
            if ok(w):
                self.lb_nw[i].setText(f"{w[-1]:+.3f}")
        for m in range(N_MOT):
            cv = self.cv[m]
            ref, rpm, rpmf = col("ref", m), col("rpm", m), col("rpmf", m)
            if pest == 0:
                self._set(cv["ref"], t, ref)
                self._set(cv["rpm"], t, rpm)
                self._set(cv["rpmf"], t, rpmf)
                self._set(cv["u"], t, col("u", m, k))
                self._ajustar_y(self.p_vel[m], ref, rpmf, minimo=200)
                self.p_pwm[m].setYRange(-105, 105, padding=0)
            elif pest == 1:
                aps = [col(f"a{i + 1}", m, k) for i in range(3)]
                ut = col("u", m, k)
                for i in range(3):
                    self._set(cv[f"a{i + 1}"], t, aps[i])
                self._set(cv["ut"], t, ut)
                self._ajustar_y(self.p_ap[m], ut, *aps, minimo=10, incluir_cero=True)
            elif pest == 2:
                ws = [col(f"w{i}", m) for i in range(N_W)]
                err = col("err", m)
                for i in range(N_W):
                    self._set(cv[f"w{i}"], t, ws[i])
                self._set(cv["err"], t, err)
                self._ajustar_y(self.p_w[m], *ws, minimo=0.2, incluir_cero=True)
                self._ajustar_y(self.p_err[m], err, minimo=100, incluir_cero=True)
            elif pest == 3:
                mm, rv, vt, ss = col("mm", m), col("rv", m), col("virt", m), col("ss", m)
                self._set(cv["f_ref"], t, ref)
                self._set(cv["f_rpm"], t, rpm)
                self._set(cv["f_mm"], t, mm)
                self._set(cv["f_rv"], t, rv)
                self._set(cv["f_virt"], t, vt)
                self._set(cv["f_ss"], t, ss)
                self._ajustar_y(self.p_fil[m], ref, rpm, mm, rv, vt, ss, minimo=200)
            elif pest == 4:
                pos = col("pos", m)
                self._set(cv["pos"], t, pos)
                self._ajustar_y(self.p_pos[m], pos, minimo=90)
            else:
                self._set(self.cs[f"ref{m}"], t, ref)
                self._set(self.cs[f"rpmf{m}"], t, rpmf)

            # Tarjetas y pesos en vivo
            c = self.cards[m]
            if rpmf is not None and np.isfinite(rpmf[-1]):
                r = rpmf[-1]
                c["rpmf"].setText(f"{r:.0f}")
                c["sen"].setText("PARADO" if abs(r) < 8 else ("ADELANTE" if r > 0 else "ATRÁS"))
            err, u, pos = col("err", m), col("u", m, k), col("pos", m)
            ok_ref = ref is not None and np.isfinite(ref[-1])
            c["ref"].setText(f"{ref[-1]:.0f}" if ok_ref else "—")
            c["err"].setText(f"{err[-1]:+.0f}" if err is not None and np.isfinite(err[-1]) else "—")
            c["u"].setText(f"{u[-1]:.0f} %" if u is not None and np.isfinite(u[-1]) else "—")
            c["mae"].setText(f"{np.nanmean(np.abs(err)):.1f}" if err is not None and np.isfinite(err).any() else "—")
            c["pos"].setText(f"{pos[-1]:.0f}°" if pos is not None and np.isfinite(pos[-1]) else "—")
            for i in range(N_W):
                w = col(f"w{i}", m)
                self.paneles[m].v_w[i].setText(f"{w[-1]:+.4f}" if w is not None and np.isfinite(w[-1]) else "—")

    def actualizar_metricas(self):
        if self.tabs.currentIndex() != 3 or self.n < 40 or self.formato != "ctrl":
            return
        N = min(int(self.sp_win.value() / self.dt) + 2, 1200)
        a = self.buf[max(0, self.n - N):self.n]
        for m in range(N_MOT):
            g = lambda nom: a[:, self.idx[f"{nom}_{m + 1}"]] if f"{nom}_{m + 1}" in self.idx else None
            ref, raw = g("ref"), g("rpm")
            if ref is None or raw is None:
                continue
            for j, (_, clave) in enumerate(self.SENALES):
                x = g(clave)
                res = metricas(ref, x, raw, self.dt) if x is not None else None
                for c in range(4):
                    txt = "" if res is None else f"{res[c]:.1f}"
                    it = QtWidgets.QTableWidgetItem(txt)
                    it.setTextAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
                    self.tabla.setItem(m * len(self.SENALES) + j, c + 1, it)

    # ----------------------------- Utilidades -----------------------------
    def log(self, texto):
        self.txt_log.appendPlainText(texto)

    def guardar_csv(self):
        if self.n == 0:
            self.log("No hay datos para guardar")
            return
        ruta, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Guardar CSV", "datos_seguidor.csv", "CSV (*.csv)")
        if not ruta:
            return
        with open(ruta, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s"] + self.nombres)
            w.writerows(self.buf[:self.n].tolist())
        self.log(f"Guardado: {ruta} ({self.n} muestras, {len(self.nombres)} columnas)")

    def closeEvent(self, ev):
        if self.ser:
            self.desconectar()
        super().closeEvent(ev)


def main():
    app = pg.mkQApp("Seguidor de línea")
    app.setStyle("Fusion")
    app.setStyleSheet(QSS)
    w = Ventana()
    w.show()
    pg.exec()


if __name__ == "__main__":
    main()