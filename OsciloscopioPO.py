"""
ESP32 DDS Signal Generator + Oscilloscope — Interfaz Unificada
Requiere: pip install PyQt5 pyqtgraph numpy pyserial

NOTA fs: Si muestreas cada 0.005 s  →  fs = 1/0.005 = 200 Hz
"""

import sys, math, threading, time, csv, json, os, subprocess
from datetime import datetime
import numpy as np
from collections import deque

import serial
import serial.tools.list_ports

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QLineEdit, QPushButton, QComboBox, QSlider, QGroupBox,
    QGridLayout, QCheckBox, QTabWidget, QSplitter, QStatusBar,
    QRadioButton, QButtonGroup, QDialog, QDoubleSpinBox, QFrame,
    QProgressBar, QFileDialog, QSpinBox, QMessageBox
)
from PyQt5.QtCore  import Qt, QTimer, pyqtSignal, QObject
from PyQt5.QtGui   import QFont

import pyqtgraph as pg

# ════════════════════════════════════════════════════════
#  CONSTANTES GLOBALES
# ════════════════════════════════════════════════════════
ADC_MAX             = 4095
ADC_VREF            = 3.3
SAMPLE_RATE_DEFAULT = 200      # Hz  (1 / 0.005 s)
BUFFER_LEN          = 4_000
PLOT_INTERVAL       = 60
PREVIEW_INTERVAL    = 300
FFT_INTERVAL        = 200

# Carpeta de resultados: subcarpeta "resultados/" junto al script
def _find_repo_root(start_path: str) -> str:
    """
    Sube por el árbol de directorios desde start_path hasta encontrar
    una carpeta que contenga .git/  Devuelve esa carpeta.
    Si llega a la raíz del sistema sin encontrar .git/, devuelve start_path
    como fallback (git init creará el repo allí).
    """
    current = os.path.abspath(start_path)
    while True:
        if os.path.isdir(os.path.join(current, ".git")):
            return current
        parent = os.path.dirname(current)
        if parent == current:          # raíz del sistema, no hay .git/
            return os.path.abspath(start_path)
        current = parent


RESULTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "resultados")
os.makedirs(RESULTS_DIR, exist_ok=True)

FONT     = "Courier New"
FS       = 13
FS_SM    = 11
FS_LG    = 15
FS_TITLE = 17
FS_MEAS  = 20

WAVE_TYPES = ["SINE", "SQUARE", "TRIANGLE", "SAW"]
WAVE_ICONS = {"SINE": "∿", "SQUARE": "⊓", "TRIANGLE": "⋀", "SAW": "⟋"}
WIN_FUNCS  = ["Hanning", "Hamming", "Blackman", "Rectangular"]

C = {
    "CH1"   : "#39ff14", "CH2"   : "#00cfff",
    "AMBER" : "#ffb300", "PURPLE": "#bf5fff",
    "bg"    : "#080d08", "panel" : "#0f160f",
    "border": "#274027", "grid"  : "#182618",
    "dim"   : "#4a7a4a", "text"  : "#c8ffc8",
    "red"   : "#ff3333", "green" : "#39ff14",
    "teal"  : "#00e5cc",
}

# ════════════════════════════════════════════════════════
#  HELPERS
# ════════════════════════════════════════════════════════
def lbl(text, color=None, size=FS, bold=False):
    w = QLabel(text)
    col = color or C["text"]
    bw  = "bold" if bold else "normal"
    w.setStyleSheet(
        f"color:{col};font-family:'{FONT}';font-size:{size}px;font-weight:{bw};")
    return w

def style_plot(plot, xlabel, ylabel, title_color):
    plot.showGrid(x=True, y=True, alpha=0.22)
    for ax in ("left","bottom"):
        plot.getAxis(ax).setTextPen(C["dim"])
        plot.getAxis(ax).setPen(C["border"])
        plot.getAxis(ax).setTickFont(QFont(FONT, FS_SM))
    plot.setLabel("bottom", xlabel, color=C["dim"])
    plot.setLabel("left",   ylabel, color=C["dim"])
    if hasattr(plot,"titleLabel") and plot.titleLabel:
        plot.titleLabel.setAttr("color", title_color)
    plot.setYRange(0, ADC_VREF)

def base_qss():
    return f"""
    QMainWindow,QDialog,QWidget{{background:{C["bg"]};color:{C["text"]};
        font-family:'{FONT}';font-size:{FS}px;}}
    QGroupBox{{border:1px solid {C["border"]};border-radius:6px;
        margin-top:16px;padding:10px 8px 8px 8px;}}
    QGroupBox::title{{subcontrol-origin:margin;left:10px;
        color:{C["dim"]};font-weight:bold;font-size:{FS}px;}}
    QTabWidget::pane{{border:1px solid {C["border"]};border-radius:4px;}}
    QTabBar::tab{{background:{C["panel"]};color:{C["dim"]};
        border:1px solid {C["border"]};border-bottom:none;
        padding:8px 22px;font-family:'{FONT}';font-weight:bold;font-size:{FS}px;}}
    QTabBar::tab:selected{{background:{C["grid"]};color:{C["CH1"]};
        border-bottom:2px solid {C["CH1"]};}}
    QTabBar::tab:hover{{background:{C["grid"]};color:{C["text"]};}}
    QPushButton{{background:{C["panel"]};border:1px solid {C["border"]};
        border-radius:5px;padding:7px 14px;color:{C["dim"]};
        font-family:'{FONT}';font-weight:bold;font-size:{FS}px;}}
    QPushButton:hover{{background:{C["grid"]};color:{C["text"]};}}
    QPushButton:pressed{{background:#050a05;}}
    QPushButton:disabled{{color:#253525;border-color:#152015;}}
    QPushButton#btn_connect{{background:#0a1f0a;border-color:{C["CH1"]}88;color:{C["CH1"]};}}
    QPushButton#btn_disconnect{{background:#1f0a0a;border-color:{C["red"]}88;color:{C["red"]};}}
    QPushButton#btn_send1{{background:#0a1f0a;border-color:{C["CH1"]}66;color:{C["CH1"]};}}
    QPushButton#btn_send2{{background:#0a1518;border-color:{C["CH2"]}66;color:{C["CH2"]};}}
    QPushButton#btn_send_all{{background:#121f12;border-color:{C["AMBER"]}66;color:{C["AMBER"]};}}
    QPushButton#btn_start{{background:#0a1520;border-color:{C["CH2"]}77;color:{C["CH2"]};}}
    QPushButton#btn_stop{{background:#1f0f0a;border-color:{C["AMBER"]}77;color:{C["AMBER"]};}}
    QPushButton#btn_fft{{background:#160a1f;border-color:{C["PURPLE"]}77;color:{C["PURPLE"]};}}
    QPushButton#btn_fft:hover{{background:#1e1030;color:#d080ff;}}
    QPushButton#btn_pause{{background:#141f14;border-color:{C["AMBER"]}88;color:{C["AMBER"]};}}
    QPushButton#btn_rec_start{{background:#0a1e1b;border-color:{C["teal"]}88;color:{C["teal"]};
        font-size:{FS_LG}px;padding:10px 14px;}}
    QPushButton#btn_rec_start:hover{{background:#0f2924;color:#00ffd5;}}
    QPushButton#btn_rec_stop{{background:#1f0a0a;border-color:{C["red"]}88;color:{C["red"]};
        font-size:{FS_LG}px;padding:10px 14px;}}
    QPushButton#btn_rec_browse{{background:#0c150c;border-color:{C["dim"]}88;color:{C["dim"]};}}
    QPushButton#btn_fft_save{{background:#160a1f;border-color:{C["PURPLE"]}88;color:{C["PURPLE"]};
        font-size:{FS}px;padding:7px 14px;font-weight:bold;}}
    QPushButton#btn_fft_save:hover{{background:#1e1030;color:#d080ff;}}
    QLineEdit,QComboBox,QDoubleSpinBox,QSpinBox{{background:#050a05;
        border:1px solid {C["border"]};border-radius:4px;
        padding:4px 8px;color:{C["text"]};font-family:'{FONT}';font-size:{FS}px;}}
    QComboBox::drop-down{{border:none;width:18px;}}
    QComboBox QAbstractItemView{{background:{C["panel"]};color:{C["text"]};
        selection-background-color:{C["grid"]};font-size:{FS}px;}}
    QSlider::groove:horizontal{{height:4px;background:{C["panel"]};border-radius:2px;}}
    QSlider::handle:horizontal{{width:14px;height:14px;
        background:{C["dim"]};border-radius:7px;margin:-5px 0;}}
    QProgressBar{{background:#050a05;border:1px solid {C["border"]};
        border-radius:4px;color:{C["text"]};font-family:'{FONT}';font-size:{FS_SM}px;
        text-align:center;height:22px;}}
    QProgressBar::chunk{{background:qlineargradient(x1:0,y1:0,x2:1,y2:0,
        stop:0 {C["teal"]}88, stop:1 {C["teal"]});border-radius:3px;}}
    QStatusBar{{background:#040804;color:{C["dim"]};
        font-family:'{FONT}';font-size:{FS_SM}px;}}
    QCheckBox{{color:{C["text"]};font-size:{FS}px;}}
    QCheckBox::indicator{{width:14px;height:14px;border-radius:3px;
        border:1px solid {C["border"]};background:#050a05;}}
    QCheckBox::indicator:checked{{background:{C["dim"]};}}
    """

# ════════════════════════════════════════════════════════
#  GENERACIÓN DE ONDAS (preview)
# ════════════════════════════════════════════════════════
def generate_wave(wave_type, freq, amplitude, offset, n=512):
    freq   = max(freq, 0.1)
    t_span = max(3/freq, 0.001)
    t      = np.linspace(0, t_span, n)
    w      = 2*math.pi*freq
    amp_v  = (amplitude/255.0)*ADC_VREF
    off_v  = (offset/128.0)*(ADC_VREF/2)
    if   wave_type=="SINE":     y = amp_v*np.sin(w*t)
    elif wave_type=="SQUARE":   y = amp_v*np.sign(np.sin(w*t))
    elif wave_type=="TRIANGLE": y = amp_v*(2/math.pi)*np.arcsin(
                                    np.clip(np.sin(w*t),-1,1))
    elif wave_type=="SAW":      y = amp_v*(2*(t*freq-np.floor(t*freq+0.5)))
    else:                        y = np.zeros(n)
    return t*1000, y+off_v

# ════════════════════════════════════════════════════════
#  WORKER SERIAL
# ════════════════════════════════════════════════════════
class Signals(QObject):
    connected    = pyqtSignal()
    disconnected = pyqtSignal(str)
    status_msg   = pyqtSignal(str)

class SerialWorker(threading.Thread):
    def __init__(self, port, baud, buf1, buf2, sig):
        super().__init__(daemon=True)
        self.port,self.baud = port,baud
        self.buf1,self.buf2 = buf1,buf2
        self.sig            = sig
        self._ser           = None
        self._running       = False
        self._lock          = threading.Lock()

    def send(self, msg):
        with self._lock:
            if self._ser and self._ser.is_open:
                try: self._ser.write((msg+"\n").encode()); return True
                except Exception as e: self.sig.status_msg.emit(f"TX error:{e}")
        return False

    def start_streaming(self): self.send("ADC START")
    def stop_streaming(self):  self.send("ADC STOP")

    def stop(self):
        self._running = False
        try:
            if self._ser: self._ser.close()
        except: pass

    def run(self):
        self._running = True
        try:
            self._ser = serial.Serial(self.port, self.baud, timeout=1)
            time.sleep(1.5)
            self.sig.connected.emit()
            self.sig.status_msg.emit(f"Conectado {self.port}@{self.baud}")
        except Exception as e:
            self.sig.disconnected.emit(str(e)); return
        while self._running:
            try: line = self._ser.readline().decode(errors="ignore").strip()
            except Exception as e: self.sig.disconnected.emit(str(e)); break
            if line.startswith("S,"):
                parts = line.split(",")
                if len(parts)>=3:
                    try: self.buf1.append(int(parts[1])); self.buf2.append(int(parts[2]))
                    except: pass
        self.sig.disconnected.emit("Desconectado")

# ════════════════════════════════════════════════════════
#  PANEL DE CANAL
# ════════════════════════════════════════════════════════
class ChannelPanel(QGroupBox):
    def __init__(self, ch_num, color, parent=None):
        super().__init__(f"  Canal {ch_num}", parent)
        self.ch_num = ch_num; self.color = color
        self._build(color)

    def _build(self, c):
        self.setStyleSheet(f"""
            QGroupBox{{border:1px solid {c}44;border-left:3px solid {c};
                border-radius:6px;margin-top:16px;padding:10px 8px 8px 8px;
                font-family:'{FONT}';font-weight:bold;color:{c};font-size:{FS}px;}}
            QGroupBox::title{{subcontrol-origin:margin;left:10px;color:{c};}}
            QLabel{{color:#8aaa8a;font-family:'{FONT}';font-size:{FS_SM}px;}}
            QRadioButton{{color:{c};font-family:'{FONT}';font-size:{FS_LG}px;spacing:2px;}}
            QRadioButton::indicator{{width:0;height:0;}}
            QRadioButton:checked{{color:{c};font-weight:bold;
                background:{c}22;border-radius:4px;padding:2px 4px;}}
            QSlider::groove:horizontal{{height:4px;background:#182618;border-radius:2px;}}
            QSlider::handle:horizontal{{width:14px;height:14px;
                background:{c};border-radius:7px;margin:-5px 0;}}
            QLineEdit{{background:#040904;border:1px solid {c}55;
                border-radius:4px;color:{c};
                font-family:'{FONT}';font-size:{FS_SM}px;padding:3px 6px;}}
            QCheckBox{{color:{c};font-family:'{FONT}';font-size:{FS}px;}}
            QCheckBox::indicator{{width:14px;height:14px;border-radius:3px;
                border:1px solid {c}55;background:#040904;}}
            QCheckBox::indicator:checked{{background:{c};}}
        """)
        g = QGridLayout(self)
        g.setVerticalSpacing(10); g.setHorizontalSpacing(12)

        def rl(t): return QLabel(t)

        self.chk_enable = QCheckBox("ACTIVO")
        self.chk_enable.setChecked(True)
        g.addWidget(self.chk_enable, 0, 0, 1, 2)

        g.addWidget(rl("FORMA:"), 1, 0)
        wr = QHBoxLayout()
        self._wave_btns = QButtonGroup(self)
        for wt in WAVE_TYPES:
            rb = QRadioButton(WAVE_ICONS[wt])
            rb.setToolTip(wt)
            if wt=="SINE": rb.setChecked(True)
            self._wave_btns.addButton(rb)
            rb.setProperty("wave", wt)
            wr.addWidget(rb)
        wr.addStretch()
        g.addLayout(wr, 1, 1)

        for row,(label,attr_inp,attr_sld,mn,mx,default) in enumerate([
            ("FREQ (Hz):", "inp_freq","sld_freq",1,50,10),
            ("AMP (0-255):","inp_amp","sld_amp",0,255,200),
            ("OFFSET:","inp_off","sld_off",0,255,0),
        ], start=2):
            g.addWidget(rl(label), row, 0)
            ro = QHBoxLayout()
            inp = QLineEdit(str(default)); inp.setFixedWidth(60)
            sld = QSlider(Qt.Horizontal)
            sld.setRange(mn,mx); sld.setValue(default)
            sld.valueChanged.connect(lambda v,i=inp: i.setText(str(v)))
            inp.textChanged.connect(lambda t,s=sld,a=mn,b=mx: self._sync_sld(t,s,a,b))
            ro.addWidget(inp); ro.addWidget(sld)
            g.addLayout(ro, row, 1)
            setattr(self, attr_inp, inp)
            setattr(self, attr_sld, sld)

        g.setColumnStretch(1,1)

    def _sync_sld(self, text, sld, mn, mx):
        try:
            v = int(float(text))
            if mn<=v<=mx:
                sld.blockSignals(True); sld.setValue(v); sld.blockSignals(False)
        except: pass

    def get_wave_type(self):
        for b in self._wave_btns.buttons():
            if b.isChecked(): return b.property("wave")
        return "SINE"

    def get_params(self):
        try: freq = float(self.inp_freq.text())
        except: freq = 10
        try: amp = int(self.inp_amp.text())
        except: amp = 200
        try: off = int(self.inp_off.text())
        except: off = 0
        return {"channel":self.ch_num,"wave_type":self.get_wave_type(),
                "frequency":freq,"enable":self.chk_enable.isChecked(),
                "amplitude":max(0,min(255,amp)),"offset":max(0,min(255,off))}

    def build_command(self):
        p = self.get_params()
        return (f"CH{p['channel']} {p['wave_type']} "
                f"{int(p['frequency'])} {int(p['enable'])} "
                f"{p['amplitude']} {p['offset']}")

# ════════════════════════════════════════════════════════
#  VENTANA FFT
# ════════════════════════════════════════════════════════
class FFTWindow(QDialog):
    def __init__(self, data_provider, fs_provider, parent=None):
        super().__init__(parent)
        self.data_provider = data_provider
        self.fs_provider   = fs_provider
        self.setWindowTitle("◈ Analizador FFT — Espectro de Frecuencias")
        self.resize(1200, 760)
        self.setMinimumSize(900, 560)
        self.setStyleSheet(base_qss())

        self._fft_size    = 512
        self._win_func    = "Hanning"
        self._paused      = False
        self._last_freqs1 = None
        self._last_mag1   = None
        self._last_freqs2 = None
        self._last_mag2   = None

        self._build_ui()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._update_fft)
        self.timer.start(FFT_INTERVAL)

    def _build_ui(self):
        root = QHBoxLayout(self)
        root.setContentsMargins(10,10,10,10); root.setSpacing(10)

        left = QWidget(); left.setFixedWidth(500)
        lv = QVBoxLayout(left); lv.setContentsMargins(0,0,0,0); lv.setSpacing(8)
        title = QLabel("◈ ANALIZADOR FFT")
        title.setStyleSheet(f"color:{C['PURPLE']};font-family:'{FONT}';"
            f"font-size:{FS_TITLE}px;font-weight:bold;background:#050a05;"
            f"padding:8px 12px;border-bottom:1px solid {C['border']};border-radius:4px;")
        lv.addWidget(title)

        grid_w = QWidget()
        grid = QGridLayout(grid_w)
        grid.setContentsMargins(0,0,0,0); grid.setSpacing(8)
        grid.setColumnStretch(0, 1); grid.setColumnStretch(1, 1)

        grp_fs = QGroupBox("Frecuencia de muestreo")
        gfs = QVBoxLayout(grp_fs); gfs.setSpacing(4)
        self.lbl_fs = QLabel("—")
        self.lbl_fs.setStyleSheet(
            f"color:{C['AMBER']};font-size:{FS_LG}px;font-weight:bold;font-family:'{FONT}';")
        gfs.addWidget(self.lbl_fs)
        note = QLabel("(edita fs en tab OSCILOSCOPIO)")
        note.setStyleSheet(f"color:{C['dim']};font-size:{FS_SM}px;font-family:'{FONT}';")
        gfs.addWidget(note)
        grid.addWidget(grp_fs, 0, 0)

        grp_n = QGroupBox("Ventana FFT  (N puntos)")
        gn = QVBoxLayout(grp_n); gn.setSpacing(4)
        gn.addWidget(lbl("N  →  duración / resolución Δf:", C["dim"], FS_SM))
        self.cmb_n = QComboBox()
        for s in [64,128,256,512,1024,2048]:
            self.cmb_n.addItem(str(s), s)
        self.cmb_n.setCurrentIndex(3)
        self.cmb_n.currentIndexChanged.connect(self._on_n_changed)
        gn.addWidget(self.cmb_n)
        self.lbl_n_info = QLabel("")
        self.lbl_n_info.setStyleSheet(
            f"color:{C['AMBER']};font-size:{FS_SM}px;font-family:'{FONT}';")
        gn.addWidget(self.lbl_n_info)
        grid.addWidget(grp_n, 1, 0)

        grp_w = QGroupBox("Función de ventana espectral")
        gw = QVBoxLayout(grp_w); gw.setSpacing(4)
        self.cmb_win = QComboBox()
        self.cmb_win.addItems(WIN_FUNCS)
        self.cmb_win.currentTextChanged.connect(lambda t: setattr(self,"_win_func",t))
        gw.addWidget(self.cmb_win)
        hint = QLabel("Hanning  — uso general\nHamming  — menos fuga\n"
                      "Blackman — alta selectividad\nRect.    — sin ventana")
        hint.setStyleSheet(
            f"color:{C['dim']};font-size:{FS_SM}px;font-family:'{FONT}';line-height:1.5;")
        gw.addWidget(hint)
        grid.addWidget(grp_w, 2, 0)

        grp_ch = QGroupBox("Canales visibles")
        gc = QVBoxLayout(grp_ch); gc.setSpacing(4)
        self.chk_c1 = QCheckBox("CH1 — GPIO 34"); self.chk_c1.setChecked(True)
        self.chk_c1.setStyleSheet(f"color:{C['CH1']};font-size:{FS}px;")
        self.chk_c2 = QCheckBox("CH2 — GPIO 35"); self.chk_c2.setChecked(True)
        self.chk_c2.setStyleSheet(f"color:{C['CH2']};font-size:{FS}px;")
        gc.addWidget(self.chk_c1); gc.addWidget(self.chk_c2)
        grid.addWidget(grp_ch, 3, 0)

        grp_f = QGroupBox("Rango de frecuencias")
        gf = QGridLayout(grp_f); gf.setSpacing(6)
        gf.addWidget(lbl("F min (Hz):", C["dim"], FS_SM), 0, 0)
        self.inp_fmin = QDoubleSpinBox()
        self.inp_fmin.setRange(0,9999); self.inp_fmin.setValue(0)
        self.inp_fmin.setDecimals(2); self.inp_fmin.setSingleStep(0.5)
        gf.addWidget(self.inp_fmin, 0, 1)
        gf.addWidget(lbl("F max (Hz):", C["dim"], FS_SM), 1, 0)
        self.inp_fmax = QDoubleSpinBox()
        self.inp_fmax.setRange(1,99999); self.inp_fmax.setValue(50)
        self.inp_fmax.setDecimals(2); self.inp_fmax.setSingleStep(1)
        self.inp_fmax.valueChanged.connect(self._on_fmax_changed)
        gf.addWidget(self.inp_fmax, 1, 1)
        gf.addWidget(lbl("F max rápido:", C["dim"], FS_SM), 2, 0, 1, 2)
        self.sld_fmax = QSlider(Qt.Horizontal)
        self.sld_fmax.setRange(1, 500); self.sld_fmax.setValue(50)
        self.sld_fmax.valueChanged.connect(self._on_fmax_slider)
        gf.addWidget(self.sld_fmax, 3, 0, 1, 2)
        self.lbl_nyq = lbl("Nyquist: —", C["AMBER"], FS_SM)
        gf.addWidget(self.lbl_nyq, 4, 0, 1, 2)
        grid.addWidget(grp_f, 0, 1, 2, 1)

        grp_y = QGroupBox("Escala Y")
        gy = QVBoxLayout(grp_y)
        self.cmb_yscale = QComboBox()
        self.cmb_yscale.addItems(["Lineal (V)", "Logarítmica (dB)"])
        gy.addWidget(self.cmb_yscale)
        grid.addWidget(grp_y, 2, 1)

        grp_m = QGroupBox("Pico dominante")
        gm = QGridLayout(grp_m); gm.setSpacing(6)
        for row,(label,color,fa,aa) in enumerate([
            ("CH1:", C["CH1"], "lbl_peak1", "lbl_amp1"),
            ("CH2:", C["CH2"], "lbl_peak2", "lbl_amp2"),
        ]):
            gm.addWidget(lbl(label, C["dim"], FS_SM), row*2, 0)
            fl = QLabel("—"); fl.setStyleSheet(
                f"color:{color};font-size:{FS_MEAS}px;font-weight:bold;font-family:'{FONT}';")
            al = QLabel("—"); al.setStyleSheet(
                f"color:{color};font-size:{FS}px;font-family:'{FONT}';")
            gm.addWidget(fl, row*2, 1); gm.addWidget(al, row*2+1, 0, 1, 2)
            setattr(self, fa, fl); setattr(self, aa, al)
        grid.addWidget(grp_m, 3, 1)

        lv.addWidget(grid_w)

        # ── Controles inferiores: Pausar + Guardar ────────
        btn_row = QHBoxLayout(); btn_row.setSpacing(10)

        self.btn_pause = QPushButton("⏸  PAUSAR ESPECTRO")
        self.btn_pause.setObjectName("btn_pause")
        self.btn_pause.clicked.connect(self._toggle_pause)
        btn_row.addWidget(self.btn_pause, stretch=1)

        self.btn_fft_save = QPushButton("💾  GUARDAR DATOS FFT")
        self.btn_fft_save.setObjectName("btn_fft_save")
        self.btn_fft_save.clicked.connect(self._save_fft_data)
        btn_row.addWidget(self.btn_fft_save, stretch=1)
        lv.addLayout(btn_row)

        # Selector de formato para guardar FFT
        fmt_row = QHBoxLayout()
        fmt_row.addWidget(lbl("Formato:", C["dim"], FS_SM))
        self.cmb_fft_fmt = QComboBox()
        self.cmb_fft_fmt.addItems(["CSV (.csv)", "JSON (.json)"])
        self.cmb_fft_fmt.setFixedWidth(140)
        fmt_row.addWidget(self.cmb_fft_fmt)
        short_path = "…/resultados/" if len(RESULTS_DIR) > 40 else RESULTS_DIR + "/"
        self.lbl_fft_save_info = QLabel(f"→  {short_path}")
        self.lbl_fft_save_info.setStyleSheet(
            f"color:{C['dim']};font-size:{FS_SM}px;font-family:'{FONT}';")
        fmt_row.addWidget(self.lbl_fft_save_info)
        fmt_row.addStretch()
        lv.addLayout(fmt_row)

        lv.addStretch()
        root.addWidget(left)

        pw = pg.GraphicsLayoutWidget(); pw.setBackground(C["bg"])

        self.fft_plot1 = pw.addPlot(row=0,col=0, title="Espectro FFT — CH1 (GPIO 34)")
        style_plot(self.fft_plot1,"Frecuencia (Hz)","Amplitud (V)",C["CH1"])
        self.fft_curve1 = self.fft_plot1.plot(
            pen=pg.mkPen(C["CH1"],width=1.5),
            fillLevel=0, brush=pg.mkBrush(C["CH1"]+"1a"))
        self.peak1 = pg.InfiniteLine(angle=90,movable=False,
            pen=pg.mkPen(C["CH1"],width=1,style=Qt.DashLine))
        self.fft_plot1.addItem(self.peak1)

        self.fft_plot2 = pw.addPlot(row=1,col=0, title="Espectro FFT — CH2 (GPIO 35)")
        style_plot(self.fft_plot2,"Frecuencia (Hz)","Amplitud (V)",C["CH2"])
        self.fft_curve2 = self.fft_plot2.plot(
            pen=pg.mkPen(C["CH2"],width=1.5),
            fillLevel=0, brush=pg.mkBrush(C["CH2"]+"1a"))
        self.peak2 = pg.InfiniteLine(angle=90,movable=False,
            pen=pg.mkPen(C["CH2"],width=1,style=Qt.DashLine))
        self.fft_plot2.addItem(self.peak2)

        self.fft_plot2.setXLink(self.fft_plot1)
        root.addWidget(pw, stretch=1)
        self._refresh_n_info()

    # ── FFT compute ───────────────────────────────────────
    def _compute_fft(self, data, fs):
        n = self._fft_size
        seg = data[-n:].copy() if len(data)>=n else np.concatenate(
            [np.zeros(n-len(data)), data])
        seg = (seg - seg.mean()) / ADC_MAX * ADC_VREF

        wf = self._win_func
        if   wf=="Hanning":  win=np.hanning(n)
        elif wf=="Hamming":  win=np.hamming(n)
        elif wf=="Blackman": win=np.blackman(n)
        else:                win=np.ones(n)

        seg_w = seg * win
        fft_v = np.fft.rfft(seg_w)
        freqs = np.fft.rfftfreq(n, d=1.0/fs)
        mag   = (2.0/n)*np.abs(fft_v)
        if wf!="Rectangular":
            mag /= (win.sum()/n)

        if self.cmb_yscale.currentIndex()==1:
            mag = 20*np.log10(np.maximum(mag, 1e-9))

        fmin = self.inp_fmin.value()
        fmax = self.inp_fmax.value()
        mask = (freqs>=fmin)&(freqs<=fmax)
        return freqs[mask], mag[mask]

    def _update_fft(self):
        if self._paused: return
        fs = self.fs_provider()
        nyq = fs/2

        self.lbl_fs.setText(f"fs = {fs:.3f} Hz  |  T = {1/fs*1000:.3f} ms")
        self.lbl_nyq.setText(f"Nyquist: {nyq:.3f} Hz")
        self._refresh_n_info(fs)

        self.inp_fmax.setMaximum(nyq)
        self.sld_fmax.setMaximum(int(nyq))
        if self.inp_fmax.value() > nyq:
            self.inp_fmax.setValue(nyq)

        d1, d2 = self.data_provider()
        fmin = self.inp_fmin.value()
        fmax = self.inp_fmax.value()
        ylabel = "Amplitud (dB)" if self.cmb_yscale.currentIndex()==1 else "Amplitud (V)"

        for vis,data,curve,peak_line,lf,la,plot,sf,sm in [
            (self.chk_c1.isChecked(),d1,self.fft_curve1,self.peak1,
             self.lbl_peak1,self.lbl_amp1,self.fft_plot1,"_last_freqs1","_last_mag1"),
            (self.chk_c2.isChecked(),d2,self.fft_curve2,self.peak2,
             self.lbl_peak2,self.lbl_amp2,self.fft_plot2,"_last_freqs2","_last_mag2"),
        ]:
            plot.setVisible(vis)
            if not vis or not data.any(): continue
            freqs,mag = self._compute_fft(data, fs)
            setattr(self, sf, freqs.copy())
            setattr(self, sm, mag.copy())
            curve.setData(freqs, mag)
            plot.setLabel("left", ylabel, color=C["dim"])
            plot.setXRange(fmin, fmax, padding=0)
            if len(mag)>0:
                idx = np.argmax(mag)
                pf,pm = freqs[idx],mag[idx]
                peak_line.setValue(pf)
                unit = "dB" if self.cmb_yscale.currentIndex()==1 else "V"
                lf.setText(f"{pf:.3f} Hz")
                la.setText(f"{pm:.5f} {unit}")

    # ── Guardar datos FFT ─────────────────────────────────
    def _save_fft_data(self):
        """Guarda el último espectro FFT en resultados/ (CSV o JSON)."""
        if self._last_freqs1 is None and self._last_freqs2 is None:
            QMessageBox.warning(self, "Sin datos",
                "No hay espectro disponible.\nInicia el streaming ADC primero.")
            return

        os.makedirs(RESULTS_DIR, exist_ok=True)
        ts   = datetime.now().strftime("%Y%m%d_%H%M%S")
        fmt  = "csv" if self.cmb_fft_fmt.currentIndex()==0 else "json"
        fs   = self.fs_provider()
        unit = "dB" if self.cmb_yscale.currentIndex()==1 else "V"

        try:
            if fmt == "csv":
                path = os.path.join(RESULTS_DIR, f"fft_{ts}.csv")
                f1   = self._last_freqs1 if self._last_freqs1 is not None else np.array([])
                m1   = self._last_mag1   if self._last_mag1   is not None else np.array([])
                f2   = self._last_freqs2 if self._last_freqs2 is not None else np.array([])
                m2   = self._last_mag2   if self._last_mag2   is not None else np.array([])
                length    = max(len(f1), len(f2))
                freqs_ref = f1 if len(f1) >= len(f2) else f2
                with open(path, "w", newline="", encoding="utf-8") as fh:
                    w = csv.writer(fh)
                    w.writerow(["# ESP32 FFT Data"])
                    w.writerow([f"# Saved: {datetime.now().isoformat(timespec='seconds')}"])
                    w.writerow([f"# fs={fs} Hz  N={self._fft_size}  "
                                f"window={self._win_func}  y_unit={unit}"])
                    w.writerow(["freq_Hz", f"CH1_amp_{unit}", f"CH2_amp_{unit}"])
                    for i in range(length):
                        fq = f"{freqs_ref[i]:.5f}" if i < len(freqs_ref) else ""
                        a1 = f"{m1[i]:.7f}" if i < len(m1) else ""
                        a2 = f"{m2[i]:.7f}" if i < len(m2) else ""
                        w.writerow([fq, a1, a2])

            else:  # JSON
                path = os.path.join(RESULTS_DIR, f"fft_{ts}.json")
                payload = {
                    "meta": {
                        "saved":   datetime.now().isoformat(timespec="seconds"),
                        "fs_hz":   fs,
                        "N":       self._fft_size,
                        "window":  self._win_func,
                        "y_unit":  unit,
                        "fmin_hz": self.inp_fmin.value(),
                        "fmax_hz": self.inp_fmax.value(),
                    },
                    "CH1": {
                        "freq_Hz": [round(float(v),5) for v in (self._last_freqs1 if self._last_freqs1 is not None else [])],
                        "amp":     [round(float(v),7) for v in (self._last_mag1   if self._last_mag1   is not None else [])],
                    },
                    "CH2": {
                        "freq_Hz": [round(float(v),5) for v in (self._last_freqs2 if self._last_freqs2 is not None else [])],
                        "amp":     [round(float(v),7) for v in (self._last_mag2   if self._last_mag2   is not None else [])],
                    },
                }
                with open(path, "w", encoding="utf-8") as fh:
                    json.dump(payload, fh, indent=2)

            fname = os.path.basename(path)
            self.lbl_fft_save_info.setText(f"✔  {fname}")
            self.lbl_fft_save_info.setStyleSheet(
                f"color:{C['CH1']};font-size:{FS_SM}px;font-family:'{FONT}';font-weight:bold;")
            QMessageBox.information(self, "FFT guardado",
                f"Espectro guardado en:\n{path}")
            # Push automático silencioso
            self._trigger_git_push(path)

        except Exception as e:
            QMessageBox.critical(self, "Error al guardar", str(e))

    def _trigger_git_push(self, saved_path):
        """Delega el push automático a la ventana principal."""
        parent = self.parent()
        if parent and hasattr(parent, "_git_push"):
            parent._git_push(silent=True)

    def _refresh_n_info(self, fs=None):
        if fs is None: fs = self.fs_provider()
        n  = self._fft_size
        df = fs/n
        dur = n/fs*1000
        self.lbl_n_info.setText(f"N={n}  |  {dur:.1f} ms  |  Δf={df:.4f} Hz")

    def _on_n_changed(self, _):
        self._fft_size = self.cmb_n.currentData()
        self._refresh_n_info()

    def _on_fmax_changed(self, val):
        self.sld_fmax.blockSignals(True)
        self.sld_fmax.setValue(int(val))
        self.sld_fmax.blockSignals(False)

    def _on_fmax_slider(self, val):
        self.inp_fmax.blockSignals(True)
        self.inp_fmax.setValue(float(val))
        self.inp_fmax.blockSignals(False)

    def _toggle_pause(self):
        self._paused = not self._paused
        self.btn_pause.setText(
            "▶  REANUDAR ESPECTRO" if self._paused else "⏸  PAUSAR ESPECTRO")

    def closeEvent(self, event):
        self.timer.stop(); event.accept()


# ════════════════════════════════════════════════════════
#  GRABADOR DE DATOS
# ════════════════════════════════════════════════════════
class DataRecorder:
    """Graba muestras de CH1/CH2 durante un intervalo y las guarda en CSV o JSON."""

    def __init__(self, status_cb):
        self.status_cb   = status_cb
        self._recording  = False
        self._rec_buf1   = []
        self._rec_buf2   = []
        self._start_time = None
        self._duration   = 5.0
        self._fs         = SAMPLE_RATE_DEFAULT
        self._filepath   = ""
        self._fmt        = "csv"
        self._timer      = None
        self.on_finished = None

    def configure(self, duration, filepath, fmt, fs):
        self._duration = duration
        self._filepath = filepath
        self._fmt      = fmt
        self._fs       = fs

    def is_recording(self):
        return self._recording

    def start(self):
        if self._recording: return
        if not self._filepath:
            self.status_cb("⚠ Define un nombre de archivo antes de grabar"); return
        self._rec_buf1.clear(); self._rec_buf2.clear()
        self._recording  = True
        self._start_time = time.time()
        self._timer = threading.Thread(target=self._wait_and_stop, daemon=True)
        self._timer.start()
        self.status_cb(f"⏺ Grabando  {self._duration:.1f} s → {os.path.basename(self._filepath)}")

    def _wait_and_stop(self):
        time.sleep(self._duration)
        self.stop()

    def feed(self, raw1, raw2):
        if not self._recording: return
        v1 = raw1 / ADC_MAX * ADC_VREF
        v2 = raw2 / ADC_MAX * ADC_VREF
        self._rec_buf1.append(v1)
        self._rec_buf2.append(v2)

    def stop(self):
        if not self._recording: return
        self._recording = False
        n = len(self._rec_buf1)
        if n == 0:
            self.status_cb("⚠ Sin datos — no se guardó nada"); return
        try:
            self._save(n)
            self.status_cb(f"✔ Guardado  {n} muestras → {os.path.basename(self._filepath)}")
        except Exception as e:
            self.status_cb(f"✘ Error al guardar: {e}")
        if self.on_finished:
            self.on_finished(n)

    def _save(self, n):
        dt = datetime.now().isoformat(timespec="seconds")
        t_arr = np.linspace(0, n/self._fs, n, endpoint=False)

        if self._fmt == "csv":
            path = self._filepath if self._filepath.lower().endswith(".csv") else self._filepath+".csv"
            with open(path, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(["# ESP32 Oscilloscope Data"])
                writer.writerow([f"# Recorded: {dt}"])
                writer.writerow([f"# fs={self._fs} Hz  duration={n/self._fs:.4f} s  samples={n}"])
                writer.writerow(["time_s","CH1_V","CH2_V"])
                for i in range(n):
                    ch2 = self._rec_buf2[i] if i < len(self._rec_buf2) else 0.0
                    writer.writerow([f"{t_arr[i]:.6f}",
                                     f"{self._rec_buf1[i]:.5f}",
                                     f"{ch2:.5f}"])
        else:
            path = self._filepath if self._filepath.lower().endswith(".json") else self._filepath+".json"
            payload = {
                "meta": {"recorded": dt, "fs_hz": self._fs,
                          "duration_s": n/self._fs, "samples": n},
                "time_s":  [round(float(v),6) for v in t_arr],
                "CH1_V":   [round(float(v),5) for v in self._rec_buf1],
                "CH2_V":   [round(float(v),5) for v in self._rec_buf2[:n]],
            }
            with open(path, "w", encoding="utf-8") as f:
                json.dump(payload, f, indent=2)

    def elapsed(self):
        if not self._recording or self._start_time is None: return 0.0
        return min(time.time()-self._start_time, self._duration)

    def progress(self):
        if self._duration <= 0: return 0
        return min(100, int(self.elapsed()/self._duration*100))


# ════════════════════════════════════════════════════════
#  VENTANA PRINCIPAL
# ════════════════════════════════════════════════════════
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("◈ ESP32 — DDS Generator + Oscilloscope")
        self.resize(1420, 880)
        self.setMinimumSize(1060, 700)

        self.worker  = None
        self.signals = Signals()
        self.signals.connected.connect(self._on_connected)
        self.signals.disconnected.connect(self._on_disconnected)
        self.signals.status_msg.connect(self._set_status)

        self._fs        = float(SAMPLE_RATE_DEFAULT)
        self.buf1       = deque(maxlen=BUFFER_LEN*4)
        self.buf2       = deque(maxlen=BUFFER_LEN*4)
        self.data1      = np.zeros(BUFFER_LEN)
        self.data2      = np.zeros(BUFFER_LEN)
        self._n_samples = BUFFER_LEN
        self._ymode     = 0
        self._fft_win   = None

        self.recorder   = DataRecorder(self._set_status)
        self.recorder.on_finished = self._on_rec_finished

        pg.setConfigOption("background", C["bg"])
        pg.setConfigOption("foreground", C["dim"])
        self.setStyleSheet(base_qss())
        self._build_ui()

        self.plot_timer = QTimer()
        self.plot_timer.timeout.connect(self._update_scope)
        self.plot_timer.start(PLOT_INTERVAL)
        self.preview_timer = QTimer()
        self.preview_timer.timeout.connect(self._update_preview)
        self.preview_timer.start(PREVIEW_INTERVAL)

        self.rec_timer = QTimer()
        self.rec_timer.timeout.connect(self._update_rec_progress)
        self.rec_timer.start(100)

        self._refresh_ports()
        self._update_preview()

    def _fft_data(self): return self.data1.copy(), self.data2.copy()
    def _fft_fs(self):   return self._fs

    def _open_fft(self):
        if self._fft_win is None or not self._fft_win.isVisible():
            self._fft_win = FFTWindow(self._fft_data, self._fft_fs, parent=self)
            self._fft_win.show()
        else:
            self._fft_win.raise_(); self._fft_win.activateWindow()

    # ── UI ─────────────────────────────────────────────────────
    def _build_ui(self):
        central = QWidget(); self.setCentralWidget(central)
        root = QHBoxLayout(central)
        root.setContentsMargins(8,8,8,8); root.setSpacing(8)

        left = QWidget(); left.setFixedWidth(500)
        lv = QVBoxLayout(left); lv.setContentsMargins(0,0,0,0); lv.setSpacing(8)
        self._build_connection_panel(lv)
        self.tabs = QTabWidget(); lv.addWidget(self.tabs)

        gen_tab = QWidget()
        gv = QVBoxLayout(gen_tab); gv.setContentsMargins(4,6,4,4); gv.setSpacing(8)
        self._build_generator_tab(gv)
        self.tabs.addTab(gen_tab, "⊙ GENERADOR")

        osc_tab = QWidget()
        ov = QVBoxLayout(osc_tab); ov.setContentsMargins(4,6,4,4); ov.setSpacing(8)
        self._build_oscilloscope_tab(ov)
        self.tabs.addTab(osc_tab, "≋ OSCILOSCOPIO")

        rec_tab = QWidget()
        rv = QVBoxLayout(rec_tab); rv.setContentsMargins(4,6,4,4); rv.setSpacing(8)
        self._build_recorder_tab(rv)
        self.tabs.addTab(rec_tab, "⏺ GRABADOR")

        root.addWidget(left)

        right = QWidget()
        rv2 = QVBoxLayout(right); rv2.setContentsMargins(0,0,0,0); rv2.setSpacing(6)

        hdr = QLabel("◈ ESP32  DDS SIGNAL GENERATOR + OSCILLOSCOPE")
        hdr.setStyleSheet(f"color:{C['CH1']};font-family:'{FONT}';"
            f"font-size:{FS_TITLE}px;font-weight:bold;background:#040804;"
            f"padding:8px 14px;border-bottom:1px solid {C['border']};")
        rv2.addWidget(hdr)

        splitter = QSplitter(Qt.Vertical)

        pw = pg.GraphicsLayoutWidget(); pw.setBackground(C["bg"])
        self.preview_plot = pw.addPlot(title="Preview — Señales Generadas")
        style_plot(self.preview_plot,"Tiempo (ms)","Voltaje (V)",C["dim"])
        self.preview_plot.setYRange(-3.5,5.0)
        self.preview_curve1 = self.preview_plot.plot(
            pen=pg.mkPen(C["CH1"],width=1.8),name="CH1")
        self.preview_curve2 = self.preview_plot.plot(
            pen=pg.mkPen(C["CH2"],width=1.8),name="CH2")
        self.preview_plot.addLegend(offset=(10,10))
        splitter.addWidget(pw)

        sw = pg.GraphicsLayoutWidget(); sw.setBackground(C["bg"])
        self.scope_plot1 = sw.addPlot(row=0,col=0,title="Osciloscopio — CH1 (GPIO 34)")
        style_plot(self.scope_plot1,"Tiempo (ms)","Voltaje (V)",C["CH1"])
        self.scope_curve1 = self.scope_plot1.plot(pen=pg.mkPen(C["CH1"],width=1.6))
        self.scope_plot2 = sw.addPlot(row=1,col=0,title="Osciloscopio — CH2 (GPIO 35)")
        style_plot(self.scope_plot2,"Tiempo (ms)","Voltaje (V)",C["CH2"])
        self.scope_curve2 = self.scope_plot2.plot(pen=pg.mkPen(C["CH2"],width=1.6))
        self.scope_plot2.setXLink(self.scope_plot1)
        splitter.addWidget(sw)
        splitter.setSizes([300,470])
        rv2.addWidget(splitter)
        root.addWidget(right, stretch=1)

        self.status_bar = QStatusBar(); self.setStatusBar(self.status_bar)
        self._set_status(f"Listo — carpeta datos: {RESULTS_DIR}")

    # ── Panel de conexión + Git Push ──────────────────────────
    def _build_connection_panel(self, pl):
        grp = QGroupBox("Conexión Serial")
        g = QGridLayout(grp); g.setSpacing(8)
        g.addWidget(lbl("Puerto:",C["dim"],FS),0,0)
        self.cmb_ports = QComboBox()
        rb = QPushButton("↺"); rb.setFixedWidth(32)
        rb.setToolTip("Actualizar puertos"); rb.clicked.connect(self._refresh_ports)
        pr = QHBoxLayout(); pr.addWidget(self.cmb_ports); pr.addWidget(rb)
        g.addLayout(pr,0,1)
        g.addWidget(lbl("Baudrate:",C["dim"],FS),1,0)
        self.inp_baud = QLineEdit("115200"); g.addWidget(self.inp_baud,1,1)
        self.lbl_conn = QLabel("⬤ DESCONECTADO")
        self.lbl_conn.setStyleSheet(
            f"color:{C['red']};font-weight:bold;font-size:{FS}px;font-family:'{FONT}';")
        g.addWidget(self.lbl_conn,2,0,1,2,Qt.AlignCenter)
        br = QHBoxLayout()
        self.btn_connect = QPushButton("CONECTAR")
        self.btn_connect.setObjectName("btn_connect")
        self.btn_connect.clicked.connect(self._connect)
        self.btn_disconnect = QPushButton("DESCONECTAR")
        self.btn_disconnect.setObjectName("btn_disconnect")
        self.btn_disconnect.clicked.connect(self._disconnect)
        self.btn_disconnect.setEnabled(False)
        br.addWidget(self.btn_connect); br.addWidget(self.btn_disconnect)
        g.addLayout(br,3,0,1,2)

        pl.addWidget(grp)

    def _build_generator_tab(self, layout):
        self.ch_panels = []
        for i,color in enumerate([C["CH1"],C["CH2"]],start=1):
            p = ChannelPanel(i,color); layout.addWidget(p); self.ch_panels.append(p)

        sg = QGroupBox("Enviar al ESP32"); sv = QVBoxLayout(sg)
        self.btn_send_all = QPushButton("▶  ENVIAR AMBOS CANALES")
        self.btn_send_all.setObjectName("btn_send_all")
        self.btn_send_all.clicked.connect(self._send_all); self.btn_send_all.setEnabled(False)
        sv.addWidget(self.btn_send_all)
        br = QHBoxLayout()
        self.btn_send1 = QPushButton("▶ CH1"); self.btn_send1.setObjectName("btn_send1")
        self.btn_send1.clicked.connect(lambda:self._send_ch(0)); self.btn_send1.setEnabled(False)
        self.btn_send2 = QPushButton("▶ CH2"); self.btn_send2.setObjectName("btn_send2")
        self.btn_send2.clicked.connect(lambda:self._send_ch(1)); self.btn_send2.setEnabled(False)
        br.addWidget(self.btn_send1); br.addWidget(self.btn_send2); sv.addLayout(br)
        rr = QHBoxLayout()
        self.inp_raw = QLineEdit(); self.inp_raw.setPlaceholderText("Comando RAW")
        self.inp_raw.returnPressed.connect(self._send_raw)
        self.btn_raw = QPushButton("TX"); self.btn_raw.setFixedWidth(40)
        self.btn_raw.clicked.connect(self._send_raw); self.btn_raw.setEnabled(False)
        rr.addWidget(self.inp_raw); rr.addWidget(self.btn_raw); sv.addLayout(rr)
        layout.addWidget(sg); layout.addStretch()

    def _build_oscilloscope_tab(self, layout):
        grid_w = QWidget()
        grid = QGridLayout(grid_w)
        grid.setContentsMargins(0,0,0,0); grid.setSpacing(8)
        grid.setColumnStretch(0, 1); grid.setColumnStretch(1, 1)

        grp_fs = QGroupBox("Frecuencia de muestreo  (fs)")
        gfs = QGridLayout(grp_fs); gfs.setSpacing(6)
        gfs.addWidget(lbl("Periodo T (s):", C["dim"], FS), 0, 0)
        self.inp_period = QDoubleSpinBox()
        self.inp_period.setDecimals(6); self.inp_period.setRange(0.000001, 100)
        self.inp_period.setSingleStep(0.001); self.inp_period.setValue(1.0/SAMPLE_RATE_DEFAULT)
        self.inp_period.valueChanged.connect(self._on_period_changed)
        gfs.addWidget(self.inp_period, 0, 1)
        gfs.addWidget(lbl("fs (Hz):", C["dim"], FS), 1, 0)
        self.inp_fs_spin = QDoubleSpinBox()
        self.inp_fs_spin.setDecimals(4); self.inp_fs_spin.setRange(0.0001, 1_000_000)
        self.inp_fs_spin.setSingleStep(1); self.inp_fs_spin.setValue(SAMPLE_RATE_DEFAULT)
        self.inp_fs_spin.valueChanged.connect(self._on_fs_changed)
        gfs.addWidget(self.inp_fs_spin, 1, 1)
        self.lbl_nyq_main = QLabel(f"Nyquist: {self._fs/2:.3f} Hz")
        self.lbl_nyq_main.setStyleSheet(
            f"color:{C['AMBER']};font-size:{FS_LG}px;font-weight:bold;font-family:'{FONT}';")
        gfs.addWidget(self.lbl_nyq_main, 2, 0, 1, 2)
        grid.addWidget(grp_fs, 0, 0)

        grp_s = QGroupBox("Streaming ADC")
        gs = QHBoxLayout(grp_s)
        self.btn_start = QPushButton("▶ START"); self.btn_start.setObjectName("btn_start")
        self.btn_start.clicked.connect(self._start_adc); self.btn_start.setEnabled(False)
        self.btn_stop = QPushButton("■ STOP"); self.btn_stop.setObjectName("btn_stop")
        self.btn_stop.clicked.connect(self._stop_adc); self.btn_stop.setEnabled(False)
        gs.addWidget(self.btn_start); gs.addWidget(self.btn_stop)
        grid.addWidget(grp_s, 1, 0)

        grp_ch = QGroupBox("Canales visibles")
        gc = QVBoxLayout(grp_ch); gc.setSpacing(4)
        self.chk_ch1 = QCheckBox("CH1  (GPIO 34)"); self.chk_ch1.setChecked(True)
        self.chk_ch1.setStyleSheet(f"color:{C['CH1']};font-size:{FS}px;")
        self.chk_ch2 = QCheckBox("CH2  (GPIO 35)"); self.chk_ch2.setChecked(True)
        self.chk_ch2.setStyleSheet(f"color:{C['CH2']};font-size:{FS}px;")
        gc.addWidget(self.chk_ch1); gc.addWidget(self.chk_ch2)
        grid.addWidget(grp_ch, 2, 0)

        grp_m = QGroupBox("Mediciones en vivo")
        gm = QGridLayout(grp_m); gm.setSpacing(6)
        gm.addWidget(lbl("CH1:", C["dim"], FS_SM), 0, 0)
        self.lbl_v1 = QLabel("—"); self.lbl_v1.setStyleSheet(
            f"color:{C['CH1']};font-size:{FS_MEAS}px;font-weight:bold;font-family:'{FONT}';")
        gm.addWidget(self.lbl_v1, 0, 1)
        gm.addWidget(lbl("CH2:", C["dim"], FS_SM), 1, 0)
        self.lbl_v2 = QLabel("—"); self.lbl_v2.setStyleSheet(
            f"color:{C['CH2']};font-size:{FS_MEAS}px;font-weight:bold;font-family:'{FONT}';")
        gm.addWidget(self.lbl_v2, 1, 1)
        gm.addWidget(lbl("Frec. CH1:", C["dim"], FS_SM), 2, 0)
        self.lbl_freq = QLabel("—"); self.lbl_freq.setStyleSheet(
            f"color:{C['AMBER']};font-size:{FS_LG}px;font-family:'{FONT}';")
        gm.addWidget(self.lbl_freq, 2, 1)
        grid.addWidget(grp_m, 3, 0)

        grp_t = QGroupBox("Ventana de tiempo visible")
        gt = QVBoxLayout(grp_t)
        self.sld_time = QSlider(Qt.Horizontal)
        self.sld_time.setRange(50, BUFFER_LEN); self.sld_time.setValue(BUFFER_LEN)
        self.sld_time.valueChanged.connect(self._on_time_changed)
        self.lbl_time = QLabel(f"{BUFFER_LEN/self._fs*1000:.1f} ms")
        self.lbl_time.setAlignment(Qt.AlignCenter)
        self.lbl_time.setStyleSheet(
            f"color:{C['AMBER']};font-size:{FS_LG}px;font-family:'{FONT}';")
        gt.addWidget(self.sld_time); gt.addWidget(self.lbl_time)
        grid.addWidget(grp_t, 0, 1)

        grp_y = QGroupBox("Escala Y")
        gy = QVBoxLayout(grp_y)
        self.cmb_ymode = QComboBox()
        self.cmb_ymode.addItems(["Voltios (0 – 3.3 V)", "Raw ADC (0 – 4095)", "Auto"])
        self.cmb_ymode.currentIndexChanged.connect(self._on_ymode_changed)
        gy.addWidget(self.cmb_ymode)
        grid.addWidget(grp_y, 1, 1)

        grp_fft = QGroupBox("Análisis espectral")
        gfft = QVBoxLayout(grp_fft)
        self.btn_fft = QPushButton("◈  ABRIR ANALIZADOR FFT")
        self.btn_fft.setObjectName("btn_fft"); self.btn_fft.clicked.connect(self._open_fft)
        gfft.addWidget(self.btn_fft)
        grid.addWidget(grp_fft, 2, 1)

        grp_buf = QGroupBox("Buffer")
        gbuf = QVBoxLayout(grp_buf)
        self.btn_clear = QPushButton("🗑  Limpiar buffers")
        self.btn_clear.clicked.connect(self._clear_buffers)
        gbuf.addWidget(self.btn_clear)
        grid.addWidget(grp_buf, 3, 1)

        layout.addWidget(grid_w)
        layout.addStretch()

    # ────────────────────────────────────────────────────
    #  TAB GRABADOR
    # ────────────────────────────────────────────────────
    def _build_recorder_tab(self, layout):
        title = QLabel("⏺  GRABADOR DE INTERVALOS")
        title.setStyleSheet(
            f"color:{C['teal']};font-family:'{FONT}';font-size:{FS_TITLE}px;"
            f"font-weight:bold;background:#040c0b;padding:8px 12px;"
            f"border-bottom:1px solid {C['border']};border-radius:4px;")
        layout.addWidget(title)

        grp_dur = QGroupBox("Duración del intervalo")
        grp_dur.setStyleSheet(
            f"QGroupBox{{border:1px solid {C['teal']}44;border-left:3px solid {C['teal']};"
            f"border-radius:6px;margin-top:16px;padding:10px 8px 8px 8px;}}"
            f"QGroupBox::title{{subcontrol-origin:margin;left:10px;color:{C['teal']};"
            f"font-weight:bold;font-size:{FS}px;}}")
        gd = QVBoxLayout(grp_dur)

        quick_lbl = lbl("Acceso rápido:", C["dim"], FS_SM)
        gd.addWidget(quick_lbl)
        btn_row1 = QHBoxLayout()
        quick_durations = [("1 s",1),("2 s",2),("5 s",5),("10 s",10)]
        for label_txt, secs in quick_durations:
            b = QPushButton(label_txt); b.setFixedHeight(28)
            b.setStyleSheet(
                f"QPushButton{{background:#091509;border:1px solid {C['teal']}55;"
                f"border-radius:4px;color:{C['teal']};font-family:'{FONT}';"
                f"font-size:{FS}px;font-weight:bold;}}"
                f"QPushButton:hover{{background:#0f2520;color:#00ffd5;}}")
            b.clicked.connect(lambda _, s=secs: self._set_duration(s))
            btn_row1.addWidget(b)
        gd.addLayout(btn_row1)

        btn_row2 = QHBoxLayout()
        quick_durations2 = [("30 s",30),("1 min",60),("5 min",300),("10 min",600)]
        for label_txt, secs in quick_durations2:
            b = QPushButton(label_txt); b.setFixedHeight(28)
            b.setStyleSheet(
                f"QPushButton{{background:#091509;border:1px solid {C['teal']}55;"
                f"border-radius:4px;color:{C['teal']};font-family:'{FONT}';"
                f"font-size:{FS}px;font-weight:bold;}}"
                f"QPushButton:hover{{background:#0f2520;color:#00ffd5;}}")
            b.clicked.connect(lambda _, s=secs: self._set_duration(s))
            btn_row2.addWidget(b)
        gd.addLayout(btn_row2)

        custom_row = QHBoxLayout()
        custom_row.addWidget(lbl("Personalizado:", C["dim"], FS_SM))
        self.spn_dur = QDoubleSpinBox()
        self.spn_dur.setRange(0.5, 86400); self.spn_dur.setDecimals(1)
        self.spn_dur.setSingleStep(1.0); self.spn_dur.setValue(5.0)
        self.spn_dur.setSuffix(" s"); self.spn_dur.setFixedWidth(100)
        self.spn_dur.valueChanged.connect(self._on_custom_dur)
        custom_row.addWidget(self.spn_dur)
        self.lbl_dur_info = QLabel("≈ 5.0 s  |  ~1000 muestras @ 200 Hz")
        self.lbl_dur_info.setStyleSheet(
            f"color:{C['AMBER']};font-size:{FS_SM}px;font-family:'{FONT}';")
        custom_row.addWidget(self.lbl_dur_info)
        custom_row.addStretch()
        gd.addLayout(custom_row)
        layout.addWidget(grp_dur)

        # ── Archivo de salida ─────────────────────────────
        grp_file = QGroupBox("Archivo de salida")
        grp_file.setStyleSheet(
            f"QGroupBox{{border:1px solid {C['teal']}44;border-left:3px solid {C['teal']};"
            f"border-radius:6px;margin-top:16px;padding:10px 8px 8px 8px;}}"
            f"QGroupBox::title{{subcontrol-origin:margin;left:10px;color:{C['teal']};"
            f"font-weight:bold;font-size:{FS}px;}}")
        gf = QGridLayout(grp_file); gf.setSpacing(8)

        gf.addWidget(lbl("Nombre:", C["dim"], FS), 0, 0)
        self.inp_filename = QLineEdit()
        self.inp_filename.setPlaceholderText("medicion_01  (sin extensión)")
        self.inp_filename.setText(f"captura_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
        gf.addWidget(self.inp_filename, 0, 1)

        self.btn_browse = QPushButton("📁 Carpeta")
        self.btn_browse.setObjectName("btn_rec_browse")
        self.btn_browse.clicked.connect(self._browse_folder)
        self.btn_browse.setFixedWidth(100)
        gf.addWidget(self.btn_browse, 0, 2)

        gf.addWidget(lbl("Directorio:", C["dim"], FS), 1, 0)
        # POR DEFECTO: resultados/ junto al script
        self.inp_folder = QLineEdit(RESULTS_DIR)
        self.inp_folder.setReadOnly(True)
        self.inp_folder.setStyleSheet(
            f"background:#040904;color:{C['dim']};border:1px solid {C['border']};"
            f"border-radius:4px;padding:4px 8px;font-family:'{FONT}';font-size:{FS_SM}px;")
        gf.addWidget(self.inp_folder, 1, 1, 1, 2)

        gf.addWidget(lbl("Formato:", C["dim"], FS), 2, 0)
        fmt_row = QHBoxLayout()
        self.cmb_format = QComboBox()
        self.cmb_format.addItems(["CSV (.csv)", "JSON (.json)"])
        self.cmb_format.setFixedWidth(140)
        fmt_row.addWidget(self.cmb_format)
        self.lbl_full_path = QLabel("—")
        self.lbl_full_path.setStyleSheet(
            f"color:{C['dim']};font-size:{FS_SM}px;font-family:'{FONT}';")
        fmt_row.addWidget(self.lbl_full_path)
        fmt_row.addStretch()
        gf.addLayout(fmt_row, 2, 1, 1, 2)

        self.inp_filename.textChanged.connect(self._update_path_preview)
        self.cmb_format.currentIndexChanged.connect(self._update_path_preview)
        layout.addWidget(grp_file)
        self._update_path_preview()

        grp_chs = QGroupBox("Canales a incluir en el archivo")
        gc2 = QHBoxLayout(grp_chs)
        self.chk_rec_ch1 = QCheckBox("CH1  (GPIO 34)"); self.chk_rec_ch1.setChecked(True)
        self.chk_rec_ch1.setStyleSheet(f"color:{C['CH1']};font-size:{FS}px;")
        self.chk_rec_ch2 = QCheckBox("CH2  (GPIO 35)"); self.chk_rec_ch2.setChecked(True)
        self.chk_rec_ch2.setStyleSheet(f"color:{C['CH2']};font-size:{FS}px;")
        gc2.addWidget(self.chk_rec_ch1); gc2.addWidget(self.chk_rec_ch2); gc2.addStretch()
        layout.addWidget(grp_chs)

        grp_ctrl = QGroupBox("Control de grabación")
        gctrl = QVBoxLayout(grp_ctrl); gctrl.setSpacing(10)
        gctrl.setContentsMargins(5, 5, 5, 5)

        btn_row = QHBoxLayout(); btn_row.setSpacing(15)
        self.btn_rec_start = QPushButton("⏺  INICIAR GRABACIÓN")
        self.btn_rec_start.setObjectName("btn_rec_start")
        self.btn_rec_start.setFont(QFont(FONT, 16, QFont.Bold))
        self.btn_rec_start.setFixedHeight(40)
        self.btn_rec_start.clicked.connect(self._rec_start)

        self.btn_rec_stop = QPushButton("⏹  DETENER")
        self.btn_rec_stop.setObjectName("btn_rec_stop")
        self.btn_rec_stop.setFont(QFont(FONT, 16, QFont.Bold))
        self.btn_rec_stop.setFixedHeight(40)
        self.btn_rec_stop.clicked.connect(self._rec_stop)
        self.btn_rec_stop.setEnabled(False)

        btn_row.addWidget(self.btn_rec_start, stretch=1)
        btn_row.addWidget(self.btn_rec_stop, stretch=1)
        gctrl.addLayout(btn_row)

        self.rec_progress = QProgressBar()
        self.rec_progress.setRange(0,100); self.rec_progress.setValue(0)
        self.rec_progress.setFormat("En espera…"); self.rec_progress.setFixedHeight(32)
        gctrl.addWidget(self.rec_progress)
        gctrl.addSpacing(12)
        gctrl.addWidget(self.rec_progress)

        self.lbl_rec_status = QLabel("▪ Sin grabación activa")
        self.lbl_rec_status.setAlignment(Qt.AlignCenter)
        self.lbl_rec_status.setStyleSheet(
            f"color:{C['dim']};font-size:{FS}px;font-family:'{FONT}';"
            f"background:#040904;border-radius:4px;padding:6px;")
        gctrl.addWidget(self.lbl_rec_status)
        layout.addWidget(grp_ctrl)
        layout.addStretch()

    # ── Recorder helpers ──────────────────────────────────
    def _set_duration(self, secs):
        self.spn_dur.blockSignals(True); self.spn_dur.setValue(float(secs))
        self.spn_dur.blockSignals(False); self._on_custom_dur(float(secs))

    def _on_custom_dur(self, val):
        n_est = int(val * self._fs)
        self.lbl_dur_info.setText(
            f"≈ {val:.1f} s  |  ~{n_est:,} muestras @ {self._fs:.1f} Hz")

    def _browse_folder(self):
        folder = QFileDialog.getExistingDirectory(
            self, "Seleccionar carpeta de destino", self.inp_folder.text())
        if folder:
            self.inp_folder.setText(folder); self._update_path_preview()

    def _update_path_preview(self):
        name   = self.inp_filename.text().strip() or "captura"
        folder = self.inp_folder.text()
        ext    = ".csv" if self.cmb_format.currentIndex()==0 else ".json"
        full   = os.path.join(folder, name+ext)
        display = full if len(full)<60 else "…"+full[-57:]
        self.lbl_full_path.setText(display)

    def _rec_start(self):
        name = self.inp_filename.text().strip()
        if not name: name = f"captura_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        folder = self.inp_folder.text()
        os.makedirs(folder, exist_ok=True)
        ext       = ".csv" if self.cmb_format.currentIndex()==0 else ".json"
        full_path = os.path.join(folder, name+ext)
        fmt       = "csv" if self.cmb_format.currentIndex()==0 else "json"
        dur       = self.spn_dur.value()
        self.recorder.configure(dur, full_path, fmt, self._fs)
        self.recorder.start()
        self.btn_rec_start.setEnabled(False); self.btn_rec_stop.setEnabled(True)
        self.rec_progress.setValue(0); self.rec_progress.setFormat("Grabando…  %p%")
        self.lbl_rec_status.setText(f"⏺  Grabando  →  {os.path.basename(full_path)}")
        self.lbl_rec_status.setStyleSheet(
            f"color:{C['teal']};font-size:{FS}px;font-family:'{FONT}';"
            f"background:#040c0b;border-radius:4px;padding:6px;font-weight:bold;")

    def _rec_stop(self):
        self.recorder.stop()

    def _on_rec_finished(self, n_samples):
        self.btn_rec_start.setEnabled(True); self.btn_rec_stop.setEnabled(False)
        self.rec_progress.setValue(100)
        self.rec_progress.setFormat(f"✔  {n_samples:,} muestras guardadas")
        self.lbl_rec_status.setText(f"✔  Archivo guardado  ({n_samples:,} muestras)")
        self.lbl_rec_status.setStyleSheet(
            f"color:{C['CH1']};font-size:{FS}px;font-family:'{FONT}';"
            f"background:#040904;border-radius:4px;padding:6px;font-weight:bold;")
        # Push automático silencioso
        self._git_push(silent=True)

    def _update_rec_progress(self):
        if self.recorder.is_recording():
            p = self.recorder.progress()
            self.rec_progress.setValue(p)
            elapsed = self.recorder.elapsed()
            total   = self.recorder._duration
            self.rec_progress.setFormat(
                f"⏺  {elapsed:.1f} s / {total:.1f} s   ({p}%)")

    # ── Git Push (automático, silencioso) ────────────────────
    def _git_push(self, silent=False):
        """
        Ejecuta en hilo separado:
          git add resultados/
          git commit --allow-empty -m "datos: ..."
          git push
        Si silent=True solo actualiza la status bar, sin diálogos.
        """
        self._set_status("⬆ git push en curso…")

        def task():
            repo_dir    = _find_repo_root(os.path.dirname(os.path.abspath(__file__)))
            results_rel = os.path.relpath(RESULTS_DIR, repo_dir)
            timestamp   = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            commit_msg  = f"datos: actualización resultados/ [{timestamp}]"

            def show_info(msg):
                if not silent:
                    QTimer.singleShot(0, lambda m=msg: QMessageBox.information(
                        self, "Git Push", m))

            def show_err(msg):
                if not silent:
                    QTimer.singleShot(0, lambda m=msg: QMessageBox.critical(
                        self, "Git Push — Error", m))

            try:
                subprocess.run(
                    ["git", "rev-parse", "--is-inside-work-tree"],
                    cwd=repo_dir, check=True, capture_output=True, text=True)

                subprocess.run(
                    ["git", "add", results_rel],
                    cwd=repo_dir, check=True, capture_output=True, text=True)

                subprocess.run(
                    ["git", "commit", "--allow-empty", "-m", commit_msg],
                    cwd=repo_dir, check=True, capture_output=True, text=True)

                result = subprocess.run(
                    ["git", "push"],
                    cwd=repo_dir, check=True, capture_output=True, text=True)

                out = (result.stdout.strip() or result.stderr.strip() or "OK")[:120]
                self.signals.status_msg.emit(f"✔ git push OK — {out}")
                show_info(f"Push exitoso.\n\n{out}")

            except subprocess.CalledProcessError as e:
                err = (e.stderr or e.stdout or str(e)).strip()[:400]
                self.signals.status_msg.emit(f"✘ git push error: {err[:80]}")
                show_err(f"Error en git:\n\n{err}")
            except FileNotFoundError:
                self.signals.status_msg.emit("✘ 'git' no encontrado en PATH")
                show_err("No se encontró 'git'.\nAsegúrate de tenerlo en el PATH.")
            except Exception as e:
                self.signals.status_msg.emit(f"✘ git push: {e}")
                show_err(str(e))

        threading.Thread(target=task, daemon=True).start()

    # ── fs / periodo ──────────────────────────────────────────
    def _on_period_changed(self, val):
        if val>0:
            fs = 1.0/val; self._fs = fs
            self.inp_fs_spin.blockSignals(True); self.inp_fs_spin.setValue(fs); self.inp_fs_spin.blockSignals(False)
            self.lbl_nyq_main.setText(f"Nyquist: {fs/2:.4f} Hz")
            self._refresh_time_lbl(); self._on_custom_dur(self.spn_dur.value())

    def _on_fs_changed(self, val):
        if val>0:
            self._fs = val
            self.inp_period.blockSignals(True); self.inp_period.setValue(1.0/val); self.inp_period.blockSignals(False)
            self.lbl_nyq_main.setText(f"Nyquist: {val/2:.4f} Hz")
            self._refresh_time_lbl(); self._on_custom_dur(self.spn_dur.value())

    def _refresh_time_lbl(self):
        self.lbl_time.setText(f"{self._n_samples/self._fs*1000:.1f} ms")

    # ── Serial ────────────────────────────────────────────────
    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.cmb_ports.clear(); self.cmb_ports.addItems(ports or ["(sin puertos)"])

    def _connect(self):
        port = self.cmb_ports.currentText()
        if not port or port=="(sin puertos)":
            self._set_status("⚠ Selecciona un puerto válido"); return
        try: baud = int(self.inp_baud.text().strip())
        except: self._set_status("⚠ Baudrate inválido"); return
        if self.worker and self.worker.is_alive(): self.worker.stop(); time.sleep(0.3)
        self.buf1.clear(); self.buf2.clear()
        self.worker = SerialWorker(port,baud,self.buf1,self.buf2,self.signals)
        self.worker.start(); self._set_status(f"Conectando {port}@{baud}…")

    def _disconnect(self):
        if self.worker: self.worker.stop()
        self._set_status("Desconectando…")

    def _on_connected(self):
        for b in [self.btn_send_all,self.btn_send1,self.btn_send2,self.btn_raw,self.btn_start]:
            b.setEnabled(True)
        self.btn_connect.setEnabled(False); self.btn_disconnect.setEnabled(True)
        self.btn_stop.setEnabled(False)
        self.lbl_conn.setText("⬤ CONECTADO")
        self.lbl_conn.setStyleSheet(
            f"color:{C['green']};font-weight:bold;font-size:{FS}px;font-family:'{FONT}';")

    def _on_disconnected(self, reason):
        for b in [self.btn_send_all,self.btn_send1,self.btn_send2,self.btn_raw,self.btn_start,self.btn_stop]:
            b.setEnabled(False)
        self.btn_connect.setEnabled(True); self.btn_disconnect.setEnabled(False)
        self.lbl_conn.setText("⬤ DESCONECTADO")
        self.lbl_conn.setStyleSheet(
            f"color:{C['red']};font-weight:bold;font-size:{FS}px;font-family:'{FONT}';")
        self._set_status(f"Desconectado: {reason}")

    def _send_ch(self, idx):
        if not self.worker: return
        cmd = self.ch_panels[idx].build_command()
        threading.Thread(target=lambda:(self._set_status(f"TX→{cmd}"),self.worker.send(cmd)),daemon=True).start()

    def _send_all(self):
        def task():
            for p in self.ch_panels:
                cmd=p.build_command(); self._set_status(f"TX→{cmd}")
                if self.worker: self.worker.send(cmd)
                time.sleep(0.15)
        threading.Thread(target=task,daemon=True).start()

    def _send_raw(self):
        cmd = self.inp_raw.text().strip()
        if not cmd or not self.worker: return
        threading.Thread(target=lambda:(self._set_status(f"RAW→{cmd}"),self.worker.send(cmd)),daemon=True).start()

    def _start_adc(self):
        if self.worker:
            self.worker.start_streaming(); self.btn_start.setEnabled(False)
            self.btn_stop.setEnabled(True); self._set_status("Streaming ADC activo")

    def _stop_adc(self):
        if self.worker:
            self.worker.stop_streaming(); self.btn_start.setEnabled(True)
            self.btn_stop.setEnabled(False); self._set_status("Streaming detenido")

    def _clear_buffers(self):
        self.buf1.clear(); self.buf2.clear()
        self.data1[:]=0; self.data2[:]=0; self._set_status("Buffers limpiados")

    def _on_time_changed(self, val):
        self._n_samples = val; self._refresh_time_lbl()

    def _on_ymode_changed(self, idx):
        self._ymode = idx
        if idx==0:
            for p in (self.scope_plot1,self.scope_plot2):
                p.setYRange(0,ADC_VREF); p.setLabel("left","Voltaje (V)")
        elif idx==1:
            for p in (self.scope_plot1,self.scope_plot2):
                p.setYRange(0,ADC_MAX); p.setLabel("left","ADC Raw")
        else:
            for p in (self.scope_plot1,self.scope_plot2): p.enableAutoRange(axis="y")

    def _update_preview(self):
        for panel,curve in zip(self.ch_panels,[self.preview_curve1,self.preview_curve2]):
            p = panel.get_params()
            if p["enable"]:
                t,y = generate_wave(p["wave_type"],p["frequency"],p["amplitude"],p["offset"])
                curve.setData(t,y); curve.setVisible(True)
            else: curve.setVisible(False)

    def _update_scope(self):
        new1=list(self.buf1); self.buf1.clear()
        new2=list(self.buf2); self.buf2.clear()
        if new1: self.data1=np.roll(self.data1,-len(new1)); self.data1[-len(new1):]=new1
        if new2: self.data2=np.roll(self.data2,-len(new2)); self.data2[-len(new2):]=new2

        if self.recorder.is_recording() and (new1 or new2):
            r1 = new1 if new1 else [0]*len(new2)
            r2 = new2 if new2 else [0]*len(new1)
            for v1,v2 in zip(r1,r2):
                self.recorder.feed(v1, v2)

        n    = self._n_samples
        d1   = self.data1[-n:]
        d2   = self.data2[-n:]
        t_ms = np.linspace(-(n/self._fs*1000), 0, n)

        y1 = d1/ADC_MAX*ADC_VREF if self._ymode==0 else d1
        y2 = d2/ADC_MAX*ADC_VREF if self._ymode==0 else d2

        vis1=self.chk_ch1.isChecked(); vis2=self.chk_ch2.isChecked()
        self.scope_plot1.setVisible(vis1); self.scope_plot2.setVisible(vis2)
        if vis1: self.scope_curve1.setData(t_ms,y1)
        if vis2: self.scope_curve2.setData(t_ms,y2)

        if d1.any(): self.lbl_v1.setText(f"{d1[-1]/ADC_MAX*ADC_VREF:.3f} V")
        if d2.any(): self.lbl_v2.setText(f"{d2[-1]/ADC_MAX*ADC_VREF:.3f} V")
        self._estimate_freq(d1)

    def _estimate_freq(self, data):
        if len(data)<10 or not data.any(): return
        mid = (data.max()+data.min())/2
        above = data>mid
        crossings = np.where(np.diff(above.astype(np.int8))==1)[0]
        if len(crossings)>=2:
            avg_period = np.diff(crossings).mean()
            freq = self._fs/avg_period
            self.lbl_freq.setText(f"{freq:.3f} Hz")
        else: self.lbl_freq.setText("—")

    def _set_status(self, msg): self.status_bar.showMessage(msg)

    def closeEvent(self, event):
        if self.recorder.is_recording(): self.recorder.stop()
        if self.worker: self.worker.stop()
        if self._fft_win: self._fft_win.close()
        event.accept()


# ════════════════════════════════════════════════════════
#  MAIN
# ════════════════════════════════════════════════════════
if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setFont(QFont(FONT, FS))
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())