"""
Autor: Demasi Maximiliano

Orgamismo: Servicio Meteorológico Nacional

Dashboard LIDAR: Monitoreo, Control Manual, Fase 0 (Espiral), Fase 1 (Alineación)
y Control de Telecover Integrado
Modo Simulación / Operación Real 
"""

import tkinter as tk
from tkinter import ttk, messagebox
import matplotlib
matplotlib.use('Agg')  # Evita que Matplotlib abra ventanas GUI independientes por defecto
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt
import threading
import numpy as np
import time
import serial
import configparser
import os
import sys
import math

try:
    from PIL import Image, ImageTk
    HAS_PIL = True
except ImportError:
    HAS_PIL = False

# Módulos propios del hardware (se usan si el modo simulación está desactivado)
from lasercontroller import laserController
from licelcontroller import licelController
import licelsettings as ls
from lidarsignal import lidarSignal

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE = os.path.join(BASE_DIR, 'configlidar.ini')

# Diccionario con los límites por defecto para los gráficos
defaults_limites = {
    'rc_limits_init': 0.0,
    'rc_limits_final': 15000.0,
    'raw_limits_init': 0.0,
    'raw_limits_final': 1000.0,
    'raw_y_limits_init': -50.0,
    'raw_y_limits_final': 500.0,
    'range_y_limits_init': -20.0,
    'range_y_limits_final': 25,
    'pearson_y_limits_init': -1.1,
    'pearson_y_limits_final': 1.1,
    'axes_x_limits_init': -0.1,
    'axes_x_limits_final': 0.1,
    'axes_y_limits_init': -0.1,
    'axes_y_limits_final': 0.1
}


class CollapsiblePane(ttk.Frame):

    def __init__(self, parent, title="", expanded=True, on_toggle=None, *args, **kwargs):
        super().__init__(parent, *args, **kwargs)
        self.on_toggle = on_toggle
        self.is_expanded = tk.BooleanVar(value=expanded)
        self.title = title

        style = ttk.Style()
        style.configure("Collapsible.TButton", font=("Arial", 9, "bold"), anchor="w")

        self.btn_toggle = ttk.Button(
            self,
            text=f"{'▼' if expanded else '▶'}  {self.title}",
            style="Collapsible.TButton",
            command=self.toggle
        )
        self.btn_toggle.pack(fill=tk.X, expand=True, pady=(2, 0))

        self.content_frame = ttk.Frame(self, padding=(5, 5))
        if expanded:
            self.content_frame.pack(fill=tk.BOTH, expand=True, pady=(2, 5))

    def toggle(self):
        if self.is_expanded.get():
            self.content_frame.pack_forget()
            self.is_expanded.set(False)
            self.btn_toggle.config(text=f"▶  {self.title}")
        else:
            self.content_frame.pack(fill=tk.BOTH, expand=True, pady=(2, 5))
            self.is_expanded.set(True)
            self.btn_toggle.config(text=f"▼  {self.title}")

        if self.on_toggle:
            self.on_toggle()


class LidarDashboardBasic:
    def __init__(self, root):
        self.root = root
        self.root.title("Sistema de Alineación del LIDAR - Control Manual, Automático y Telecover")
        self.root.geometry("1280x800")
        self.root.protocol("WM_DELETE_WINDOW", self.salir_aplicacion)

        self.root.state('zoomed')

        self.is_running = False
        self.worker_thread = None

        # Referencias para actualización segura desde control manual
        self.ultima_senal_mv = None
        self.ultimo_signal_proc = None

        # Estado y escucha compartida del puerto motor / Telecover
        self.motor_serial_port = None
        self.motor_serial_lock = threading.Lock()
        self.tcv_reading = False
        self.tcv_is_dark_current = False
        self.tcv_estado_actual = "DESCONOCIDO"
        self.tcv_platform_homed = False
        self._tcv_home_event = threading.Event()
        self._tcv_seq_lock = threading.Lock()

        self.historial_iteraciones = []
        self.historial_rho = []
        self.max_rho = -1.0

        self.historial_z = []
        self.historial_x_motor = []

        # Posición virtual inicial
        self.sim_motor_x = 0.0372
        self.sim_motor_z = -0.0372

        self.var_mostrar_leyenda_rc = tk.BooleanVar(value=True)
        self._updating_paso = False
        self._updating_rayleigh_sync = False

        # Checkboxes de "Borrar al iniciar" para cada menú
        self.var_borrar_medir = tk.BooleanVar(value=False)
        self.var_borrar_f0 = tk.BooleanVar(value=False)
        self.var_borrar_f1 = tk.BooleanVar(value=False)

        self.cargar_configuracion()
        self.crear_interfaz()
        self.inicializar_figuras()
        self.dibujar_estado_telecover("DESCONOCIDO")

    def cargar_configuracion(self):
        self.config = configparser.ConfigParser()

        if os.path.exists(CONFIG_FILE):
            try:
                self.config.read(CONFIG_FILE, encoding='utf-8')
            except UnicodeDecodeError:
                try:
                    self.config.read(CONFIG_FILE, encoding='latin-1')
                except Exception:
                    pass

        defaults_hw = {
            'puerto_laser': '/dev/ttyUSB1',
            'baudrate_laser': '9600',
            'puerto_motor': '/dev/ttyUSB0',
            'baudrate_motor': '115200',
            'licel_ip': '10.49.234.234',
            'licel_puerto': '2055',
            'licel_canal': '1'
        }

        defaults_param = {
            'shots_promedio': '300',
            'fit_init': '6000.0',
            'fit_final': '10000.0',
            'wavelength': '532',
            'masl': '5.0',
            'bin_long': '2200',
            'feed_rate': '100',
            'max_iter_f1': '30',
            'bin_offset': '10',
            'bias_init': '12500.0',
            'bias_final': '15000.0',
            'temperature': '25.0',
            'pressure': '1023.0',
            'smooth_level': '5',
            'period_time': '5',
            'corr_range_init': '5000.0',
            'corr_range_final': '10000.0',
            'f0_fov_pasos': '1.612',
            'f0_div_pasos': '0.62',
            'f0_umbral': '0.2',
            'f0_max_nodos': '50',
            'f1_umbral': '0.98',
            'adaptive_step_min': '0.00248',
            'adaptive_step_max': '0.0248',
            'geometria_ajuste': 'Exponencial',
            'param_lineal_val': '1.0',
            'param_exp_val': '1.0',
            'param_poly_val': '2.0',
            'param_log_val': '1.0'
        }

        for k, v in defaults_limites.items():
            defaults_param[k] = str(v)

        if not self.config.has_section('Hardware'):
            self.config.add_section('Hardware')
        if not self.config.has_section('Parametros'):
            self.config.add_section('Parametros')

        for key, val in defaults_hw.items():
            if not self.config.has_option('Hardware', key):
                self.config.set('Hardware', key, val)

        for key, val in defaults_param.items():
            if not self.config.has_option('Parametros', key):
                self.config.set('Parametros', key, val)

        self.vars_hw = {
            "puerto_laser": tk.StringVar(self.root, value=self.config.get('Hardware', 'puerto_laser')),
            "baudrate_laser": tk.IntVar(self.root, value=self.config.getint('Hardware', 'baudrate_laser')),
            "puerto_motor": tk.StringVar(self.root, value=self.config.get('Hardware', 'puerto_motor')),
            "baudrate_motor": tk.IntVar(self.root, value=self.config.getint('Hardware', 'baudrate_motor')),
            "licel_ip": tk.StringVar(self.root, value=self.config.get('Hardware', 'licel_ip')),
            "licel_puerto": tk.IntVar(self.root, value=self.config.getint('Hardware', 'licel_puerto')),
            "licel_canal": tk.IntVar(self.root, value=self.config.getint('Hardware', 'licel_canal'))
        }

        self.var_modo_simulacion = tk.BooleanVar(value=True)

        self.vars_param = {
            "wavelength": tk.IntVar(self.root, value=self.config.getint('Parametros', 'wavelength')),
            "pressure": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'pressure')),
            "temperature": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'temperature')),
            "bin_long": tk.IntVar(self.root, value=self.config.getint('Parametros', 'bin_long')),
            "bin_offset": tk.IntVar(self.root, value=self.config.getint('Parametros', 'bin_offset')),
            "masl": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'masl')),
            "feed_rate": tk.IntVar(self.root, value=self.config.getint('Parametros', 'feed_rate')),
            "smooth_level": tk.IntVar(self.root, value=self.config.getint('Parametros', 'smooth_level')),
            "bias_init": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'bias_init')),
            "bias_final": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'bias_final')),
            "rc_limits_init": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'rc_limits_init')),
            "rc_limits_final": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'rc_limits_final')),
            "raw_limits_init": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'raw_limits_init')),
            "raw_limits_final": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'raw_limits_final')),
            "raw_y_limits_init": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'raw_y_limits_init')),
            "raw_y_limits_final": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'raw_y_limits_final')),
            "range_y_limits_init": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'range_y_limits_init')),
            "range_y_limits_final": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'range_y_limits_final')),
            "pearson_y_limits_init": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'pearson_y_limits_init')),
            "pearson_y_limits_final": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'pearson_y_limits_final')),
            "axes_x_limits_init": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'axes_x_limits_init')),
            "axes_x_limits_final": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'axes_x_limits_final')),
            "axes_y_limits_init": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'axes_y_limits_init')),
            "axes_y_limits_final": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'axes_y_limits_final')),
            "corr_range_init": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'corr_range_init')),
            "corr_range_final": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'corr_range_final')),
            "f0_fov_pasos": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'f0_fov_pasos')),
            "f0_div_pasos": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'f0_div_pasos')),
            "f0_umbral": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'f0_umbral')),
            "f0_max_nodos": tk.IntVar(self.root, value=self.config.getint('Parametros', 'f0_max_nodos')),
            "f1_umbral": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'f1_umbral')),
            "max_iter_f1": tk.IntVar(self.root, value=self.config.getint('Parametros', 'max_iter_f1')),
            "fit_init": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'fit_init')),
            "fit_final": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'fit_final')),
            "shots_promedio": tk.IntVar(self.root, value=self.config.getint('Parametros', 'shots_promedio')),
            "period_time": tk.IntVar(self.root, value=self.config.getint('Parametros', 'period_time')),
            "adaptive_step_min": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'adaptive_step_min')),
            "adaptive_step_max": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'adaptive_step_max')),
            "geometria_ajuste": tk.StringVar(self.root, value=self.config.get('Parametros', 'geometria_ajuste', fallback='Exponencial')),
            "param_lineal_val": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'param_lineal_val')),
            "param_exp_val": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'param_exp_val')),
            "param_poly_val": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'param_poly_val')),
            "param_log_val": tk.DoubleVar(self.root, value=self.config.getfloat('Parametros', 'param_log_val'))
        }

        self.var_vincular_rayleigh = tk.BooleanVar(value=True)

    def guardar_configuracion(self):
        for key, var in self.vars_hw.items():
            self.config.set('Hardware', key, str(var.get()))
        for key, var in self.vars_param.items():
            self.config.set('Parametros', key, str(var.get()))

        with open(CONFIG_FILE, 'w', encoding='utf-8') as configfile:
            self.config.write(configfile)
        messagebox.showinfo("Guardado", f"Configuración guardada en:\n{CONFIG_FILE}")

    def cargar_y_mostrar_logos(self, container):
        self.img_smn_tk = None
        self.img_unq_tk = None

        path_smn = os.path.join(BASE_DIR, 'logo_smn.png')
        path_unq = os.path.join(BASE_DIR, 'logo_unq.png')
        path_combined = os.path.join(BASE_DIR, 'logos.png')

        if not (os.path.exists(path_smn) and os.path.exists(path_unq)) and not os.path.exists(path_combined):
            for f in os.listdir(BASE_DIR):
                if '6f86a3' in f or 'logo' in f.lower():
                    if f.endswith(('.png', '.jpg', '.jpeg')):
                        path_combined = os.path.join(BASE_DIR, f)
                        break

        if HAS_PIL:
            try:
                img_smn = None
                img_unq = None

                if os.path.exists(path_smn) and os.path.exists(path_unq):
                    img_smn = Image.open(path_smn)
                    img_unq = Image.open(path_unq)
                elif os.path.exists(path_combined):
                    img_comb = Image.open(path_combined)
                    w, h = img_comb.size
                    img_unq = img_comb.crop((0, 0, int(w * 0.46), h))
                    img_smn = img_comb.crop((int(w * 0.46), 0, w, h))

                if img_smn and img_unq:
                    target_height = 50

                    w_smn, h_smn = img_smn.size
                    w_smn_new = int(w_smn * (target_height / float(h_smn)))
                    img_smn_resized = img_smn.resize((w_smn_new, target_height), Image.Resampling.LANCZOS)
                    self.img_smn_tk = ImageTk.PhotoImage(img_smn_resized, master=self.root)

                    lbl_smn = ttk.Label(container, image=self.img_smn_tk)
                    lbl_smn.image = self.img_smn_tk
                    lbl_smn.pack(side=tk.LEFT, padx=(5, 5))

                    w_unq, h_unq = img_unq.size
                    w_unq_new = int(w_unq * (target_height / float(h_unq)))
                    img_unq_resized = img_unq.resize((w_unq_new, target_height), Image.Resampling.LANCZOS)
                    self.img_unq_tk = ImageTk.PhotoImage(img_unq_resized, master=self.root)

                    lbl_unq = ttk.Label(container, image=self.img_unq_tk)
                    lbl_unq.image = self.img_unq_tk
                    lbl_unq.pack(side=tk.LEFT, padx=(0, 5))
                    return
            except Exception as e:
                print(f"Error procesando imágenes con PIL: {e}")

        ttk.Label(container, text="[ SMN ]", font=("Arial", 9, "bold")).pack(side=tk.LEFT, padx=5)
        ttk.Label(container, text="[ UNQ ]", font=("Arial", 9, "bold")).pack(side=tk.LEFT, padx=5)

    def _sync_paso_mm_a_mrad(self, *args):
        if self._updating_paso:
            return
        try:
            self._updating_paso = True
            mm_val = self.var_paso_manual.get()
            mrad_val = (mm_val / 40.0) * 1000.0
            self.var_angulo_mrad.set(round(mrad_val, 4))
        except Exception:
            pass
        finally:
            self._updating_paso = False

    def _sync_paso_mrad_a_mm(self, *args):
        if self._updating_paso:
            return
        try:
            self._updating_paso = True
            mrad_val = self.var_angulo_mrad.get()
            mm_val = (mrad_val * 40.0) / 1000.0
            self.var_paso_manual.set(round(mm_val, 5))
        except Exception:
            pass
        finally:
            self._updating_paso = False

    def _sync_fit_init_a_corr(self, *args):
        if self._updating_rayleigh_sync or not self.var_vincular_rayleigh.get():
            return
        try:
            self._updating_rayleigh_sync = True
            self.vars_param["corr_range_init"].set(self.vars_param["fit_init"].get())
        except Exception:
            pass
        finally:
            self._updating_rayleigh_sync = False

    def _sync_corr_init_a_fit(self, *args):
        if self._updating_rayleigh_sync or not self.var_vincular_rayleigh.get():
            return
        try:
            self._updating_rayleigh_sync = True
            self.vars_param["fit_init"].set(self.vars_param["corr_range_init"].get())
        except Exception:
            pass
        finally:
            self._updating_rayleigh_sync = False

    def _sync_fit_final_a_corr(self, *args):
        if self._updating_rayleigh_sync or not self.var_vincular_rayleigh.get():
            return
        try:
            self._updating_rayleigh_sync = True
            self.vars_param["corr_range_final"].set(self.vars_param["fit_final"].get())
        except Exception:
            pass
        finally:
            self._updating_rayleigh_sync = False

    def _sync_corr_final_a_fit(self, *args):
        if self._updating_rayleigh_sync or not self.var_vincular_rayleigh.get():
            return
        try:
            self._updating_rayleigh_sync = True
            self.vars_param["fit_final"].set(self.vars_param["corr_range_final"].get())
        except Exception:
            pass
        finally:
            self._updating_rayleigh_sync = False

    def _on_toggle_vincular_rayleigh(self, *args):
        if self.var_vincular_rayleigh.get():
            self._sync_fit_init_a_corr()
            self._sync_fit_final_a_corr()

    def crear_interfaz(self):
        panel_izquierdo = ttk.Frame(self.root, width=250)
        panel_izquierdo.pack(side=tk.LEFT, fill=tk.Y, padx=5, pady=5)
        panel_izquierdo.pack_propagate(False)

        self.canvas = tk.Canvas(panel_izquierdo, borderwidth=0, highlightthickness=0)
        self.scrollbar = ttk.Scrollbar(panel_izquierdo, orient="vertical", command=self.canvas.yview)

        self.scrollable_frame = ttk.Frame(self.canvas)
        self.scrollable_frame.bind(
            "<Configure>",
            lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all"))
        )

        self.canvas_window = self.canvas.create_window((0, 0), window=self.scrollable_frame, anchor="nw")

        def _on_canvas_configure(event):
            self.canvas.itemconfig(self.canvas_window, width=event.width)

        self.canvas.bind('<Configure>', _on_canvas_configure)
        self.canvas.configure(yscrollcommand=self.scrollbar.set)

        self.scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        def _on_mousewheel(event):
            self.canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")

        self.canvas.bind_all("<MouseWheel>", _on_mousewheel)

        def actualizar_scrollregion():
            self.root.update_idletasks()
            self.canvas.configure(scrollregion=self.canvas.bbox("all"))

        ttk.Separator(self.scrollable_frame, orient='horizontal').pack(fill=tk.X, padx=5, pady=6)

        # --- CAJÓN 1: MODO DE OPERACIÓN ---
        pane_sim = CollapsiblePane(self.scrollable_frame, title="Modo de Operación", expanded=False, on_toggle=actualizar_scrollregion)
        pane_sim.pack(fill=tk.X, padx=5, pady=2)

        ttk.Checkbutton(
            pane_sim.content_frame,
            text="Activar Modo Simulación",
            variable=self.var_modo_simulacion
        ).pack(anchor=tk.W, padx=5, pady=5)

        ttk.Separator(self.scrollable_frame, orient='horizontal').pack(fill=tk.X, padx=5, pady=6)

        # --- CAJÓN 2: COMUNICACION / HARDWARE ---
        pane_hw = CollapsiblePane(self.scrollable_frame, title="Comunicación (Hardware)", expanded=False, on_toggle=actualizar_scrollregion)
        pane_hw.pack(fill=tk.X, padx=5, pady=2)

        nombres_visibles_hw = {
            "puerto_laser": "Puerto Láser:",
            "baudrate_laser": "Baudrate Láser:",
            "puerto_motor": "Puerto Motor:",
            "baudrate_motor": "Baudrate Motor:",
            "licel_ip": "IP Licel:",
            "licel_puerto": "Puerto Licel:",
            "licel_canal": "Canal Licel:"
        }

        for key, var in self.vars_hw.items():
            row_frame = ttk.Frame(pane_hw.content_frame)
            row_frame.pack(fill=tk.X, pady=1)
            texto_etiqueta = nombres_visibles_hw.get(key, key + ":")
            ttk.Label(row_frame, text=texto_etiqueta, anchor="w").pack(side=tk.LEFT)
            ttk.Entry(row_frame, textvariable=var, width=12).pack(side=tk.RIGHT)

        # --- CAJÓN 3: PARÁMETROS LIDAR ---
        pane_param = CollapsiblePane(self.scrollable_frame, title="Parámetros de Lidar", expanded=False, on_toggle=actualizar_scrollregion)
        pane_param.pack(fill=tk.X, padx=5, pady=2)

        excluidos_limites = [
            "raw_limits_init", "raw_limits_final", "raw_y_limits_init", "raw_y_limits_final",
            "rc_limits_init", "rc_limits_final", "range_y_limits_init", "range_y_limits_final",
            "pearson_y_limits_init", "pearson_y_limits_final",
            "axes_x_limits_init", "axes_x_limits_final", "axes_y_limits_init", "axes_y_limits_final",
            "adaptive_step_min", "adaptive_step_max", "geometria_ajuste",
            "param_lineal_val", "param_exp_val", "param_poly_val", "param_log_val",
            "max_iter_f1", "fit_init", "fit_final",
            "corr_range_init", "corr_range_final", "bias_init", "bias_final"
        ]

        nombres_visibles_param = {
            "wavelength": "Longitud de Onda [nm]:",
            "pressure": "Presión [hPa]:",
            "temperature": "Temperatura [°C]:",
            "bin_long": "Longitud (Bines):",
            "bin_offset": "Offset (Bines):",
            "masl": "Altura S. N. Mar [m]:",
            "feed_rate": "Velocidad de Motores:",
            "smooth_level": "Nivel de Suavizado:",
            "shots_promedio": "Promedio Disparos:",
            "period_time": "Intervalo Ciclo [s]:"
        }

        for key, var in self.vars_param.items():
            if key in excluidos_limites or key.startswith("f0_") or key.startswith("f1_"):
                continue
            row_frame = ttk.Frame(pane_param.content_frame)
            row_frame.pack(fill=tk.X, pady=1)
            texto_etiqueta = nombres_visibles_param.get(key, key + ":")
            ttk.Label(row_frame, text=texto_etiqueta, anchor="w").pack(side=tk.LEFT)
            ttk.Entry(row_frame, textvariable=var, width=12).pack(side=tk.RIGHT)

        # --- CAJÓN: AJUSTE DE RAYLEIGH-FIT ---
        pane_rayleigh = CollapsiblePane(self.scrollable_frame, title="Ajuste de Rayleigh-Fit", expanded=False, on_toggle=actualizar_scrollregion)
        pane_rayleigh.pack(fill=tk.X, padx=5, pady=2)

        ttk.Checkbutton(
            pane_rayleigh.content_frame,
            text="Vincular (Molecular ↔ Correlación)",
            variable=self.var_vincular_rayleigh,
            command=self._on_toggle_vincular_rayleigh
        ).pack(anchor=tk.W, padx=2, pady=(2, 6))

        nombres_visibles_ray = {
            "fit_init": "Inicio Ajuste Molecular:",
            "fit_final": "Fin Ajuste Molecular:",
            "corr_range_init": "Inicio Rango Correlación:",
            "corr_range_final": "Fin Rango Correlación:",
            "bias_init": "Bias Inicio:",
            "bias_final": "Bias Fin:"
        }

        keys_rayleigh = ["fit_init", "fit_final", "corr_range_init", "corr_range_final", "bias_init", "bias_final"]
        for key in keys_rayleigh:
            if key in self.vars_param:
                var = self.vars_param[key]
                row_rf = ttk.Frame(pane_rayleigh.content_frame)
                row_rf.pack(fill=tk.X, pady=1)
                texto_etiqueta = nombres_visibles_ray.get(key, key + ":")
                ttk.Label(row_rf, text=texto_etiqueta, anchor="w").pack(side=tk.LEFT)
                ttk.Entry(row_rf, textvariable=var, width=12).pack(side=tk.RIGHT)

        self.vars_param["fit_init"].trace_add("write", self._sync_fit_init_a_corr)
        self.vars_param["corr_range_init"].trace_add("write", self._sync_corr_init_a_fit)
        self.vars_param["fit_final"].trace_add("write", self._sync_fit_final_a_corr)
        self.vars_param["corr_range_final"].trace_add("write", self._sync_corr_final_a_fit)

        self._sync_fit_init_a_corr()
        self._sync_fit_final_a_corr()

        # --- CAJÓN: MÉTRICA Y AJUSTE ADAPTATIVO ---
        pane_metrica = CollapsiblePane(self.scrollable_frame, title="Métrica y Ajuste Adaptativo", expanded=False, on_toggle=actualizar_scrollregion)
        pane_metrica.pack(fill=tk.X, padx=5, pady=2)

        nombres_visibles_metrica = {
            "adaptive_step_min": "Paso Mínimo:",
            "adaptive_step_max": "Paso Máximo:"
        }
        for key in ["adaptive_step_min", "adaptive_step_max"]:
            var = self.vars_param[key]
            row_frame = ttk.Frame(pane_metrica.content_frame)
            row_frame.pack(fill=tk.X, pady=1)
            texto_etiqueta = nombres_visibles_metrica.get(key, key + ":")
            ttk.Label(row_frame, text=texto_etiqueta, anchor="w").pack(side=tk.LEFT)
            ttk.Entry(row_frame, textvariable=var, width=12).pack(side=tk.RIGHT)

        row_geom = ttk.Frame(pane_metrica.content_frame)
        row_geom.pack(fill=tk.X, pady=(4, 1))
        ttk.Label(row_geom, text="Geometría Ajuste:", anchor="w").pack(side=tk.LEFT)

        self.combo_geometria = ttk.Combobox(
            row_geom,
            textvariable=self.vars_param["geometria_ajuste"],
            values=["Lineal", "Exponencial", "Polinómico", "Logarítmico"],
            state="readonly",
            width=12
        )
        self.combo_geometria.pack(side=tk.RIGHT)

        self.row_val_clave = ttk.Frame(pane_metrica.content_frame)
        self.row_val_clave.pack(fill=tk.X, pady=2)

        self.lbl_val_clave = ttk.Label(self.row_val_clave, text="Valor Clave:", anchor="w")
        self.lbl_val_clave.pack(side=tk.LEFT)

        self.entry_val_clave = ttk.Entry(self.row_val_clave, textvariable=self.vars_param["param_exp_val"], width=12)
        self.entry_val_clave.pack(side=tk.RIGHT)

        self.lbl_ecuacion_info = ttk.Label(
            pane_metrica.content_frame,
            text="Ecuación: y = a · e^(b · x)",
            font=("Arial", 8, "italic"),
            foreground="darkblue"
        )
        self.lbl_ecuacion_info.pack(anchor=tk.W, pady=(3, 2), padx=2)

        self.fig_mini, self.ax_mini = plt.subplots(figsize=(2.5, 1.4), dpi=100)
        self.fig_mini.tight_layout(pad=1.0)
        self.ax_mini.set_title("Paso vs Pearson", fontsize=8)
        self.ax_mini.set_xlabel("Pearson " + r"$\rho$", fontsize=7)
        self.ax_mini.set_ylabel("Paso", fontsize=7)
        self.ax_mini.tick_params(labelsize=6)
        self.ax_mini.grid(True, linestyle=':', alpha=0.7)

        self.canvas_mini = FigureCanvasTkAgg(self.fig_mini, master=pane_metrica.content_frame)
        self.canvas_mini.get_tk_widget().pack(fill=tk.BOTH, expand=True, pady=(4, 2))

        self.vars_param["geometria_ajuste"].trace_add("write", lambda *args: self.actualizar_vista_geometria())

        for var_key in ["adaptive_step_min", "adaptive_step_max", "geometria_ajuste",
                        "param_lineal_val", "param_exp_val", "param_poly_val", "param_log_val"]:
            if var_key in self.vars_param:
                self.vars_param[var_key].trace_add("write", self.actualizar_mini_grafico)

        self.actualizar_mini_grafico()

        # --- CAJÓN: LÍMITES DE GRÁFICOS ---
        pane_limites = CollapsiblePane(self.scrollable_frame, title="Límites de Gráficos", expanded=False, on_toggle=actualizar_scrollregion)
        pane_limites.pack(fill=tk.X, padx=5, pady=2)

        ttk.Label(pane_limites.content_frame, text="• Señal Cruda [RAW]", font=("Arial", 8, "bold")).pack(anchor=tk.W, pady=(2, 1))
        f_r2 = ttk.Frame(pane_limites.content_frame)
        f_r2.pack(fill=tk.X, pady=1)
        ttk.Label(f_r2, text="X Mín/Máx:", width=10, anchor="w").pack(side=tk.LEFT)
        ttk.Entry(f_r2, textvariable=self.vars_param["raw_limits_init"], width=8).pack(side=tk.LEFT, padx=2)
        ttk.Entry(f_r2, textvariable=self.vars_param["raw_limits_final"], width=8).pack(side=tk.LEFT, padx=2)

        f_r3 = ttk.Frame(pane_limites.content_frame)
        f_r3.pack(fill=tk.X, pady=1)
        ttk.Label(f_r3, text="Y Mín/Máx:", width=10, anchor="w").pack(side=tk.LEFT)
        ttk.Entry(f_r3, textvariable=self.vars_param["raw_y_limits_init"], width=8).pack(side=tk.LEFT, padx=2)
        ttk.Entry(f_r3, textvariable=self.vars_param["raw_y_limits_final"], width=8).pack(side=tk.LEFT, padx=2)

        ttk.Separator(pane_limites.content_frame, orient='horizontal').pack(fill=tk.X, pady=4)

        ttk.Label(pane_limites.content_frame, text="• Señal Corregida", font=("Arial", 8, "bold")).pack(anchor=tk.W, pady=(2, 1))
        f_c2 = ttk.Frame(pane_limites.content_frame)
        f_c2.pack(fill=tk.X, pady=1)
        ttk.Label(f_c2, text="X Mín/Máx:", width=10, anchor="w").pack(side=tk.LEFT)
        ttk.Entry(f_c2, textvariable=self.vars_param["rc_limits_init"], width=8).pack(side=tk.LEFT, padx=2)
        ttk.Entry(f_c2, textvariable=self.vars_param["rc_limits_final"], width=8).pack(side=tk.LEFT, padx=2)

        f_c3 = ttk.Frame(pane_limites.content_frame)
        f_c3.pack(fill=tk.X, pady=1)
        ttk.Label(f_c3, text="Y Mín/Máx:", width=10, anchor="w").pack(side=tk.LEFT)
        ttk.Entry(f_c3, textvariable=self.vars_param["range_y_limits_init"], width=8).pack(side=tk.LEFT, padx=2)
        ttk.Entry(f_c3, textvariable=self.vars_param["range_y_limits_final"], width=8).pack(side=tk.LEFT, padx=2)

        ttk.Checkbutton(
            pane_limites.content_frame,
            text="Mostrar rótulo (leyenda)",
            variable=self.var_mostrar_leyenda_rc,
            command=self.actualizar_limites_graficos
        ).pack(anchor=tk.W, pady=(2, 1))

        ttk.Separator(pane_limites.content_frame, orient='horizontal').pack(fill=tk.X, pady=4)

        ttk.Label(pane_limites.content_frame, text="• Coeficiente de Pearson", font=("Arial", 8, "bold")).pack(anchor=tk.W, pady=(2, 1))
        f_p2 = ttk.Frame(pane_limites.content_frame)
        f_p2.pack(fill=tk.X, pady=1)
        ttk.Label(f_p2, text="Y Mín/Máx:", width=10, anchor="w").pack(side=tk.LEFT)
        ttk.Entry(f_p2, textvariable=self.vars_param["pearson_y_limits_init"], width=8).pack(side=tk.LEFT, padx=2)
        ttk.Entry(f_p2, textvariable=self.vars_param["pearson_y_limits_final"], width=8).pack(side=tk.LEFT, padx=2)

        ttk.Separator(pane_limites.content_frame, orient='horizontal').pack(fill=tk.X, pady=4)

        ttk.Label(pane_limites.content_frame, text="• Pasos de Motor (A vs B)", font=("Arial", 8, "bold")).pack(anchor=tk.W, pady=(2, 1))
        f_a2 = ttk.Frame(pane_limites.content_frame)
        f_a2.pack(fill=tk.X, pady=1)
        ttk.Label(f_a2, text="A Mín/Máx:", width=10, anchor="w").pack(side=tk.LEFT)
        ttk.Entry(f_a2, textvariable=self.vars_param["axes_x_limits_init"], width=8).pack(side=tk.LEFT, padx=2)
        ttk.Entry(f_a2, textvariable=self.vars_param["axes_x_limits_final"], width=8).pack(side=tk.LEFT, padx=2)

        f_a3 = ttk.Frame(pane_limites.content_frame)
        f_a3.pack(fill=tk.X, pady=1)
        ttk.Label(f_a3, text="B Mín/Máx:", width=10, anchor="w").pack(side=tk.LEFT)
        ttk.Entry(f_a3, textvariable=self.vars_param["axes_y_limits_init"], width=8).pack(side=tk.LEFT, padx=2)
        ttk.Entry(f_a3, textvariable=self.vars_param["axes_y_limits_final"], width=8).pack(side=tk.LEFT, padx=2)

        ttk.Button(pane_limites.content_frame, text="🔄 Aplicar Todos los Límites", command=self.actualizar_limites_graficos).pack(fill=tk.X, pady=(8, 2))

        # --- CAJÓN: GUARDAR CONFIGURACIÓN ---
        pane_guardar = CollapsiblePane(self.scrollable_frame, title="Guardar Configuración", expanded=False, on_toggle=actualizar_scrollregion)
        pane_guardar.pack(fill=tk.X, padx=5, pady=2)

        ttk.Button(
            pane_guardar.content_frame,
            text="💾 Guardar Configuración",
            command=self.guardar_configuracion
        ).pack(fill=tk.X, pady=2)

        ttk.Separator(self.scrollable_frame, orient='horizontal').pack(fill=tk.X, padx=5, pady=6)

        # --- CAJÓN: CONTROL MANUAL ---
        pane_manual = CollapsiblePane(self.scrollable_frame, title="Control Manual de Motores", expanded=False, on_toggle=actualizar_scrollregion)
        pane_manual.pack(fill=tk.X, padx=5, pady=2)

        frame_arrows = ttk.Frame(pane_manual.content_frame)
        frame_arrows.pack(pady=5)

        ttk.Button(frame_arrows, text="ᐱ (B+)", width=6, command=lambda: self.mover_manual('X', 1)).grid(row=0, column=1, pady=2)
        ttk.Button(frame_arrows, text="< (A-)", width=6, command=lambda: self.mover_manual('Z', -1)).grid(row=1, column=0, padx=2)
        ttk.Button(frame_arrows, text="> (A+)", width=6, command=lambda: self.mover_manual('Z', 1)).grid(row=1, column=2, padx=2)
        ttk.Button(frame_arrows, text="ᐯ (B-)", width=6, command=lambda: self.mover_manual('X', -1)).grid(row=2, column=1, pady=2)

        frame_paso = ttk.Frame(pane_manual.content_frame)
        frame_paso.pack(pady=2, fill=tk.X)
        ttk.Label(frame_paso, text="Avance lineal tornillo (mm):").pack(side=tk.LEFT)
        self.var_paso_manual = tk.DoubleVar(master=pane_manual.content_frame)
        self.var_paso_manual.set(0.02)
        ttk.Entry(frame_paso, textvariable=self.var_paso_manual, width=8, justify=tk.CENTER).pack(side=tk.RIGHT)

        frame_mrad = ttk.Frame(pane_manual.content_frame)
        frame_mrad.pack(pady=2, fill=tk.X)
        ttk.Label(frame_mrad, text="Ángulo de montura (mrad):").pack(side=tk.LEFT)
        self.var_angulo_mrad = tk.DoubleVar(master=pane_manual.content_frame)
        self.var_angulo_mrad.set(0.5)
        ttk.Entry(frame_mrad, textvariable=self.var_angulo_mrad, width=8, justify=tk.CENTER).pack(side=tk.RIGHT)

        self.var_paso_manual.trace_add("write", self._sync_paso_mm_a_mrad)
        self.var_angulo_mrad.trace_add("write", self._sync_paso_mrad_a_mm)
        self._sync_paso_mm_a_mrad()

        # --- PANEL SEPARADO 1: MONITOREO ---
        pane_monitoreo = CollapsiblePane(self.scrollable_frame, title="Monitoreo Continuo", expanded=False, on_toggle=actualizar_scrollregion)
        pane_monitoreo.pack(fill=tk.X, padx=5, pady=2)

        ttk.Checkbutton(
            pane_monitoreo.content_frame,
            text="Borrar al iniciar",
            variable=self.var_borrar_medir
        ).pack(anchor=tk.W, padx=2, pady=(2, 4))

        self.btn_medir = ttk.Button(pane_monitoreo.content_frame, text="▶ Iniciar Monitoreo", command=self.iniciar_medicion_continua)
        self.btn_medir.pack(fill=tk.X, pady=2)

        self.btn_detener_medir = ttk.Button(pane_monitoreo.content_frame, text="⏹ Detener Monitoreo", command=self.detener_hardware, state=tk.DISABLED)
        self.btn_detener_medir.pack(fill=tk.X, pady=2)

        # --- PANEL SEPARADO 2: FASE 0 (ESPIRAL) ---
        pane_fase0 = CollapsiblePane(self.scrollable_frame, title="Fase 0 (Búsqueda de Señal)", expanded=False, on_toggle=actualizar_scrollregion)
        pane_fase0.pack(fill=tk.X, padx=5, pady=2)

        nombres_visibles_f0 = {
            "f0_fov_pasos": "Incremento Radial:",
            "f0_div_pasos": "Resolución Angular:",
            "f0_umbral": "Umbral de Fase 0:",
            "f0_max_nodos": "Nodos Máximos:"
        }
        for key in ["f0_fov_pasos", "f0_div_pasos", "f0_umbral", "f0_max_nodos"]:
            if key in self.vars_param:
                var = self.vars_param[key]
                row_f0 = ttk.Frame(pane_fase0.content_frame)
                row_f0.pack(fill=tk.X, pady=1)
                texto_etiqueta = nombres_visibles_f0.get(key, key + ":")
                ttk.Label(row_f0, text=texto_etiqueta, anchor="w").pack(side=tk.LEFT)
                ttk.Entry(row_f0, textvariable=var, width=12).pack(side=tk.RIGHT)

        self.var_f0_auto_fase1 = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            pane_fase0.content_frame,
            text="Iniciar Fase 1 al converger",
            variable=self.var_f0_auto_fase1
        ).pack(anchor=tk.W, padx=2, pady=(6, 2))

        ttk.Checkbutton(
            pane_fase0.content_frame,
            text="Borrar al iniciar",
            variable=self.var_borrar_f0
        ).pack(anchor=tk.W, padx=2, pady=(2, 4))

        self.btn_fase0 = ttk.Button(pane_fase0.content_frame, text="🌀 Iniciar Fase 0", command=self.iniciar_fase0)
        self.btn_fase0.pack(fill=tk.X, pady=(4, 2))

        self.btn_detener_f0 = ttk.Button(pane_fase0.content_frame, text="⏹ Detener Fase 0", command=self.detener_hardware, state=tk.DISABLED)
        self.btn_detener_f0.pack(fill=tk.X, pady=2)

        # --- PANEL SEPARADO 3: FASE 1 (ALINEACIÓN) ---
        pane_fase1 = CollapsiblePane(self.scrollable_frame, title="Fase 1 (Alineación Adaptativa)", expanded=False, on_toggle=actualizar_scrollregion)
        pane_fase1.pack(fill=tk.X, padx=5, pady=2)

        nombres_visibles_f1 = {
            "f1_umbral": "Umbral de Fase 1:",
            "max_iter_f1": "Iteraciones Máximas:"
        }
        for key in ["f1_umbral", "max_iter_f1"]:
            if key in self.vars_param:
                var = self.vars_param[key]
                row_f1 = ttk.Frame(pane_fase1.content_frame)
                row_f1.pack(fill=tk.X, pady=1)
                texto_etiqueta = nombres_visibles_f1.get(key, key + ":")
                ttk.Label(row_f1, text=texto_etiqueta, anchor="w").pack(side=tk.LEFT)
                ttk.Entry(row_f1, textvariable=var, width=12).pack(side=tk.RIGHT)

        ttk.Checkbutton(
            pane_fase1.content_frame,
            text="Borrar al iniciar",
            variable=self.var_borrar_f1
        ).pack(anchor=tk.W, padx=2, pady=(2, 4))

        self.btn_iniciar = ttk.Button(pane_fase1.content_frame, text="🎯 Iniciar Fase 1", command=self.iniciar_alineacion)
        self.btn_iniciar.pack(fill=tk.X, pady=(6, 2))

        self.btn_detener_f1 = ttk.Button(pane_fase1.content_frame, text="⏹ Detener Fase 1", command=self.detener_hardware, state=tk.DISABLED)
        self.btn_detener_f1.pack(fill=tk.X, pady=2)

        # --- SEPARADOR Y CAJÓN DESPLEGABLE: CONTROL DE TELECOVER ---
        ttk.Separator(self.scrollable_frame, orient='horizontal').pack(fill=tk.X, padx=5, pady=6)

        pane_telecover = CollapsiblePane(self.scrollable_frame, title="Control de Telecover", expanded=False, on_toggle=actualizar_scrollregion)
        pane_telecover.pack(fill=tk.X, padx=5, pady=2)

        # Botones de control de la plataforma (antes del gráfico del telecover)
        frame_tcv_plat = ttk.Frame(pane_telecover.content_frame)
        frame_tcv_plat.pack(fill=tk.X, pady=(0, 6))

        ttk.Button(
            frame_tcv_plat,
            text="Home Plataforma",
            command=lambda: self.enviar_comando_tcv("TCVHomeE")
        ).pack(fill=tk.X, pady=2)

        ttk.Button(
            frame_tcv_plat,
            text="Subir Plataforma",
            command=lambda: self.mover_plataforma_tcv("TCVArriba")
        ).pack(fill=tk.X, pady=2)

        ttk.Button(
            frame_tcv_plat,
            text="Bajar Plataforma",
            command=lambda: self.mover_plataforma_tcv("TCVAbajo")
        ).pack(fill=tk.X, pady=2)

        # Gráfico del Telecover
        self.canvas_tcv = tk.Canvas(
            pane_telecover.content_frame,
            width=160,
            height=160,
            bg="#ecf0f1",
            highlightthickness=1,
            highlightbackground="#bdc3c7"
        )
        self.canvas_tcv.pack(pady=(2, 6))

        # 4 botones de posición: Norte, Este, Sur, Oeste
        frame_tcv_dir = ttk.Frame(pane_telecover.content_frame)
        frame_tcv_dir.pack(pady=2)

        ttk.Button(frame_tcv_dir, text="Norte", width=7, command=lambda: self.enviar_comando_tcv("TCVNorte")).grid(row=0, column=1, pady=2)
        ttk.Button(frame_tcv_dir, text="Oeste", width=7, command=lambda: self.enviar_comando_tcv("TCVOeste")).grid(row=1, column=0, padx=2)
        ttk.Button(frame_tcv_dir, text="Este", width=7, command=lambda: self.enviar_comando_tcv("TCVEste")).grid(row=1, column=2, padx=2)
        ttk.Button(frame_tcv_dir, text="Sur", width=7, command=lambda: self.enviar_comando_tcv("TCVSur")).grid(row=2, column=1, pady=2)

        ttk.Separator(pane_telecover.content_frame, orient='horizontal').pack(fill=tk.X, pady=5)

        # Corriente oscura y retornos (según comandos del .ino)
        ttk.Button(
            pane_telecover.content_frame,
            text="Test de Corriente Oscura",
            command=lambda: self.enviar_comando_tcv("TCVCOI")
        ).pack(fill=tk.X, pady=2)

        ttk.Button(
            pane_telecover.content_frame,
            text="Retirar Obturador de C. Oscura",
            command=lambda: self.enviar_comando_tcv("TCVCOO")
        ).pack(fill=tk.X, pady=2)

        ttk.Button(
            pane_telecover.content_frame,
            text="Retorno Antihorario",
            command=lambda: self.enviar_comando_tcv("TCVHomeP")
        ).pack(fill=tk.X, pady=2)

        ttk.Button(
            pane_telecover.content_frame,
            text="Estado del Disco Rotativo",
            command=lambda: self.enviar_comando_tcv("TCVEstadoPlato")
        ).pack(fill=tk.X, pady=2)

        ttk.Separator(self.scrollable_frame, orient='horizontal').pack(fill=tk.X, padx=5, pady=6)

        # --- CAJÓN: ESTADO DEL SISTEMA ---
        pane_status = CollapsiblePane(self.scrollable_frame, title="Estado del Sistema", expanded=False, on_toggle=actualizar_scrollregion)
        pane_status.pack(fill=tk.X, padx=5, pady=2)

        self.lbl_estado = ttk.Label(pane_status.content_frame, text="Listo (Modo Simulación disponible)", foreground="blue", wraplength=290)
        self.lbl_estado.pack(pady=5, fill=tk.X)

        self.actualizar_vista_geometria()

        ttk.Separator(self.scrollable_frame, orient='horizontal').pack(fill=tk.X, padx=5, pady=6)

        pane_salir = ttk.Frame(self.scrollable_frame)
        pane_salir.pack(fill=tk.X, padx=5, pady=5)
        self.btn_salir = ttk.Button(pane_salir, text="🚪 Salir", command=self.salir_aplicacion)
        self.btn_salir.pack(fill=tk.X, pady=2)

    # =======================================================================
    # MÉTODOS DE CONTROL DE TELECOVER (USA EL MISMO PUERTO DE MOTOR)
    # =======================================================================

    def _cerrar_puerto_motor_compartido(self):
        """Libera el puerto motor compartido antes de que Fase 0, Fase 1 o Manual lo abran."""
        self.tcv_reading = False
        with self.motor_serial_lock:
            if self.motor_serial_port and self.motor_serial_port.is_open:
                try:
                    self.motor_serial_port.close()
                except Exception:
                    pass
            self.motor_serial_port = None

    def _asegurar_puerto_motor_tcv(self):
        """Abre el puerto motor configurado para enviar y escuchar respuestas del Telecover."""
        puerto = self.vars_hw["puerto_motor"].get().strip()
        baudrate = int(self.vars_hw["baudrate_motor"].get())

        with self.motor_serial_lock:
            if self.motor_serial_port and self.motor_serial_port.is_open:
                if self.motor_serial_port.port == puerto and self.motor_serial_port.baudrate == baudrate:
                    return self.motor_serial_port
                try:
                    self.motor_serial_port.close()
                except Exception:
                    pass

            self.motor_serial_port = serial.Serial(puerto, baudrate, timeout=0.2)
            time.sleep(0.2)

        if not self.tcv_reading:
            self.tcv_reading = True
            threading.Thread(target=self.leer_serial_tcv, daemon=True).start()

        return self.motor_serial_port

    def _escribir_comando_serie_tcv(self, cmd):
        ser = self._asegurar_puerto_motor_tcv()
        with self.motor_serial_lock:
            ser.write(f"{cmd}\n".encode("utf-8"))
            ser.flush()

    def mover_plataforma_tcv(self, cmd_objetivo):
        """Si no se hizo home del eje TCV, ejecuta TCVHomeE primero y luego cmd_objetivo."""
        if self.is_running:
            messagebox.showwarning("Ocupado", "Detenga el monitoreo o la rutina automática antes de mover la plataforma.")
            return

        if not self.var_modo_simulacion.get():
            try:
                self._asegurar_puerto_motor_tcv()
            except Exception as e:
                messagebox.showerror("Error Serial", f"No se pudo abrir el puerto motor para el Telecover:\n{e}")
                return

        threading.Thread(target=self._ejecutar_secuencia_plataforma_tcv, args=(cmd_objetivo,), daemon=True).start()

    def _ejecutar_secuencia_plataforma_tcv(self, cmd_objetivo):
        with self._tcv_seq_lock:
            accion_txt = "Subir Telecover" if cmd_objetivo == "TCVArriba" else "Bajar Telecover"

            if not self.tcv_platform_homed:
                self._tcv_home_event.clear()
                self.root.after(0, lambda a=accion_txt: self.lbl_estado.config(text=f"Sin home: enviando TCVHomeE antes de {a}..."))

                if self.var_modo_simulacion.get():
                    time.sleep(0.3)
                    for linea in ["TCVSHI", "TCVSHC"]:
                        self.procesar_respuesta_tcv(linea)
                        time.sleep(0.1)
                else:
                    try:
                        self._escribir_comando_serie_tcv("TCVHomeE")
                    except Exception as e:
                        self.root.after(0, lambda err=e: messagebox.showerror("Error Serial", f"Error enviando TCVHomeE:\n{err}"))
                        return

                    # Espera hasta 8 s por TCVSHC; si el firmware no emite TCVSHC, continúa igual para ejecutar el comando
                    if not self._tcv_home_event.wait(timeout=8.0):
                        self.tcv_platform_homed = True
                        self.root.after(0, lambda: self.lbl_estado.config(text="TCVHomeE enviado (sin TCVSHC explícito); continuando..."))
                        time.sleep(0.2)

            self.root.after(0, lambda a=accion_txt, c=cmd_objetivo: self.lbl_estado.config(text=f"Plataforma: {a} ({c})..."))

            if self.var_modo_simulacion.get():
                time.sleep(0.25)
                respuestas = {
                    "TCVArriba": ["TCVSS", "TCVSSS"],
                    "TCVAbajo": ["TCVSB", "TCVSABC"]
                }
                for linea in respuestas.get(cmd_objetivo, ["OK"]):
                    self.procesar_respuesta_tcv(linea)
                    time.sleep(0.1)
            else:
                try:
                    self._escribir_comando_serie_tcv(cmd_objetivo)
                    self.root.after(0, lambda a=accion_txt, c=cmd_objetivo: self.lbl_estado.config(text=f"Enviado {c} ({a})"))
                except Exception as e:
                    self.root.after(0, lambda c=cmd_objetivo, err=e: messagebox.showerror("Error Serial", f"Error enviando {c}:\n{err}"))

    def enviar_comando_tcv(self, cmd):
        if self.is_running:
            messagebox.showwarning("Ocupado", "Detenga el monitoreo o la rutina automática antes de mover el Telecover.")
            return

        if cmd == "TCVCOI":
            self.tcv_is_dark_current = True
        elif cmd in ["TCVNorte", "TCVEste", "TCVSur", "TCVOeste", "TCVCOO", "TCVHomeP", "TCVHomeE"]:
            self.tcv_is_dark_current = False

        if self.var_modo_simulacion.get():
            self.lbl_estado.config(text=f"[SIM] Telecover -> {cmd}")
            threading.Thread(target=self._simular_respuesta_tcv, args=(cmd,), daemon=True).start()
            return

        try:
            self._escribir_comando_serie_tcv(cmd)
            self.lbl_estado.config(text=f"Telecover -> {cmd} ({self.vars_hw['puerto_motor'].get()})")
        except Exception as e:
            messagebox.showerror("Error Serial", f"No se pudo enviar '{cmd}' por el puerto motor:\n{e}")

    def _simular_respuesta_tcv(self, cmd):
        time.sleep(0.3)
        respuestas = {
            "TCVHomeE": ["TCVSHI", "TCVSHC"],
            "TCVArriba": ["TCVSS", "TCVSSS"],
            "TCVAbajo": ["TCVSB", "TCVSABC"],
            "TCVNorte": ["TCVPHI", "TCVPHC", "TCVPPAH", "TCVPMF"],
            "TCVHomeP": ["TCVPHPI", "TCVPHPP", "TCVPHPC", "TCVPPAH", "TCVPMF"],
            "TCVCOI": ["TCVPMAB", "TCVPGA", "TCVPPAS", "TCVPMF"],
            "TCVCOO": ["TCVPMAB", "TCVPGA", "TCVPPAH", "TCVPMF"],
            "TCVEste": ["TCVPMSH", "TCVPMNE", "TCVPGH", "TCVPPAE", "TCVPMF"],
            "TCVSur": ["TCVPMHI", "TCVPMES", "TCVPGH", "TCVPPAS", "TCVPMF"],
            "TCVOeste": ["TCVPMHI", "TCVPMSO", "TCVPGH", "TCVPPAO", "TCVPMF"],
            "TCVEstadoPlato": ["POS= " + self.tcv_estado_actual]
        }
        for linea in respuestas.get(cmd, ["OK"]):
            self.procesar_respuesta_tcv(linea)
            time.sleep(0.15)

    def leer_serial_tcv(self):
        while self.tcv_reading and not self.is_running:
            linea = ""
            try:
                with self.motor_serial_lock:
                    ser = self.motor_serial_port
                    if not ser or not ser.is_open:
                        break
                    raw = ser.readline()
                if raw:
                    linea = raw.decode("utf-8", errors="ignore").strip()
            except Exception:
                break

            if linea:
                self.procesar_respuesta_tcv(linea)

        self.tcv_reading = False

    def procesar_respuesta_tcv(self, linea):
        if "TCVSHC" in linea:
            self.tcv_platform_homed = True
            self._tcv_home_event.set()
            self.root.after(0, lambda l=linea: self.lbl_estado.config(text=f"Plataforma TCV: Home completado ({l})"))
        elif "TCVSSS" in linea or "TCVSARC" in linea:
            self.root.after(0, lambda l=linea: self.lbl_estado.config(text=f"Plataforma TCV: ARRIBA ({l})"))
        elif "TCVSABC" in linea:
            self.root.after(0, lambda l=linea: self.lbl_estado.config(text=f"Plataforma TCV: ABAJO ({l})"))
        elif any(x in linea for x in ["TCVPPAH", "TCVPHC", "TCVPHPC", "TCVPHNN"]):
            self.tcv_is_dark_current = False
            self.root.after(0, self.dibujar_estado_telecover, "N")
            self.root.after(0, lambda l=linea: self.lbl_estado.config(text=f"Telecover: NORTE ({l})"))
        elif "TCVPPAE" in linea:
            self.root.after(0, self.dibujar_estado_telecover, "E")
            self.root.after(0, lambda l=linea: self.lbl_estado.config(text=f"Telecover: ESTE ({l})"))
        elif "TCVPPAS" in linea:
            if self.tcv_is_dark_current:
                self.root.after(0, self.dibujar_estado_telecover, "CO")
                self.root.after(0, lambda l=linea: self.lbl_estado.config(text=f"Telecover: CORRIENTE OSCURA ({l})"))
            else:
                self.root.after(0, self.dibujar_estado_telecover, "S")
                self.root.after(0, lambda l=linea: self.lbl_estado.config(text=f"Telecover: SUR ({l})"))
        elif "TCVPPAO" in linea:
            self.root.after(0, self.dibujar_estado_telecover, "O")
            self.root.after(0, lambda l=linea: self.lbl_estado.config(text=f"Telecover: OESTE ({l})"))
        elif "TCVPETO" in linea:
            self.root.after(0, lambda: self.lbl_estado.config(text="⚠️ Telecover: Timeout de plato (TCVPETO)"))
        elif linea.startswith("TCV") or linea.startswith("POS="):
            self.root.after(0, lambda l=linea: self.lbl_estado.config(text=f"Telecover <- {l}"))

    def dibujar_estado_telecover(self, estado):
        self.tcv_estado_actual = estado
        self.canvas_tcv.delete("all")

        # Disco base gris oscuro
        self.canvas_tcv.create_oval(10, 10, 150, 150, fill="#34495e", outline="#2c3e50", width=2)

        # En Tkinter, 0° está a las 3 en punto; ángulos antihorarios
        if estado == "N":
            self.canvas_tcv.create_arc(10, 10, 150, 150, start=45, extent=90, fill="#ffffff", outline="#2c3e50", style=tk.PIESLICE)
        elif estado == "E":
            self.canvas_tcv.create_arc(10, 10, 150, 150, start=315, extent=90, fill="#ffffff", outline="#2c3e50", style=tk.PIESLICE)
        elif estado == "S":
            self.canvas_tcv.create_arc(10, 10, 150, 150, start=225, extent=90, fill="#ffffff", outline="#2c3e50", style=tk.PIESLICE)
        elif estado == "O":
            self.canvas_tcv.create_arc(10, 10, 150, 150, start=135, extent=90, fill="#ffffff", outline="#2c3e50", style=tk.PIESLICE)
        elif estado == "CO":
            self.canvas_tcv.create_text(80, 80, text="CORRIENTE\nOSCURA", fill="white", font=("Arial", 9, "bold"), justify=tk.CENTER)
        else:
            self.canvas_tcv.create_text(80, 80, text="ESPERANDO\nPOSICIÓN", fill="white", font=("Arial", 8), justify=tk.CENTER)

    # =======================================================================
    # MÉTODOS DE GRÁFICOS, FASE 0, FASE 1 Y MONITOREO LIDAR
    # =======================================================================

    def actualizar_mini_grafico(self, *args):
        if not hasattr(self, 'ax_mini'):
            return
        try:
            rho_vals = np.linspace(0.2, 1.0, 100)
            paso_vals = [self.obtener_paso_adaptativo(r) for r in rho_vals]

            self.ax_mini.clear()
            self.ax_mini.set_title("Paso vs Pearson", fontsize=8)
            self.ax_mini.set_xlabel("Pearson " + r"$\rho$", fontsize=7)
            self.ax_mini.set_ylabel("Paso", fontsize=7)
            self.ax_mini.tick_params(labelsize=6)
            self.ax_mini.grid(True, linestyle=':', alpha=0.7)

            self.ax_mini.plot(rho_vals, paso_vals, color='darkorange', linewidth=1.5)

            p_min = self.vars_param["adaptive_step_min"].get()
            p_max = self.vars_param["adaptive_step_max"].get()

            if p_min < p_max:
                margen = (p_max - p_min) * 0.05
                self.ax_mini.set_ylim(p_min - margen, p_max + margen)
            else:
                self.ax_mini.set_ylim(p_min - 0.001, p_max + 0.001)

            self.ax_mini.set_xlim(0.2, 1.0)
            self.fig_mini.tight_layout()
            self.canvas_mini.draw()
        except Exception as e:
            print(f"Error actualizando mini gráfico: {e}")

    def actualizar_vista_geometria(self):
        geom = self.vars_param["geometria_ajuste"].get()
        if hasattr(self, 'entry_val_clave'):
            self.entry_val_clave.pack_forget()

        if geom == "Lineal":
            self.lbl_val_clave.config(text="Pendiente (m):")
            self.entry_val_clave = ttk.Entry(self.row_val_clave, textvariable=self.vars_param["param_lineal_val"], width=12)
            self.lbl_ecuacion_info.config(text="Ecuación: y = m · x + b")
        elif geom == "Exponencial":
            self.lbl_val_clave.config(text="Factor Exp (a):")
            self.entry_val_clave = ttk.Entry(self.row_val_clave, textvariable=self.vars_param["param_exp_val"], width=12)
            self.lbl_ecuacion_info.config(text="Ecuación: y = a · e^(b · x)")
        elif geom == "Polinómico":
            self.lbl_val_clave.config(text="Grado / Coef (n):")
            self.entry_val_clave = ttk.Entry(self.row_val_clave, textvariable=self.vars_param["param_poly_val"], width=12)
            self.lbl_ecuacion_info.config(text="Ecuación: y = a_n · x^n + ... + a_0")
        elif geom == "Logarítmico":
            self.lbl_val_clave.config(text="Factor Log (a):")
            self.entry_val_clave = ttk.Entry(self.row_val_clave, textvariable=self.vars_param["param_log_val"], width=12)
            self.lbl_ecuacion_info.config(text="Ecuación: y = a · ln(x) + b")

        if hasattr(self, 'entry_val_clave'):
            self.entry_val_clave.pack(side=tk.RIGHT)
            self.entry_val_clave.bind("<KeyRelease>", lambda e: self.actualizar_mini_grafico())

        self.actualizar_mini_grafico()

    def inicializar_figuras(self):
        panel_derecho = ttk.Frame(self.root)
        panel_derecho.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=5, pady=5)

        frame_top_header = ttk.Frame(panel_derecho)
        frame_top_header.pack(side=tk.TOP, fill=tk.X, padx=5, pady=(0, 5))

        frame_panel_rho = ttk.LabelFrame(frame_top_header, text="Estado de Alineación y Coeficiente de Pearson", padding=(5, 5))
        frame_panel_rho.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))

        self.lbl_rho_panel = ttk.Label(
            frame_panel_rho,
            text="Iteración: --   Pearson actual: --   Pearson más alto: --",
            font=("Arial", 10, "bold"),
            foreground="darkorange",
            anchor="center"
        )
        self.lbl_rho_panel.pack(fill=tk.BOTH, expand=True, pady=2)

        frame_logos = ttk.Frame(frame_top_header)
        frame_logos.pack(side=tk.RIGHT, fill=tk.Y, padx=0)
        self.cargar_y_mostrar_logos(frame_logos)

        self.fig, ((self.ax_raw, self.ax_range), (self.ax_pearson, self.ax_axes)) = plt.subplots(2, 2, figsize=(14.5, 6.8))
        self.fig.tight_layout(pad=3.5, h_pad=4.5, w_pad=4.0)
        self.fig.subplots_adjust(left=0.08, right=0.96, bottom=0.08, top=0.92)

        self.ax_raw.set_title("Señal Lidar Cruda [RAW]", fontsize=10)
        self.ax_raw.set_xlabel("Altura [m]", fontsize=8)
        self.ax_raw.set_ylabel("Señal Raw [mV]", fontsize=8)
        self.ax_raw.grid(True, linestyle=':', alpha=0.7)

        self.ax_range.set_title("Señal Corregida en Rango", fontsize=10)
        self.ax_range.set_xlabel("Altura [m]", fontsize=8)
        self.ax_range.set_ylabel(r"$\text{Signal} \cdot r^2$", fontsize=8)
        self.ax_range.grid(True, linestyle=':', alpha=0.7)

        self.ax_pearson.set_title("Evolución de Pearson", fontsize=10)
        self.ax_pearson.set_xlabel("Ciclo de Medición", fontsize=8)
        self.ax_pearson.set_ylabel("Pearson (ρ)", fontsize=8)
        self.ax_pearson.grid(True, linestyle=':', alpha=0.7)

        self.ax_axes.set_title("Pasos de Motor (A vs B)", fontsize=10)
        self.ax_axes.set_ylabel("Eje B (Vertical)", fontsize=8)
        self.ax_axes.set_xlabel("Eje A (Horizontal)", fontsize=8)
        self.ax_axes.grid(True, linestyle=':', alpha=0.7)

        self.canvas_plot = FigureCanvasTkAgg(self.fig, master=panel_derecho)
        self.canvas_plot.draw()
        self.canvas_plot.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def actualizar_limites_graficos(self):
        try:
            self.ax_raw.set_xlim(self.vars_param["raw_limits_init"].get(), self.vars_param["raw_limits_final"].get())
            self.ax_raw.set_ylim(self.vars_param["raw_y_limits_init"].get(), self.vars_param["raw_y_limits_final"].get())

            self.ax_range.set_xlim(self.vars_param["rc_limits_init"].get(), self.vars_param["rc_limits_final"].get())
            self.ax_range.set_ylim(self.vars_param["range_y_limits_init"].get(), self.vars_param["range_y_limits_final"].get())

            legend = self.ax_range.get_legend()
            if legend:
                legend.set_visible(self.var_mostrar_leyenda_rc.get())
                self.canvas_plot.draw()

            self.ax_pearson.set_ylim(self.vars_param["pearson_y_limits_init"].get(), self.vars_param["pearson_y_limits_final"].get())

            self.ax_axes.set_xlim(self.vars_param["axes_x_limits_init"].get(), self.vars_param["axes_x_limits_final"].get())
            self.ax_axes.set_ylim(self.vars_param["axes_y_limits_init"].get(), self.vars_param["axes_y_limits_final"].get())

            self.canvas_plot.draw()
            self.lbl_estado.config(text="Límites y opciones de los gráficos actualizados correctamente.")
        except Exception as e:
            messagebox.showerror("Error", f"Valores de límites inválidos: {e}")

    def mover_manual(self, eje, direccion):
        paso = self.var_paso_manual.get() * direccion

        if eje == 'X':
            self.sim_motor_x += paso
        elif eje == 'Z':
            self.sim_motor_z += paso

        if self.var_modo_simulacion.get():
            self.lbl_estado.config(text=f"[SIM] Motor movido: {eje} {paso:+.5f} (Pos X:{self.sim_motor_x:.4f}, Z:{self.sim_motor_z:.4f})")
        else:
            try:
                self._cerrar_puerto_motor_compartido()
                feed_rate = self.vars_param["feed_rate"].get()
                puerto = self.vars_hw["puerto_motor"].get()
                baudrate = self.vars_hw["baudrate_motor"].get()
                comando = f"G91 G1 {eje}{paso:.5f} F{feed_rate}\n"

                with serial.Serial(port=puerto, baudrate=baudrate, timeout=1) as grbl:
                    grbl.write(b'$X\n')
                    time.sleep(0.1)
                    grbl.write(comando.encode('ascii'))
                    time.sleep(0.2)

                self.lbl_estado.config(text=f"Motor movido: {eje} {paso:+.5f} | Pos X:{self.sim_motor_x:.4f}, Z:{self.sim_motor_z:.4f}")
            except Exception as e:
                messagebox.showerror("Error Serial", f"No se pudo comunicar con el controlador del motor.\nDetalle: {e}")

        ciclo_actual = self.historial_iteraciones[-1] if self.historial_iteraciones else 0
        rho_actual = self.historial_rho[-1] if self.historial_rho else 0.0

        self.actualizar_graficos_alineacion(
            self.ultima_senal_mv,
            ciclo_actual,
            rho_actual,
            self.ultimo_signal_proc,
            self.sim_motor_z,
            self.sim_motor_x
        )

    def actualizar_graficos(self, senal_mv, ciclo, rho, signal_proc):
        self.ultima_senal_mv = senal_mv
        self.ultimo_signal_proc = signal_proc

        if ciclo in self.historial_iteraciones:
            idx = self.historial_iteraciones.index(ciclo)
            self.historial_rho[idx] = rho
        elif ciclo > 0:
            self.historial_iteraciones.append(ciclo)
            self.historial_rho.append(rho)

        if not hasattr(self, 'max_rho') or len(self.historial_rho) == 1:
            self.max_rho = rho
        elif len(self.historial_rho) > 1:
            self.max_rho = max(self.max_rho, rho)

        if hasattr(self, 'lbl_rho_panel'):
            self.lbl_rho_panel.config(
                text=f"Iteración: {ciclo}   Pearson actual: {rho:.4f}   Pearson más alto: {self.max_rho:.4f}"
            )

        if senal_mv is not None and len(senal_mv) > 1010:
            altura_raw = np.arange(len(senal_mv)) * 7.5
            self.ax_raw.clear()
            self.ax_raw.set_title("Señal Lidar Cruda [RAW]", fontsize=10)
            self.ax_raw.grid(True, linestyle=':', alpha=0.7)
            self.ax_raw.axhline(0, color='gray', linestyle='--', linewidth=0.8)
            self.ax_raw.plot(altura_raw, senal_mv, color='blue', linewidth=1)

            self.ax_raw.set_xlim(self.vars_param["raw_limits_init"].get(), self.vars_param["raw_limits_final"].get())
            self.ax_raw.set_ylim(self.vars_param["raw_y_limits_init"].get(), self.vars_param["raw_y_limits_final"].get())

        self.ax_range.clear()
        self.ax_range.set_title("Señal Corregida en Rango y Ajuste", fontsize=10)
        self.ax_range.grid(True, linestyle=':', alpha=0.7)

        if signal_proc is not None and len(signal_proc.rc_signal) > 0:
            altura_recortada = signal_proc.range
            sig_rc_lineal = np.array(signal_proc.rc_signal)

            eps = 1e-10
            sig_rc_limpia = np.where((sig_rc_lineal <= 0) | (np.isnan(sig_rc_lineal)), eps, sig_rc_lineal)

            with np.errstate(divide='ignore', invalid='ignore'):
                sig_rc_plot = np.log(sig_rc_limpia)

            self.ax_range.plot(altura_recortada, sig_rc_plot, color='green', linewidth=1.5, label='Corregida en Rango')

            if len(signal_proc.pr2_mol) > 0 and signal_proc.adj_factor > 0:
                mol_prof_ajustado = signal_proc.adj_factor * np.array(signal_proc.pr2_mol)

                if len(mol_prof_ajustado) != len(altura_recortada):
                    min_len = min(len(mol_prof_ajustado), len(altura_recortada))
                    mol_prof_ajustado = mol_prof_ajustado[:min_len]
                    altura_recortada = altura_recortada[:min_len]

                mol_prof_limpio = np.where((mol_prof_ajustado <= 0) | (np.isnan(mol_prof_ajustado)), eps, mol_prof_ajustado)
                with np.errstate(divide='ignore', invalid='ignore'):
                    mol_prof_log = np.log(mol_prof_limpio)
                self.ax_range.plot(altura_recortada, mol_prof_log, color='black', linewidth=1.2, linestyle='--', label='fitteo Molecular')

        self.ax_range.set_xlim(self.vars_param["rc_limits_init"].get(), self.vars_param["rc_limits_final"].get())
        self.ax_range.set_ylim(self.vars_param["range_y_limits_init"].get(), self.vars_param["range_y_limits_final"].get())
        self.ax_range.axvspan(self.vars_param["fit_init"].get(), self.vars_param["fit_final"].get(), color='red', alpha=0.15, label='Rayleigh Fit')

        legend = self.ax_range.legend(loc='lower left', fontsize=7)
        if legend:
            legend.set_visible(self.var_mostrar_leyenda_rc.get())

        self.ax_pearson.clear()
        self.ax_pearson.set_title("Evolución del Coeficiente de Pearson", fontsize=10)
        self.ax_pearson.grid(True, linestyle=':', alpha=0.7)
        self.ax_pearson.axhline(0, color='black', linestyle='-', linewidth=0.8)
        self.ax_pearson.plot(self.historial_iteraciones, self.historial_rho, marker='o', color='darkorange', linestyle='-', markersize=4, linewidth=1.5)

        self.ax_pearson.set_ylim(self.vars_param["pearson_y_limits_init"].get(), self.vars_param["pearson_y_limits_final"].get())

        modo_txt = "[SIMULACIÓN] " if self.var_modo_simulacion.get() else ""
        self.lbl_estado.config(text=f"{modo_txt}Ciclo {ciclo} | ρ actual: {rho:.4f}")

    def iniciar_medicion_continua(self):
        self.btn_medir.config(state=tk.DISABLED)
        self.btn_iniciar.config(state=tk.DISABLED)
        self.btn_fase0.config(state=tk.DISABLED)
        self.btn_detener_medir.config(state=tk.NORMAL)
        self.btn_detener_f0.config(state=tk.DISABLED)
        self.btn_detener_f1.config(state=tk.DISABLED)

        self.is_running = True

        if self.var_borrar_medir.get():
            self.historial_iteraciones.clear()
            self.historial_rho.clear()
            self.max_rho = -1.0
            self.historial_z.clear()
            self.historial_x_motor.clear()

        self.worker_thread = threading.Thread(target=self.rutina_medicion_continua, daemon=True)
        self.worker_thread.start()

    def detener_hardware(self):
        self.is_running = False
        self.lbl_estado.config(text="Deteniendo proceso...")

    def generar_senal_simulada(self, n_bins=5000, x_pos=0.0, z_pos=0.0):
        hardware_scale = 0.0248
        x_phys = x_pos / hardware_scale
        z_phys = z_pos / hardware_scale

        r = np.arange(1, n_bins + 1) * 7.5

        distancia_motor = np.sqrt(x_phys**2 + z_phys**2)
        factor_acoplamiento = max(0.05, np.exp(-(distancia_motor**2) / 1.5))

        ancho_overlap = max(30.0, 120.0 - distancia_motor * 10.0)
        overlap = np.tanh(r / ancho_overlap)

        atmosfera = (8.0e4 / (r + 30.0)) * np.exp(-r / 7000.0)
        senal_base = atmosfera * overlap * factor_acoplamiento

        fondo_continuo = 5.0 + (2.0 * factor_acoplamiento)
        ruido = np.random.normal(0, 0.15, n_bins)

        senal_mv = senal_base + fondo_continuo + ruido
        return np.clip(senal_mv, 1.0, 100.0)

    def calcular_rho_simulado(self, x_pos, z_pos):
        hardware_scale = 0.0248
        x_phys = x_pos / hardware_scale
        z_phys = z_pos / hardware_scale

        distancia_sq = x_phys**2 + z_phys**2
        rho = 0.99 * np.exp(-distancia_sq / 1.5) + np.random.normal(0, 0.005)
        return float(np.clip(rho, -1.0, 1.0))

    def rutina_medicion_continua(self):
        es_simulacion = self.var_modo_simulacion.get()

        try:
            ciclo = (self.historial_iteraciones[-1] + 1) if (self.historial_iteraciones and not self.var_borrar_medir.get()) else 1
            while self.is_running:
                laser, licel = None, None
                licel_operativo = True
                senal_mv = None

                try:
                    if es_simulacion:
                        if ciclo == 1:
                            self.root.after(0, lambda: self.lbl_estado.config(text="Iniciando simulador LIDAR..."))
                            time.sleep(0.5)
                        signal_proc = lidarSignal()
                        requested_bins = self.vars_param["bin_long"].get() + max(0, self.vars_param["bin_offset"].get())
                        senal_mv = self.generar_senal_simulada(n_bins=requested_bins, x_pos=self.sim_motor_x, z_pos=self.sim_motor_z)
                    else:
                        self.root.after(0, lambda: self.lbl_estado.config(text=f"Conectando hardware (Ciclo {ciclo})..."))
                        laser = laserController(port=str(self.vars_hw["puerto_laser"].get()), baudrate=int(self.vars_hw["baudrate_laser"].get()))
                        licel = licelController()
                        signal_proc = lidarSignal()

                        laser.connect()
                        laser.startLaser()

                        try:
                            licel.openConnection(self.vars_hw["licel_ip"].get(), self.vars_hw["licel_puerto"].get())
                            canal_licel = self.vars_hw["licel_canal"].get()
                            licel.selectTR(canal_licel)
                            licel.setInputRange(ls.MILLIVOLT500)
                            licel.setThresholdMode(ls.THRESHOLD_LOW)

                            shots_delay = (self.vars_param["shots_promedio"].get() / 30.0) * 1000
                            licel.shots_delay = shots_delay
                            requested_bins = self.vars_param["bin_long"].get() + max(0, self.vars_param["bin_offset"].get())

                            licel.clearMemory()
                            time.sleep(0.05)
                            licel.startAcquisition()
                            time.sleep(shots_delay / 1000.0)
                            licel.stopAcquisition()

                            senal_mv = licel.getAnalogSignalmV(tr=canal_licel, bins=requested_bins, memory="A", inputrange=ls.MILLIVOLT500)
                        except Exception:
                            licel_operativo = False
                            self.root.after(0, lambda c=ciclo: self.lbl_estado.config(
                                text=f"⚠️ Licel no responde. Modo manual habilitado (Ciclo {c})."
                            ))
                            requested_bins = self.vars_param["bin_long"].get() + max(0, self.vars_param["bin_offset"].get())
                            senal_mv = np.zeros(requested_bins)

                    factor = 0.0
                    if senal_mv is not None and licel_operativo and not (np.max(senal_mv) == 0.0 and np.min(senal_mv) == 0.0):
                        signal_proc.loadSignal(senal_mv)
                        signal_proc.offsetCorrection(self.vars_param["bin_offset"].get())
                        signal_proc.rangeCorrection(threshold_meters=self.vars_param["bias_init"].get())
                        signal_proc.smoothSignal(level=self.vars_param["smooth_level"].get())
                        signal_proc.molecularProfile(
                            wavelength=self.vars_param["wavelength"].get(),
                            masl=self.vars_param["masl"].get(),
                            surface_temperature=self.vars_param["temperature"].get(),
                            surface_pressure=self.vars_param["pressure"].get()
                        )
                        signal_proc.rayleighFit(self.vars_param["fit_init"].get(), self.vars_param["fit_final"].get())
                        signal_proc.fit_init = self.vars_param["corr_range_init"].get()
                        signal_proc.fit_final = self.vars_param["corr_range_final"].get()
                        signal_proc.overlapFitting()

                        if es_simulacion:
                            factor = self.calcular_rho_simulado(self.sim_motor_x, self.sim_motor_z)
                        else:
                            factor = signal_proc.alignment_factor if not np.isnan(signal_proc.alignment_factor) else 0.0

                    self.root.after(0, lambda s=senal_mv, c=ciclo, f=factor, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, c, f, sp, z, x))
                    ciclo += 1

                finally:
                    if not es_simulacion:
                        try:
                            if laser:
                                laser.stopLaser()
                                laser.disconnect()
                            if licel and licel_operativo:
                                licel.closeConnection()
                        except Exception:
                            pass

                pausa_segundos = self.vars_param["period_time"].get() if not es_simulacion else 1.0
                for _ in range(int(pausa_segundos * 10)):
                    if not self.is_running:
                        break
                    time.sleep(0.1)

        except Exception as e:
            self.root.after(0, lambda e=e: messagebox.showerror("Error", str(e)))
        finally:
            self.is_running = False
            self.root.after(0, lambda: self.btn_medir.config(state=tk.NORMAL))
            self.root.after(0, lambda: self.btn_iniciar.config(state=tk.NORMAL))
            self.root.after(0, lambda: self.btn_fase0.config(state=tk.NORMAL))
            self.root.after(0, lambda: self.btn_detener_medir.config(state=tk.DISABLED))
            self.root.after(0, lambda: self.btn_detener_f0.config(state=tk.DISABLED))
            self.root.after(0, lambda: self.btn_detener_f1.config(state=tk.DISABLED))
            self.root.after(0, lambda: self.lbl_estado.config(text="Monitoreo detenido."))

    def obtener_paso_adaptativo(self, rho):
        rho_val = max(0.0, min(float(rho), 1.0))
        paso_max = self.vars_param["adaptive_step_max"].get()
        paso_min = self.vars_param["adaptive_step_min"].get()
        geom = self.vars_param["geometria_ajuste"].get()

        try:
            if geom == "Lineal":
                m = self.vars_param["param_lineal_val"].get()
                factor = min(max(rho_val * abs(m) if abs(m) > 0 else rho_val, 0.0), 1.0)
                paso = paso_max - (paso_max - paso_min) * factor

            elif geom == "Exponencial":
                a = self.vars_param["param_exp_val"].get()
                rate = abs(a) if abs(a) > 0 else 1.0
                paso = paso_min + (paso_max - paso_min) * math.exp(-rate * rho_val)

            elif geom == "Polinómico":
                n = self.vars_param["param_poly_val"].get()
                deg = max(0.1, abs(n))
                paso = paso_min + (paso_max - paso_min) * (1.0 - (rho_val ** deg))

            elif geom == "Logarítmico":
                a = self.vars_param["param_log_val"].get()
                scale = abs(a) if abs(a) > 0 else 1.0
                denominator = math.log(1.0 + scale * 1.0)

                if denominator > 1e-6:
                    factor_log = math.log(1.0 + scale * rho_val) / denominator
                else:
                    factor_log = rho_val

                paso = paso_max - (paso_max - paso_min) * min(max(factor_log, 0.0), 1.0)

            else:
                paso = paso_min + (paso_max - paso_min) * math.exp(-5.0 * rho_val)

        except Exception:
            paso = paso_min + (paso_max - paso_min) * math.exp(-5.0 * rho_val)

        return float(max(paso_min, min(paso, paso_max)))

    def iniciar_fase0(self):
        self._cerrar_puerto_motor_compartido()
        self.btn_medir.config(state=tk.DISABLED)
        self.btn_iniciar.config(state=tk.DISABLED)
        self.btn_fase0.config(state=tk.DISABLED)
        self.btn_detener_medir.config(state=tk.DISABLED)
        self.btn_detener_f0.config(state=tk.NORMAL)
        self.btn_detener_f1.config(state=tk.DISABLED)

        self.is_running = True

        if self.var_borrar_f0.get():
            self.historial_iteraciones.clear()
            self.historial_rho.clear()
            self.max_rho = -1.0
            self.historial_z.clear()
            self.historial_x_motor.clear()

        self.worker_thread = threading.Thread(target=self.rutina_fase0, daemon=True)
        self.worker_thread.start()

    def rutina_fase0(self):
        es_simulacion = self.var_modo_simulacion.get()
        laser, licel, grbl = None, None, None
        auto_iniciar_f1 = False
        best_rho = -1.0
        try:
            feed_rate = self.vars_param["feed_rate"].get()
            bin_long_trance = self.vars_param["bin_long"].get()
            OFFSET_BINS = self.vars_param["bin_offset"].get()
            requested_bins = bin_long_trance + max(0, OFFSET_BINS)

            umbral_fase0 = self.vars_param["f0_umbral"].get()
            fov_pasos = self.vars_param["f0_fov_pasos"].get()
            div_pasos = self.vars_param["f0_div_pasos"].get()
            max_nodos = self.vars_param["f0_max_nodos"].get()

            self.root.after(0, lambda: self.lbl_estado.config(text="Iniciando Fase 0 (Búsqueda Espiral Arquímedes)..."))

            signal_proc = lidarSignal()
            if not es_simulacion:
                laser = laserController(port=str(self.vars_hw["puerto_laser"].get()), baudrate=int(self.vars_hw["baudrate_laser"].get()))
                licel = licelController()
                grbl = serial.Serial(port=self.vars_hw["puerto_motor"].get(), baudrate=self.vars_hw["baudrate_motor"].get(), timeout=1)

                laser.connect()
                licel.openConnection(self.vars_hw["licel_ip"].get(), self.vars_hw["licel_puerto"].get())
                laser.startLaser()

                canal_licel = self.vars_hw["licel_canal"].get()
                licel.selectTR(canal_licel)
                licel.setInputRange(ls.MILLIVOLT500)
                licel.setThresholdMode(ls.THRESHOLD_LOW)
                grbl.write(b'$X\n')
                time.sleep(0.5)
                grbl.write(f"F{feed_rate}\n".encode('ascii'))
                time.sleep(0.5)

            def medir_y_procesar(ciclo_idx):
                if es_simulacion:
                    senal_mv = self.generar_senal_simulada(n_bins=requested_bins, x_pos=self.sim_motor_x, z_pos=self.sim_motor_z)
                    time.sleep(0.2)

                    signal_proc.loadSignal(senal_mv)
                    signal_proc.offsetCorrection(OFFSET_BINS)
                    signal_proc.rangeCorrection(threshold_meters=self.vars_param["bias_init"].get())
                    signal_proc.smoothSignal(level=self.vars_param["smooth_level"].get())
                    signal_proc.molecularProfile(
                        wavelength=self.vars_param["wavelength"].get(),
                        masl=self.vars_param["masl"].get(),
                        surface_temperature=self.vars_param["temperature"].get(),
                        surface_pressure=self.vars_param["pressure"].get()
                    )
                    signal_proc.rayleighFit(self.vars_param["fit_init"].get(), self.vars_param["fit_final"].get())
                    signal_proc.fit_init = self.vars_param["corr_range_init"].get()
                    signal_proc.fit_final = self.vars_param["corr_range_final"].get()
                    signal_proc.overlapFitting()

                    factor = self.calcular_rho_simulado(self.sim_motor_x, self.sim_motor_z)
                    return senal_mv, float(np.clip(factor, -1.0, 1.0))
                else:
                    shots_delay = (self.vars_param["shots_promedio"].get() / 30.0) * 1000
                    licel.shots_delay = shots_delay

                    licel.clearMemory()
                    time.sleep(0.05)
                    licel.startAcquisition()
                    time.sleep(shots_delay / 1000.0)
                    licel.stopAcquisition()

                    senal_mv = licel.getAnalogSignalmV(tr=self.vars_hw["licel_canal"].get(), bins=requested_bins, memory="A", inputrange=ls.MILLIVOLT500)
                    if senal_mv is None or (np.max(senal_mv) == 0.0 and np.min(senal_mv) == 0.0):
                        return senal_mv, 0.0

                    signal_proc.loadSignal(senal_mv)
                    signal_proc.offsetCorrection(OFFSET_BINS)
                    signal_proc.rangeCorrection(threshold_meters=self.vars_param["bias_init"].get())
                    signal_proc.smoothSignal(level=self.vars_param["smooth_level"].get())
                    signal_proc.molecularProfile(
                        wavelength=self.vars_param["wavelength"].get(),
                        masl=self.vars_param["masl"].get(),
                        surface_temperature=self.vars_param["temperature"].get(),
                        surface_pressure=self.vars_param["pressure"].get()
                    )
                    signal_proc.rayleighFit(self.vars_param["fit_init"].get(), self.vars_param["fit_final"].get())
                    signal_proc.fit_init = self.vars_param["corr_range_init"].get()
                    signal_proc.fit_final = self.vars_param["corr_range_final"].get()
                    signal_proc.overlapFitting()
                    factor = signal_proc.alignment_factor if not np.isnan(signal_proc.alignment_factor) else 0.0
                    return senal_mv, factor

            delta_r_vuelta = 0.7 * fov_pasos
            b = delta_r_vuelta / (2.0 * math.pi)
            theta_m = 0.0
            r_m = 0.0

            z_centro = self.sim_motor_z
            x_centro = self.sim_motor_x
            z_m_actual, x_m_actual = z_centro, x_centro

            paso_global = (self.historial_iteraciones[-1] + 1) if (self.historial_iteraciones and not self.var_borrar_f0.get()) else 0
            best_rho = max(self.historial_rho) if (self.historial_rho and not self.var_borrar_f0.get()) else -1.0

            senal_cruda, rho_actual = medir_y_procesar(paso_global)
            if rho_actual > best_rho:
                best_rho = rho_actual

            self.root.after(0, lambda s=senal_cruda, pg=paso_global, r=rho_actual, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, pg, r, sp, z, x))

            if rho_actual >= umbral_fase0:
                if self.var_f0_auto_fase1.get():
                    auto_iniciar_f1 = True
                self.root.after(0, lambda r=rho_actual, br=best_rho: self.lbl_estado.config(text=f"¡Fase 0 completada! Umbral alcanzado (ρ={r:.4f} | Máx ρ={br:.4f})"))
            else:
                for nodo in range(1, max_nodos):
                    if not self.is_running:
                        break

                    if r_m < 0.01:
                        factor_progresivo = min(1.0, nodo / 12.0)
                        delta_theta = 0.6 + (0.3 * factor_progresivo)
                    else:
                        delta_theta = (0.7 * div_pasos) / max(0.01, r_m)

                    theta_m += delta_theta
                    r_m = b * theta_m

                    z_m_nuevo = z_centro + (r_m * math.cos(theta_m))
                    x_m_nuevo = x_centro + (r_m * math.sin(theta_m))

                    dz = z_m_nuevo - z_m_actual
                    dx = x_m_nuevo - x_m_actual

                    z_m_actual, x_m_actual = z_m_nuevo, x_m_nuevo
                    self.sim_motor_z = z_m_nuevo
                    self.sim_motor_x = x_m_nuevo

                    if es_simulacion:
                        time.sleep(0.1)
                    else:
                        comando = f"G91 G1 Z{dz:.5f} X{dx:.5f} F{feed_rate}\n"
                        grbl.write(comando.encode('ascii'))
                        time.sleep(0.3)

                    paso_global += 1

                    senal_cruda, rho_actual = medir_y_procesar(paso_global)
                    if rho_actual > best_rho:
                        best_rho = rho_actual

                    self.root.after(0, lambda s=senal_cruda, pg=paso_global, r=rho_actual, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, pg, r, sp, z, x))

                    if rho_actual >= umbral_fase0:
                        if self.var_f0_auto_fase1.get():
                            auto_iniciar_f1 = True
                        self.root.after(0, lambda r=rho_actual, br=best_rho: self.lbl_estado.config(text=f"¡Fase 0 completada! Umbral alcanzado (ρ={r:.4f} | Máx ρ={br:.4f})"))
                        break

        except Exception as e:
            self.root.after(0, lambda e=e: messagebox.showerror("Error", str(e)))
        finally:
            if not es_simulacion:
                try:
                    if laser:
                        laser.stopLaser()
                        laser.disconnect()
                    if licel:
                        licel.closeConnection()
                    if grbl:
                        grbl.close()
                except Exception:
                    pass
            self.is_running = False
            self.root.after(0, lambda: self.btn_medir.config(state=tk.NORMAL))
            self.root.after(0, lambda: self.btn_iniciar.config(state=tk.NORMAL))
            self.root.after(0, lambda: self.btn_fase0.config(state=tk.NORMAL))
            self.root.after(0, lambda: self.btn_detener_medir.config(state=tk.DISABLED))
            self.root.after(0, lambda: self.btn_detener_f0.config(state=tk.DISABLED))
            self.root.after(0, lambda: self.btn_detener_f1.config(state=tk.DISABLED))
            self.root.after(0, lambda br=best_rho: self.lbl_estado.config(text=f"Fase 0 finalizada. Máx Pearson alcanzado: {br:.4f}"))

            if auto_iniciar_f1:
                self.root.after(400, self.iniciar_alineacion)

    def iniciar_alineacion(self):
        self._cerrar_puerto_motor_compartido()
        self.btn_medir.config(state=tk.DISABLED)
        self.btn_iniciar.config(state=tk.DISABLED)
        self.btn_fase0.config(state=tk.DISABLED)
        self.btn_detener_medir.config(state=tk.DISABLED)
        self.btn_detener_f0.config(state=tk.DISABLED)
        self.btn_detener_f1.config(state=tk.NORMAL)

        self.is_running = True

        if self.var_borrar_f1.get():
            self.historial_iteraciones.clear()
            self.historial_rho.clear()
            self.max_rho = -1.0
            self.historial_z.clear()
            self.historial_x_motor.clear()

        self.worker_thread = threading.Thread(target=self.rutina_control_lidar, daemon=True)
        self.worker_thread.start()

    def rutina_control_lidar(self):
        es_simulacion = self.var_modo_simulacion.get()
        laser, licel, grbl = None, None, None

        best_f1_rho = -999.0
        net_x = 0.0
        net_z = 0.0

        def actualizar_mejor(r):
            nonlocal best_f1_rho, net_x, net_z
            if r > best_f1_rho:
                best_f1_rho = r
                net_x = 0.0
                net_z = 0.0

        try:
            feed_rate = self.vars_param["feed_rate"].get()
            bin_long_trance = self.vars_param["bin_long"].get()
            OFFSET_BINS = self.vars_param["bin_offset"].get()
            requested_bins = bin_long_trance + max(0, OFFSET_BINS)
            umbral_fase1 = self.vars_param["f1_umbral"].get()

            self.root.after(0, lambda: self.lbl_estado.config(text="Iniciando rutina de autoalineación (Fase 1)..."))

            signal_proc = lidarSignal()
            if not es_simulacion:
                laser = laserController(port=str(self.vars_hw["puerto_laser"].get()), baudrate=int(self.vars_hw["baudrate_laser"].get()))
                licel = licelController()
                grbl = serial.Serial(port=self.vars_hw["puerto_motor"].get(), baudrate=self.vars_hw["baudrate_motor"].get(), timeout=1)

                laser.connect()
                licel.openConnection(self.vars_hw["licel_ip"].get(), self.vars_hw["licel_puerto"].get())
                laser.startLaser()

                canal_licel = self.vars_hw["licel_canal"].get()
                licel.selectTR(canal_licel)
                licel.setInputRange(ls.MILLIVOLT500)
                licel.setThresholdMode(ls.THRESHOLD_LOW)
                grbl.write(b'$X\n')
                time.sleep(0.5)
                grbl.write(f"F{feed_rate}\n".encode('ascii'))
                time.sleep(0.5)

            def mover_montura(eje, pasos):
                nonlocal net_x, net_z
                if eje == 'X':
                    self.sim_motor_x += pasos
                    net_x += pasos
                elif eje == 'Z':
                    self.sim_motor_z += pasos
                    net_z += pasos

                if es_simulacion:
                    time.sleep(0.1)
                else:
                    comando = f"G91 G1 {eje}{pasos:.5f} F{feed_rate}\n"
                    grbl.write(comando.encode('ascii'))
                    time.sleep(0.3)

            def medir_y_procesar(ciclo_idx):
                if es_simulacion:
                    senal_mv = self.generar_senal_simulada(n_bins=requested_bins, x_pos=self.sim_motor_x, z_pos=self.sim_motor_z)
                    time.sleep(0.2)

                    signal_proc.loadSignal(senal_mv)
                    signal_proc.offsetCorrection(OFFSET_BINS)
                    signal_proc.rangeCorrection(threshold_meters=self.vars_param["bias_init"].get())
                    signal_proc.smoothSignal(level=self.vars_param["smooth_level"].get())
                    signal_proc.molecularProfile(
                        wavelength=self.vars_param["wavelength"].get(),
                        masl=self.vars_param["masl"].get(),
                        surface_temperature=self.vars_param["temperature"].get(),
                        surface_pressure=self.vars_param["pressure"].get()
                    )
                    signal_proc.rayleighFit(self.vars_param["fit_init"].get(), self.vars_param["fit_final"].get())
                    signal_proc.fit_init = self.vars_param["corr_range_init"].get()
                    signal_proc.fit_final = self.vars_param["corr_range_final"].get()
                    signal_proc.overlapFitting()

                    factor = self.calcular_rho_simulado(self.sim_motor_x, self.sim_motor_z)
                    return senal_mv, float(np.clip(factor, -1.0, 1.0))
                else:
                    shots_delay = (self.vars_param["shots_promedio"].get() / 30.0) * 1000
                    licel.shots_delay = shots_delay

                    licel.clearMemory()
                    time.sleep(0.05)
                    licel.startAcquisition()
                    time.sleep(shots_delay / 1000.0)
                    licel.stopAcquisition()

                    senal_mv = licel.getAnalogSignalmV(tr=self.vars_hw["licel_canal"].get(), bins=requested_bins, memory="A", inputrange=ls.MILLIVOLT500)
                    if senal_mv is None or (np.max(senal_mv) == 0.0 and np.min(senal_mv) == 0.0):
                        return senal_mv, 0.0

                    signal_proc.loadSignal(senal_mv)
                    signal_proc.offsetCorrection(OFFSET_BINS)
                    signal_proc.rangeCorrection(threshold_meters=self.vars_param["bias_init"].get())
                    signal_proc.smoothSignal(level=self.vars_param["smooth_level"].get())
                    signal_proc.molecularProfile(
                        wavelength=self.vars_param["wavelength"].get(),
                        masl=self.vars_param["masl"].get(),
                        surface_temperature=self.vars_param["temperature"].get(),
                        surface_pressure=self.vars_param["pressure"].get()
                    )
                    signal_proc.rayleighFit(self.vars_param["fit_init"].get(), self.vars_param["fit_final"].get())
                    signal_proc.fit_init = self.vars_param["corr_range_init"].get()
                    signal_proc.fit_final = self.vars_param["corr_range_final"].get()
                    signal_proc.overlapFitting()
                    factor = signal_proc.alignment_factor if not np.isnan(signal_proc.alignment_factor) else 0.0
                    return senal_mv, factor

            paso_global = (self.historial_iteraciones[-1] + 1) if (self.historial_iteraciones and not self.var_borrar_f1.get()) else 0

            senal_cruda, rho_actual = medir_y_procesar(paso_global)
            actualizar_mejor(rho_actual)
            self.root.after(0, lambda s=senal_cruda, pg=paso_global, r=rho_actual, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, pg, r, sp, z, x))

            for i in range(1, self.vars_param["max_iter_f1"].get() + 1):
                if not self.is_running:
                    break

                if rho_actual >= umbral_fase1:
                    self.root.after(0, lambda r=rho_actual: self.lbl_estado.config(text=f"Alineación Óptima Alcanzada (ρ={r:.4f})"))
                    break

                paso = self.obtener_paso_adaptativo(rho_actual)

                mover_montura('X', paso)
                paso_global += 1
                senal_p1, rho_p1 = medir_y_procesar(paso_global)
                actualizar_mejor(rho_p1)
                self.root.after(0, lambda s=senal_p1, pg=paso_global, r=rho_p1, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, pg, r, sp, z, x))

                if not self.is_running:
                    break

                mover_montura('X', -2 * paso)
                paso_global += 1
                senal_p2, rho_p2 = medir_y_procesar(paso_global)
                actualizar_mejor(rho_p2)
                self.root.after(0, lambda s=senal_p2, pg=paso_global, r=rho_p2, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, pg, r, sp, z, x))

                if not self.is_running:
                    break

                mover_montura('X', paso)

                mover_montura('Z', paso)
                paso_global += 1
                senal_p3, rho_p3 = medir_y_procesar(paso_global)
                actualizar_mejor(rho_p3)
                self.root.after(0, lambda s=senal_p3, pg=paso_global, r=rho_p3, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, pg, r, sp, z, x))

                if not self.is_running:
                    break

                mover_montura('Z', -2 * paso)
                paso_global += 1
                senal_p4, rho_p4 = medir_y_procesar(paso_global)
                actualizar_mejor(rho_p4)
                self.root.after(0, lambda s=senal_p4, pg=paso_global, r=rho_p4, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, pg, r, sp, z, x))

                if not self.is_running:
                    break

                mover_montura('Z', paso)

                candidatos = {
                    'Origen': (rho_actual, 0, 0),
                    'P1 (+X)': (rho_p1, paso, 0),
                    'P2 (-X)': (rho_p2, -paso, 0),
                    'P3 (+Z)': (rho_p3, 0, paso),
                    'P4 (-Z)': (rho_p4, 0, -paso)
                }

                mejor_punto, (rho_mejor, dx, dz) = max(candidatos.items(), key=lambda x: x[1][0])

                if rho_mejor <= rho_actual and mejor_punto == 'Origen':
                    self.root.after(0, lambda s=senal_cruda, pg=paso_global, r=rho_actual, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, pg, r, sp, z, x))
                    self.root.after(0, lambda: self.lbl_estado.config(text="Máximo local detectado. Alineación finalizada."))
                    break

                if dx != 0:
                    mover_montura('X', dx)
                if dz != 0:
                    mover_montura('Z', dz)

                paso_global += 1
                senal_cruda, rho_actual = medir_y_procesar(paso_global)
                actualizar_mejor(rho_actual)
                self.root.after(0, lambda s=senal_cruda, pg=paso_global, r=rho_actual, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, pg, r, sp, z, x))

            if best_f1_rho > -999.0:
                self.root.after(0, lambda br=best_f1_rho: self.lbl_estado.config(text=f"Desplazando motores al punto de récord global (ρ={br:.4f})..."))

                dx_retorno = -net_x
                dz_retorno = -net_z

                if abs(dx_retorno) > 1e-5 or abs(dz_retorno) > 1e-5:
                    if not es_simulacion and grbl:
                        comando_fin = f"G91 G1 X{dx_retorno:.5f} Z{dz_retorno:.5f} F{feed_rate}\n"
                        grbl.write(comando_fin.encode('ascii'))
                        time.sleep(0.4)

                    self.sim_motor_x += dx_retorno
                    self.sim_motor_z += dz_retorno

                    net_x = 0.0
                    net_z = 0.0

                    paso_global += 1
                    senal_final, rho_final = medir_y_procesar(paso_global)
                    self.root.after(0, lambda s=senal_final, pg=paso_global, r=rho_final, sp=signal_proc, z=self.sim_motor_z, x=self.sim_motor_x: self.actualizar_graficos_alineacion(s, pg, r, sp, z, x))

        except Exception as e:
            self.root.after(0, lambda e=e: messagebox.showerror("Error", str(e)))
        finally:
            if not es_simulacion:
                try:
                    if laser:
                        laser.stopLaser()
                        laser.disconnect()
                    if licel:
                        licel.closeConnection()
                    if grbl:
                        grbl.close()
                except Exception:
                    pass
            self.is_running = False
            self.root.after(0, lambda: self.btn_medir.config(state=tk.NORMAL))
            self.root.after(0, lambda: self.btn_iniciar.config(state=tk.NORMAL))
            self.root.after(0, lambda: self.btn_fase0.config(state=tk.NORMAL))
            self.root.after(0, lambda: self.btn_detener_medir.config(state=tk.DISABLED))
            self.root.after(0, lambda: self.btn_detener_f0.config(state=tk.DISABLED))
            self.root.after(0, lambda: self.btn_detener_f1.config(state=tk.DISABLED))
            self.root.after(0, lambda br=best_f1_rho: self.lbl_estado.config(text=f"Proceso finalizado. Posicionado en el pico máx. global (ρ={br:.4f})."))

    def actualizar_graficos_alineacion(self, senal_mv, ciclo, rho, signal_proc, z_pos, x_pos):
        self.actualizar_graficos(senal_mv, ciclo, rho, signal_proc)

        if not hasattr(self, 'ax_axes'):
            return

        self.historial_z.append(z_pos)
        self.historial_x_motor.append(x_pos)

        self.ax_axes.clear()
        self.ax_axes.set_title("Pasos de Motor (A vs B)", fontsize=10)
        self.ax_axes.set_ylabel("Eje B (Vertical)", fontsize=8)
        self.ax_axes.set_xlabel("Eje A (Horizontal)", fontsize=8)
        self.ax_axes.grid(True, linestyle=':', alpha=0.7)
        self.ax_axes.axhline(0, color='gray', linestyle='--', linewidth=0.8)
        self.ax_axes.axvline(0, color='gray', linestyle='--', linewidth=0.8)

        if self.historial_z:
            self.ax_axes.plot(self.historial_z, self.historial_x_motor, marker='x', color='purple', linestyle='-', linewidth=1, markersize=4)
            self.ax_axes.plot(self.historial_z[-1], self.historial_x_motor[-1], marker='o', color='red', markersize=5, label='Actual')
            self.ax_axes.legend(loc='upper right', fontsize=7)

        self.ax_axes.set_xlim(self.vars_param["axes_x_limits_init"].get(), self.vars_param["axes_x_limits_final"].get())
        self.ax_axes.set_ylim(self.vars_param["axes_y_limits_init"].get(), self.vars_param["axes_y_limits_final"].get())

        self.canvas_plot.draw()

    def salir_aplicacion(self):
        if self.is_running:
            self.is_running = False
            self.lbl_estado.config(text="Cerrando...")
            self.root.update()
            time.sleep(0.5)

        self._cerrar_puerto_motor_compartido()
        self.root.destroy()
        sys.exit(0)


if __name__ == "__main__":
    root = tk.Tk()
    app = LidarDashboardBasic(root)
    root.mainloop()
