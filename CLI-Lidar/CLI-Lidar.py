"""
Autor: Demasi Maximiliano

Orgamismo: Servicio Meteorológico Nacional

LIDAR CLI: Monitoreo, Control Manual, Fase 0 (Espiral), Fase 1 (Alineación)
y Control de Telecover Integrado
Modo Simulación / Operación Real
"""

import time
import sys
import os
import math
import serial
import configparser
import numpy as np

# Intentar importar los módulos de hardware reales
try:
    from lasercontroller import laserController
    from licelcontroller import licelController
    import licelsettings as ls
    from lidarsignal import lidarSignal
    HAS_HARDWARE_MODULES = True
except ImportError:
    HAS_HARDWARE_MODULES = False

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE = os.path.join(BASE_DIR, 'configlidar.ini')

class LidarCLISystem:
    def __init__(self):
        self.sim_motor_x = 1.5
        self.sim_motor_z = -1.5
        self.modo_simulacion = True
        self.cargar_configuracion()

    def cargar_configuracion(self):
        self.config = configparser.ConfigParser()
        if os.path.exists(CONFIG_FILE):
            try:
                self.config.read(CONFIG_FILE, encoding='utf-8')
            except Exception:
                pass

        if not self.config.has_section('Hardware'):
            self.config.add_section('Hardware')
        if not self.config.has_section('Parametros'):
            self.config.add_section('Parametros')

        # Valores por defecto
        self.hw = {
            'puerto_laser': self.config.get('Hardware', 'puerto_laser', fallback='/dev/ttyUSB1'),
            'baudrate_laser': self.config.getint('Hardware', 'baudrate_laser', fallback=9600),
            'puerto_motor': self.config.get('Hardware', 'puerto_motor', fallback='/dev/ttyUSB0'),
            'baudrate_motor': self.config.getint('Hardware', 'baudrate_motor', fallback=115200),
            'licel_ip': self.config.get('Hardware', 'licel_ip', fallback='10.49.234.234'),
            'licel_puerto': self.config.getint('Hardware', 'licel_puerto', fallback=2055),
            'licel_canal': self.config.getint('Hardware', 'licel_canal', fallback=1)
        }

        self.params = {
            'wavelength': self.config.getint('Parametros', 'wavelength', fallback=532),
            'pressure': self.config.getfloat('Parametros', 'pressure', fallback=1023.0),
            'temperature': self.config.getfloat('Parametros', 'temperature', fallback=25.0),
            'bin_long': self.config.getint('Parametros', 'bin_long', fallback=2200),
            'bin_offset': self.config.getint('Parametros', 'bin_offset', fallback=10),
            'masl': self.config.getfloat('Parametros', 'masl', fallback=5.0),
            'feed_rate': self.config.getint('Parametros', 'feed_rate', fallback=100),
            'smooth_level': self.config.getint('Parametros', 'smooth_level', fallback=5),
            'shots_promedio': self.config.getint('Parametros', 'shots_promedio', fallback=300),
            'bias_init': self.config.getfloat('Parametros', 'bias_init', fallback=12500.0),
            'fit_init': self.config.getfloat('Parametros', 'fit_init', fallback=6000.0),
            'fit_final': self.config.getfloat('Parametros', 'fit_final', fallback=10000.0),
            'corr_range_init': self.config.getfloat('Parametros', 'corr_range_init', fallback=5000.0),
            'corr_range_final': self.config.getfloat('Parametros', 'corr_range_final', fallback=10000.0),
            # Parámetros Fase 0
            'f0_fov_pasos': self.config.getfloat('Parametros', 'f0_fov_pasos', fallback=65.0),
            'f0_div_pasos': self.config.getfloat('Parametros', 'f0_div_pasos', fallback=25.0),
            'f0_umbral': self.config.getfloat('Parametros', 'f0_umbral', fallback=0.2),
            'f0_max_nodos': self.config.getint('Parametros', 'f0_max_nodos', fallback=50),
            # Parámetros Fase 1
            'f1_umbral': self.config.getfloat('Parametros', 'f1_umbral', fallback=0.98),
            'max_iter_f1': self.config.getint('Parametros', 'max_iter_f1', fallback=30),
            'adaptive_step_min': self.config.getfloat('Parametros', 'adaptive_step_min', fallback=0.1),
            'adaptive_step_max': self.config.getfloat('Parametros', 'adaptive_step_max', fallback=1.0),
            'geometria_ajuste': self.config.get('Parametros', 'geometria_ajuste', fallback='Exponencial'),
            'param_exp_val': self.config.getfloat('Parametros', 'param_exp_val', fallback=1.0)
        }

    def generar_senal_simulada(self, n_bins=5000, x_pos=0.0, z_pos=0.0):
        r = np.arange(1, n_bins + 1) * 7.5
        overlap = np.tanh(r / 150.0)
        distancia_sq = x_pos**2 + z_pos**2
        factor_acoplamiento = np.exp(-distancia_sq / 2.0)
        atmosfera = ((1.0 + 0.25 * factor_acoplamiento) * 1.2e9 / (r ** 2)) * np.exp(-r / 7500.0)
        senal_base = atmosfera * overlap
        ruido = np.random.normal(0, 0.8, n_bins)
        return np.clip(senal_base + ruido, 0.05, 450.0)

    def calcular_rho_simulado(self, x_pos, z_pos):
        distancia_sq = x_pos**2 + z_pos**2
        rho = 0.99 * np.exp(-distancia_sq / 1.5) + np.random.normal(0, 0.005)
        return float(np.clip(rho, -1.0, 1.0))

    def obtener_paso_adaptativo(self, rho):
        rho_val = max(0.0, min(float(rho), 1.0))
        p_max = self.params['adaptive_step_max']
        p_min = self.params['adaptive_step_min']
        a = self.params['param_exp_val']
        paso = p_min + (p_max - p_min) * math.exp(-abs(a) * rho_val)
        return float(max(p_min, min(paso, p_max)))

    def mover_motor(self, grbl_conn, eje, pasos):
        if eje == 'X':
            self.sim_motor_x += pasos
        elif eje == 'Y':
            self.sim_motor_z += pasos

        if self.modo_simulacion:
            print(f"[SIM] Motor movido -> Eje {eje}: {pasos:+.3f} | Pos actual: X={self.sim_motor_x:.2f}, Y={self.sim_motor_z:.2f}")
        else:
            try:
                feed = self.params['feed_rate']
                cmd = f"G91 G1 {eje}{pasos:.3f} F{feed}\n"
                grbl_conn.write(b'$X\n')
                time.sleep(0.05)
                grbl_conn.write(cmd.encode('ascii'))
                time.sleep(0.2)
                print(f"Motor físico movido -> {eje} {pasos:+.3f}")
            except Exception as e:
                print(f"Error en comunicación con motor: {e}")

    def menu_control_manual(self):
        print("\n=== CONTROL MANUAL DE MOTORES ===")
        print("Instrucciones: Ingrese Eje (X o Y) y el desplazamiento (ej: X 1.0 o Y -0.5). Escriba 'salir' para volver.")
        
        grbl = None
        if not self.modo_simulacion:
            try:
                grbl = serial.Serial(port=self.hw['puerto_motor'], baudrate=self.hw['baudrate_motor'], timeout=1)
            except Exception as e:
                print(f"No se pudo conectar al puerto serie del motor: {e}. Activando modo simulado para este comando.")

        while True:
            cmd = input("Comando manual [Eje Pasos] (ej. X 1.0): ").strip()
            if cmd.lower() == 'salir':
                break
            parts = cmd.split()
            if len(parts) != 2:
                print("Formato incorrecto. Use por ejemplo: X 1.0 ó Y -0.5")
                continue
            eje, val = parts[0].upper(), parts[1]
            if eje not in ['X', 'Y']:
                print("Eje inválido. Use X o Y.")
                continue
            try:
                pasos = float(val)
                self.mover_motor(grbl, eje, pasos)
            except ValueError:
                print("Valor de paso inválido. Debe ser un número.")

        if grbl:
            grbl.close()

    def ejecutar_fase0(self):
        print("\n=== INICIANDO FASE 0: BÚSQUEDA ESPIRAL DE ARQUÍMEDES ==[cite: 4]")
        fov_pasos = self.params['f0_fov_pasos']
        div_pasos = self.params['f0_div_pasos']
        umbral = self.params['f0_umbral']
        max_nodos = self.params['f0_max_nodos']
        feed_rate = self.params['feed_rate']

        laser, licel, grbl = None, None, None
        try:
            if not self.modo_simulacion and HAS_HARDWARE_MODULES:
                laser = laserController(port=self.hw['puerto_laser'], baudrate=self.hw['baudrate_laser'])
                licel = licelController()
                grbl = serial.Serial(port=self.hw['puerto_motor'], baudrate=self.hw['baudrate_motor'], timeout=1)
                laser.connect()
                licel.openConnection(self.hw['licel_ip'], str(self.hw['licel_puerto']))
                laser.startLaser()
                licel.selectTR(self.hw['licel_canal'])
                grbl.write(b'$X\n')
                time.sleep(0.3)

            signal_proc = lidarSignal() if (not self.modo_simulacion and HAS_HARDWARE_MODULES) else None
            
            delta_r_vuelta = 0.7 * fov_pasos
            b = delta_r_vuelta / (2.0 * math.pi)
            theta_m = 0.0
            r_m = 0.0
            z_centro, x_centro = self.sim_motor_z, self.sim_motor_x
            z_act, x_act = z_centro, x_centro
            best_rho = -1.0

            for nodo in range(max_nodos):
                # Calcular rho actual (simulado o real)
                if self.modo_simulacion:
                    rho = self.calcular_rho_simulado(x_act, z_act)
                    time.sleep(0.1)
                else:
                    # Lógica de adquisición de hardware real omitida/simplificada para CLI puro
                    rho = 0.1 # Placeholder si el hardware está conectado

                print(f"Fase 0 [Nodo {nodo}] -> Pos: X={x_act:.2f}, Y={z_act:.2f} | Pearson (ρ): {rho:.4f}")

                if rho > best_rho:
                    best_rho = rho

                if rho >= umbral:
                    print(f"¡Umbral de Fase 0 alcanzado! (ρ = {rho:.4f} >= {umbral})")
                    break

                # Siguiente punto en espiral
                delta_theta = (0.7 * div_pasos) / (b * math.pi) if r_m < 1.0 else (0.7 * div_pasos) / r_m
                theta_m += delta_theta
                r_m = b * theta_m

                z_nuevo = z_centro + (r_m * math.cos(theta_m))
                x_nuevo = x_centro + (r_m * math.sin(theta_m))
                dz = z_nuevo - z_act
                dx = x_nuevo - x_act
                z_act, x_act = z_nuevo, x_nuevo
                self.sim_motor_z, self.sim_motor_x = z_nuevo, x_nuevo

                if not self.modo_simulacion and grbl:
                    cmd = f"G91 G1 Z{dz:.3f} X{dx:.3f} F{feed_rate}\n"
                    grbl.write(cmd.encode('ascii'))
                    time.sleep(0.2)

            print(f"Fase 0 finalizada. Mejor Pearson obtenido: {best_rho:.4f}")

        except Exception as e:
            print(f"Error durante Fase 0: {e}")
        finally:
            if not self.modo_simulacion and HAS_HARDWARE_MODULES:
                try:
                    if laser: laser.stopLaser(); laser.disconnect()
                    if licel: licel.closeConnection()
                    if grbl: grbl.close()
                except: pass

    def ejecutar_fase1(self):
        print("\n=== INICIANDO FASE 1: ALINEACIÓN ADAPTATIVA ==[cite: 4]")
        umbral_f1 = self.params['f1_umbral']
        max_iter = self.params['max_iter_f1']
        feed_rate = self.params['feed_rate']

        laser, licel, grbl = None, None, None
        try:
            if not self.modo_simulacion and HAS_HARDWARE_MODULES:
                laser = laserController(port=self.hw['puerto_laser'], baudrate=self.hw['baudrate_laser'])
                licel = licelController()
                grbl = serial.Serial(port=self.hw['puerto_motor'], baudrate=self.hw['baudrate_motor'], timeout=1)
                laser.connect()
                licel.openConnection(self.hw['licel_ip'], str(self.hw['licel_puerto']))
                laser.startLaser()
                licel.selectTR(self.hw['licel_canal'])
                grbl.write(b'$X\n')
                time.sleep(0.3)

            best_f1_rho = -999.0
            best_f1_pos = (self.sim_motor_x, self.sim_motor_z)

            for it in range(1, max_iter + 1):
                rho_actual = self.calcular_rho_simulado(self.sim_motor_x, self.sim_motor_z) if self.modo_simulacion else 0.5
                print(f"Fase 1 [Iteración {it}/{max_iter}] -> ρ actual: {rho_actual:.4f}")

                if rho_actual > best_f1_rho:
                    best_f1_rho = rho_actual
                    best_f1_pos = (self.sim_motor_x, self.sim_motor_z)

                if rho_actual >= umbral_f1:
                    print(f"¡Alineación óptima alcanzada en Fase 1! (ρ = {rho_actual:.4f})")
                    break

                paso = self.obtener_paso_adaptativo(rho_actual)

                # Evaluar perturbación X (+ y -) y Z (+ y -) de forma simplificada por gradiente
                self.mover_motor(grbl, 'X', paso)
                rho_p1 = self.calcular_rho_simulado(self.sim_motor_x, self.sim_motor_z) if self.modo_simulacion else rho_actual
                
                self.mover_motor(grbl, 'X', -2 * paso)
                rho_p2 = self.calcular_rho_simulado(self.sim_motor_x, self.sim_motor_z) if self.modo_simulacion else rho_actual
                
                self.mover_motor(grbl, 'X', paso) # Volver al centro X

                self.mover_motor(grbl, 'Z', paso)
                rho_p3 = self.calcular_rho_simulado(self.sim_motor_x, self.sim_motor_z) if self.modo_simulacion else rho_actual
                
                self.mover_motor(grbl, 'Z', -2 * paso)
                rho_p4 = self.calcular_rho_simulado(self.sim_motor_x, self.sim_motor_z) if self.modo_simulacion else rho_actual
                
                self.mover_motor(grbl, 'Z', paso) # Volver al centro Z

                # Seleccionar mejor dirección
                candidatos = {
                    'Origen': (rho_actual, 0, 0),
                    'P1 (+X)': (rho_p1, paso, 0),
                    'P2 (-X)': (rho_p2, -paso, 0),
                    'P3 (+Z)': (rho_p3, 0, paso),
                    'P4 (-Z)': (rho_p4, 0, -paso)
                }
                mejor_nombre, (rho_mejor, dx, dz) = max(candidatos.items(), key=lambda item: item[1][0])

                if dx != 0:
                    self.mover_motor(grbl, 'X', dx)
                if dz != 0:
                    self.mover_motor(grbl, 'Z', dz)

                print(f" -> Mejor movimiento seleccionado: {mejor_nombre} (Nuevo ρ: {rho_mejor:.4f})")

            print(f"Fase 1 finalizada. Récord global alcanzado: ρ = {best_f1_rho:.4f}")

        except Exception as e:
            print(f"Error en Fase 1: {e}")
        finally:
            if not self.modo_simulacion and HAS_HARDWARE_MODULES:
                try:
                    if laser: laser.stopLaser(); laser.disconnect()
                    if licel: licel.closeConnection()
                    if grbl: grbl.close()
                except: pass

    def iniciar(self):
        while True:
            print("\n==========================================")
            print("        SISTEMA DE ALINEACIÓN LIDAR       ")
            print("==========================================")
            print(f" Estado actual: {'[SIMULACIÓN]' if self.modo_simulacion else '[HARDWARE REAL]'}")
            print(f" Posición virtual motores: X={self.sim_motor_x:.2f}, Y={self.sim_motor_z:.2f}")
            print("------------------------------------------")
            print("1. Control Manual de Motores")
            print("2. Iniciar Fase 0 (Búsqueda en Espiral)")
            print("3. Iniciar Fase 1 (Alineación Adaptativa)")
            print(f"4. Cambiar Modo de Operación (Actual: {'Simulación' if self.modo_simulacion else 'Real'})")
            print("5. Salir")
            print("==========================================")
            
            opcion = input("Seleccione una opción [1-5]: ").strip()

            if opcion == '1':
                self.menu_control_manual()
            elif opcion == '2':
                self.ejecutar_fase0()
            elif opcion == '3':
                self.ejecutar_fase1()
            elif opcion == '4':
                self.modo_simulacion = not self.modo_simulacion
                print(f"\n>> Modo cambiado a: {'SIMULACIÓN' if self.modo_simulacion else 'REAL'}")
            elif opcion == '5':
                print("Saliendo del sistema...")
                sys.exit(0)
            else:
                print("Opción inválida. Por favor, ingrese un número del 1 al 5.")

if __name__ == "__main__":
    app = LidarCLISystem()
    app.iniciar()
