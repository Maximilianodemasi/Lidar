# 📡 HMI-Lidar: Herramienta de Alineación Óptica y Control de Calidad para Sistemas LIDAR Atmosféricos

> **Interfaz Hombre-Máquina (HMI) en Python y sistemas embebidos para la adquisición de datos, alineación óptica automatizada (lazo cerrado) y ejecución autónoma de pruebas de calidad (Test de Telecover) en un sistema LIDAR meteorológico.**

---

## 📋 Resumen del Proyecto

Los sistemas **LIDAR** (*Light Detection and Ranging*) atmosféricos son instrumentos de teledetección activa fundamentales en meteorología (especialmente en meteorología aeronáutica) para caracterizar la estructura vertical de la atmósfera, la altura de base de nubes, la Capa Límite Planetaria (CLP) y la distribución de aerosoles.

El desempeño y la fiabilidad de estos equipos dependen críticamente de la **alineación óptica** entre el emisor (láser) y el receptor (telescopio); una desalineación mínima del orden de $1\text{ mrad}$ degrada drásticamente la señal recibida. Tradicionalmente, este ajuste se realiza de forma manual e *in-situ* por operadores altamente especializados.

Este proyecto —desarrollado como Trabajo Final de la carrera de **Ingeniería en Automatización y Control Industrial (UNQ)** en los laboratorios del **Servicio Meteorológico Nacional (SMN)**— resuelve esta problemática mediante una solución integral de hardware y software que permite:
1. **Alineación óptica autónoma (a lazo cerrado), manual local o remota vía internet**, actuando sobre un prisma de reflexión total.
2. **Automatización de pruebas de aseguramiento de calidad de datos (Data Quality Assurance)** mediante un dispositivo mecánico motorizado para el **Test de Telecover** y medición de corriente oscura.

---

## 🎯 Objetivos del Sistema

* **Cuantificar el grado de alineación:** Interactuar con el digitalizador y el láser del instrumento para calcular un factor numérico representativo del grado de alineación en tiempo real.
* **Automatizar la montura óptica:** Controlar con precisión micrométrica un prisma de reflexión total montado sobre una plataforma **ThorLabs KM100T**.
* **Control a lazo cerrado:** Ejecutar algoritmos de búsqueda y corrección en tiempo real en Python mediante comandos de Código G.
* **Automatizar el Test de Telecover:** Controlar un disco giratorio sobre una plataforma móvil en la boca del telescopio para verificar la alineación y medir corriente oscura de forma autónoma.

---

## 📂 Estructura del Repositorio

El repositorio está organizado en tres módulos principales que integran el software de supervisión y el firmware de los microcontroladores:

```text
├── Firmware-Arduino/           # Firmware para el control micrométrico de ejes (GRBL / motores PAP)
├── Firmware-ESP32/             # Firmware de control para el dispositivo de Telecover (Telecover.ino)
├── HMI-Lidar/                  # Aplicación principal en Python (Interfaz Gráfica y Lógica de Control)
│   ├── HMI-Lidar.py            # Script principal de ejecución de la interfaz HMI
│   ├── configlidar.ini         # Archivo de configuración de parámetros del equipo y comunicaciones
│   ├── lasercontroller.py      # Módulo de comunicación y control del laser
│   ├── licelcontroller.py      # Módulo de comunicación y control del registrador
│   ├── licelsettings.py        # Módulo de configruración del registrador
│   ├── lidarsignal.py          # Módulo de procesmiento de la señal lidar
│   └── motorcontroller.py      # Módulo de comunicación y control de movimiento (Código G)
└── README.md                   # Este Documento
```

---

## 🚀 Instalación y Ejecución

### Prerrequisitos
* **Python 3.10** o superior.
* Drivers de comunicación serie instalados para las placas Arduino/ATmega y ESP32.

### Pasos de instalación

1. **Clonar el repositorio:**
   ```bash
   git clone https://github.com/Maximilianodemasi/HMI-Lidar.git
   cd HMI-Lidar
   ```

2. **Configurar el entorno e instalar dependencias:**
   ```bash
   python -m venv venv
   # En Windows:
   venv\Scripts\activate
   # En Linux/macOS:
   source venv/bin/activate

   pip install -r requirements.txt
   ```

3. **Cargar los Firmwares:**
   * Flashear el firmware correspondiente en la placa controladora de motores (`Firmware-Arduino`).
   * Cargar `Firmware-ESP32/Telecover.ino` en el módulo ESP32 mediante Arduino IDE o PlatformIO.

4. **Configurar parámetros:**
   * Editar el archivo `HMI-Lidar/configlidar.ini` ajustando los puertos COM/serie, velocidades de transmisión, límites del área de búsqueda y parámetros de adquisición del digitalizador.

### Ejecución de la HMI

```bash
cd HMI-Lidar
python HMI-Lidar.py
```

---

## 👤 Créditos y Afiliaciones

* **Autor:** Ing. Maximiliano David Demasi ([GitHub](https://github.com/Maximilianodemasi))
* **Director de Tesis:** Ing. Víctor Perri (UNQ)
* **Codirectores:** Ing. Sebastián Papandrea (SMN) e Ing. Federico Verstraeten Portomeñe (SMN / FIUBA)
* **Institución Académica:** Universidad Nacional de Quilmes (UNQ) – Ingeniería en Automatización y Control Industrial
* **Institución de Desarrollo:** Servicio Meteorológico Nacional (SMN), Buenos Aires, Argentina.
