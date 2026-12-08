<p align="center">
  <img src="Logo/ReddoBOTICS_Logo_UP.PNG" alt="ReddoBOTICS Studio" width="220">
</p>

# ReddoBOTICS Studio

Software de escritorio para **operar, simular, programar y diagnosticar** el brazo robótico de 6 grados de libertad **HRV2** de ReddoBOTICS, tanto en **simulación 3D offline** (sin hardware conectado) como conectado al **robot físico** por USB/puerto serie.

## ¿Qué incluye?

- **Gemelo digital 3D interactivo:** visualización en tiempo real con cámara orbital, desplazamiento en plano de vista, zoom y sincronización con el robot.
- **Jogging articular y en coordenadas:** movimiento por articulación (`J1–J6`) o por ejes cartesianos (`X, Y, Z, RX, RY, RZ`) en sistema **Global** o **Herramienta**, además de cálculo de cinemática inversa en el apartado **Coordenadas**.
- **Puntos guardados y secuencias:** captura de poses y construcción de trayectorias en el panel **Programas**.
- **Programación por Bloques y Python:** editor visual tipo bloques y editor de scripts en Python en subproceso aislado con `reddobotics` (`HRV2`), `math`, `time`, `random`, `numpy`, `string`, `statistics` y `fractions`.
- **Periféricos, calibración y diagnóstico:** control de salidas/entradas (**E/S**), aros **RGB**, motor **Stepper**, asistente de **Calibración**, cambio en vivo entre **Simulación** y **Robot físico**, y panel de **Telemetría**.

---

## Opción 1: Usar mediante ejecutable portable (sin instalar Python)

Ideal si no quieres instalar Python ni dependencias. Entra en **[Releases](https://github.com/ReddoBOTICS/ReddoBOTICS-Studio/releases)** y descarga el archivo de tu sistema operativo:

- **Windows:** descarga `ReddoBOTICS-Studio-Windows-Portable.zip`, descomprímelo y abre **`ReddoBOTICS Studio.exe`**.
- **macOS:** descarga `ReddoBOTICS-Studio-macOS-Portable.zip`, descomprímelo y abre **`ReddoBOTICS Studio.app`** *(la primera vez, haz **clic derecho $\rightarrow$ Abrir** por Gatekeeper)*.
- **Linux:** descarga `ReddoBOTICS-Studio-Linux-Portable.tar.gz`, extráelo (`tar -xzf ReddoBOTICS-Studio-Linux-Portable.tar.gz`) y ejecuta `./"ReddoBOTICS Studio"/"ReddoBOTICS Studio"` *(para usar puerto USB serie con el robot físico, asegúrate de estar en el grupo `dialout`)*.

En la pantalla inicial elige **Simulación offline** (para probar y programar en el gemelo 3D sin robot) o **Conectar robot** (seleccionando el puerto serie correspondiente).

> Tus puntos guardados, respaldos de calibración y proyectos de Bloques o Python se guardan de forma portable junto al ejecutable (en Windows/Linux dentro de la misma carpeta, y en macOS junto al `.app` o en `~/Documents/ReddoBOTICS Studio` si la carpeta es de solo lectura).

---

## Opción 2: Ejecutar desde línea de comandos (con Python)

Requiere **Python 3.10 o superior** (probado con Python 3.13).

### 1. Clonar el repositorio

```bash
git clone https://github.com/ReddoBOTICS/ReddoBOTICS-Studio.git
cd ReddoBOTICS-Studio
```

### 2. Crear un entorno virtual e instalar dependencias

**En Windows (PowerShell):**

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

**En Linux / macOS / Git Bash:**

```bash
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

### 3. Iniciar la aplicación

**En Windows (PowerShell):**

```powershell
$env:PYTHONPATH = "$PWD\packages"
python -m reddobotics_gui
```

**En Windows (CMD):**

```bat
set PYTHONPATH=%CD%\packages
python -m reddobotics_gui
```

**En Linux / macOS / Git Bash:**

```bash
PYTHONPATH=packages python -m reddobotics_gui
```

---

## Generar el ejecutable portable desde el código fuente (opcional)

Si quieres empaquetar tu propia compilación portable para el sistema operativo actual (Windows, macOS o Linux):

```bash
pip install pyinstaller pillow
python tools/packaging/build_portable.py
```

El ejecutable y su archivo comprimido quedarán en `dist/`. Al publicar un tag `v*` (o lanzar el flujo manualmente en **Actions**), GitHub Actions también genera automáticamente los paquetes de Windows, macOS y Linux.
