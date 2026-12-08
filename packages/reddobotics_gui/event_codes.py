"""Catálogo estable de eventos del *system log* (`GUI-10`, `02-robot-safety.md` §7).

Un evento **no** es un mensaje suelto: tiene código estable, componente, severidad, detalle y
**acción sugerida**. El código no cambia aunque cambie el texto, porque los tests y la
documentación lo referencian (`docs/ui/event_catalogue.md`).

Reglas codificadas aquí:

* Severidad canónica del contrato: ``INFO``/``WARN``/``ERROR``. El texto que ve el usuario es
  ``INFO``/``AVISO``/``ERROR``: la etiqueta textual existe siempre, porque **el color nunca es el
  único indicador** (`GUI-11`).
* Los eventos de seguridad de la lista obligatoria (`02-robot-safety.md` §7) están presentes:
  emergencia activada/liberada, rechazo de comando, límite excedido, *timeout* de heartbeat y
  calibración ausente.
* Nada de eventos "de relleno": solo se registran los que el software realmente emite.
"""

from __future__ import annotations

from dataclasses import dataclass

__all__ = [
    "COMPONENTS",
    "EVENTS",
    "SEVERITIES",
    "SEVERITY_LABELS",
    "EventSpec",
    "catalogue",
    "describe",
    "spec_for",
]

# Severidad canónica (contrato) y su etiqueta textual para la interfaz.
SEVERITIES: tuple[str, ...] = ("INFO", "WARN", "ERROR")
SEVERITY_LABELS: dict[str, str] = {"INFO": "INFO", "WARN": "AVISO", "ERROR": "ERROR"}

COMPONENTS: tuple[str, ...] = (
    "INTERFAZ",
    "ENLACE",
    "SEGURIDAD",
    "MOVIMIENTO",
    "CALIBRACIÓN",
    "PROGRAMA",
    "EEPROM",
    "DIAGNÓSTICO",
    "MODELO",
)


@dataclass(frozen=True)
class EventSpec:
    """Definición inmutable de un evento del catálogo."""

    code: str
    component: str
    severity: str
    detail: str
    action: str

    def __post_init__(self) -> None:
        if self.component not in COMPONENTS:
            raise ValueError(f"componente desconocido en {self.code}: {self.component!r}")
        if self.severity not in SEVERITIES:
            raise ValueError(f"severidad desconocida en {self.code}: {self.severity!r}")
        if not self.detail.strip() or not self.action.strip():
            raise ValueError(f"{self.code} necesita detalle y acción sugerida")

    def render_detail(self, **fields: object) -> str:
        """Detalle con los campos sustituidos; si falta un campo, se dice cuál (no se inventa)."""
        try:
            return self.detail.format(**fields)
        except KeyError as exc:
            return f"{self.detail} (falta el campo {exc.args[0]!r})"


def _spec(code: str, component: str, severity: str, detail: str, action: str) -> EventSpec:
    return EventSpec(code=code, component=component, severity=severity, detail=detail, action=action)


# --- Enlace (sesión PC ↔ robot) ------------------------------------------------
_LINK: tuple[EventSpec, ...] = (
    _spec("RB-LNK-001", "ENLACE", "INFO", "Sesión establecida con {model} (serie {serial}, fw {fw})",
          "Nada: el robot está listo para recibir comandos."),
    _spec("RB-LNK-002", "ENLACE", "ERROR", "Heartbeat perdido: el robot no responde",
          "Comprobar el cable y reconectar; no se enviarán comandos de movimiento."),
    _spec("RB-LNK-003", "ENLACE", "WARN", "No se detecta ningún puerto serie",
          "Conectar el robot por USB y pulsar «Refrescar puertos»."),
    _spec("RB-LNK-004", "ENLACE", "ERROR", "Handshake rechazado: {reason}",
          "Verificar firmware y versión de protocolo antes de reintentar."),
    _spec("RB-LNK-005", "ENLACE", "WARN", "Puerto {port} ocupado o no disponible: {reason}",
          "Cerrar el programa que lo use (Arduino IDE, monitor serie) y reintentar."),
    _spec("RB-LNK-006", "ENLACE", "INFO", "Puertos actualizados: {count} encontrados",
          "Seleccionar el puerto del FTDI del robot."),
    # Existe por un caso real: al reconectar poco después de perder el enlace, el firmware
    # todavía consideraba viva la sesión anterior y rechazaba el HELLO con BUSY. El texto debe
    # decir qué hacer (esperar la ventana de latido), no soltar un «handshake rechazado» a secas.
    _spec("RB-LNK-008", "ENLACE", "WARN", "El robot ya tiene una sesión activa ({reason})",
          "Esperar ~2 s (la ventana de latido del firmware) y volver a pulsar «Reconectar»."),
    _spec("RB-LNK-007", "ENLACE", "INFO", "Sesión cerrada por el usuario",
          "Nada; el robot queda en su modo autónomo sin sesión PC."),
)

# --- Seguridad -----------------------------------------------------------------
_SAFETY: tuple[EventSpec, ...] = (
    _spec("RB-SAF-001", "SEGURIDAD", "ERROR", "Emergencia ACTIVA (origen: {source})",
          "Dejar el brazo en condición segura a mano y liberar el pulsador."),
    _spec("RB-SAF-002", "SEGURIDAD", "WARN", "Pulsador de emergencia liberado, enclavamiento pendiente",
          "Confirmar el rearme con la pulsación mantenida (~2 s) tras verificar el brazo."),
    _spec("RB-SAF-003", "SEGURIDAD", "INFO", "Rearme de emergencia confirmado; el robot NO se mueve solo",
          "Volver a ordenar la ejecución de forma explícita."),
    _spec("RB-SAF-004", "SEGURIDAD", "WARN", "Comando rechazado por el firmware: {command} ({reason})",
          "Corregir la causa indicada; no se reintenta a ciegas."),
    _spec("RB-SAF-005", "SEGURIDAD", "WARN", "Límite excedido: {detail}",
          "Reducir el objetivo dentro de los límites de producto antes de repetir."),
    _spec("RB-SAF-006", "SEGURIDAD", "ERROR", "Timeout de heartbeat ({timeout_ms} ms)",
          "Reconectar y consultar el estado real del robot antes de desbloquear nada."),
    _spec("RB-SAF-007", "SEGURIDAD", "WARN", "Calibración ausente o inválida: movimiento bloqueado",
          "Calibrar los seis ejes y verificar la lectura antes de mover."),
    _spec("RB-SAF-008", "SEGURIDAD", "INFO", "Botón EXECUTE pulsado (origen: {source})",
          "Confirmar Sí/No en la interfaz; sin respuesta la solicitud queda pendiente."),
    _spec("RB-SAF-009", "SEGURIDAD", "INFO", "Ejecución confirmada por el operador",
          "Vigilar el primer movimiento con la mano fuera del volumen de trabajo."),
    _spec("RB-SAF-010", "SEGURIDAD", "WARN", "Confirmación de EXECUTE cancelada: {reason}",
          "Volver a solicitar la ejecución cuando la sesión esté estable."),
    _spec("RB-SAF-011", "SEGURIDAD", "WARN", "Cuenta regresiva autónoma de {seconds} s iniciada",
          "Pulsar la emergencia para abortar si no se desea ejecutar."),
)

# --- Movimiento -----------------------------------------------------------------
_MOTION: tuple[EventSpec, ...] = (
    _spec("RB-MOT-001", "MOVIMIENTO", "INFO", "Jogging {joint}: {delta}",
          "Nada si el movimiento es el esperado."),
    _spec("RB-MOT-002", "MOVIMIENTO", "INFO", "Trayectoria planificada: {kind} de {duration} s",
          "Revisar la simulación antes de ejecutar en hardware."),
    _spec("RB-MOT-003", "MOVIMIENTO", "ERROR", "Planificación rechazada: {reason}",
          "Ajustar el objetivo o el multiplicador de velocidad."),
    _spec("RB-MOT-004", "MOVIMIENTO", "INFO", "Multiplicador global de velocidad: {percent} %",
          "Recordar que solo puede reducir los límites por eje, nunca elevarlos."),
    _spec("RB-MOT-005", "MOVIMIENTO", "INFO", "Servos habilitados: los ejes se mantienen en su posición",
          "Con los servos rígidos el brazo no se mueve a mano; usar el jogging o deshabilitar."),
    _spec("RB-MOT-006", "MOVIMIENTO", "INFO", "Servos libres: se pueden mover a mano",
          "El gemelo sigue la posición real de los servos. Habilitar para usar el jogging."),
    _spec("RB-MOT-007", "MOVIMIENTO", "INFO", "Jogging cartesiano {axis}: {delta}",
          "Nada si el movimiento es el esperado; si el destino queda fuera del alcance, se dice en el registro."),
)

# --- Calibración -----------------------------------------------------------------
_CALIBRATION: tuple[EventSpec, ...] = (
    _spec("RB-CAL-001", "CALIBRACIÓN", "INFO", "Calibración leída del robot y verificada (CRC {crc})",
          "Nada; el movimiento queda habilitado."),
    _spec("RB-CAL-002", "CALIBRACIÓN", "INFO", "Calibración escrita y releída con éxito (huella {hash})",
          "Guardar copia del certificado de calibración."),
    _spec("RB-CAL-003", "CALIBRACIÓN", "ERROR", "Calibración inválida: {reason}",
          "Repetir la captura de los ejes afectados."),
    _spec("RB-CAL-004", "CALIBRACIÓN", "WARN", "La escala servo↔eje no está ratificada (`A-08`)",
          "Medir una vuelta completa por eje y ratificar `counts_per_rad` en banco."),
    # --- asistente «Calibrar robot» (`CAL-01`) -------------------------------------
    _spec("RB-CAL-005", "CALIBRACIÓN", "INFO", "Cero marcado en {joint} ({counts} counts)",
          "Nada: sigue con el resto de ejes antes de guardar."),
    _spec("RB-CAL-006", "CALIBRACIÓN", "INFO", "Copia local de la calibración: {path}",
          "Nada: la memoria del robot es la autoridad; el archivo es un respaldo."),
    _spec("RB-CAL-007", "CALIBRACIÓN", "INFO", "Asistente de calibración: {detail}",
          "Nada: el asistente solo lee posiciones; no mueve ningún motor."),
)

# --- Programa ---------------------------------------------------------------------
_PROGRAM: tuple[EventSpec, ...] = (
    _spec("RB-PRG-001", "PROGRAMA", "INFO", "Programa {program_id} subido y verificado ({bytes} B, CRC {crc})",
          "Nada; el programa queda como activo en la EEPROM."),
    _spec("RB-PRG-002", "PROGRAMA", "ERROR", "Subida rechazada: {reason}",
          "Corregir el programa; el programa anterior sigue activo e intacto."),
    _spec("RB-PRG-003", "PROGRAMA", "ERROR", "Programa inválido: {reason}",
          "Volver a compilar; no se ejecuta un programa incompleto ni corrupto."),
    _spec("RB-PRG-004", "PROGRAMA", "INFO", "Ejecución iniciada (programa {program_id})",
          "Vigilar el primer movimiento con la mano fuera del volumen de trabajo."),
    _spec("RB-PRG-005", "PROGRAMA", "WARN", "PAUSE solicitado",
          "El movimiento en curso termina antes de pausar (checkpoint en límite de instrucción)."),
    _spec("RB-PRG-006", "PROGRAMA", "INFO", "RESUME: continúa desde el checkpoint",
          "Nada si el robot está en condición segura."),
    _spec("RB-PRG-007", "PROGRAMA", "WARN", "STOP: la próxima ejecución empieza por la primera instrucción",
          "Nada; el programa queda detenido."),
    _spec("RB-PRG-008", "PROGRAMA", "INFO", "Programa terminado ({reason})",
          "Nada; el robot vuelve a reposo con la sesión viva."),
    _spec("RB-PRG-009", "PROGRAMA", "WARN", "Espera de entrada agotada ({input_id}, {timeout_ms} ms)",
          "Comprobar el sensor o el cableado de la entrada antes de repetir."),
)

# --- EEPROM ------------------------------------------------------------------------
_EEPROM: tuple[EventSpec, ...] = (
    _spec("RB-MEM-001", "EEPROM", "INFO", "Puntero de programa actualizado (ranura {slot}, seq {seq})",
          "Nada; el *staging* A/B conserva el programa anterior hasta verificar el nuevo."),
    _spec("RB-MEM-002", "EEPROM", "ERROR", "Fallo de EEPROM: {reason}",
          "Comprobar el bus I2C y la alimentación; no se activó ningún programa a medias."),
)

# --- Diagnóstico --------------------------------------------------------------------
_DIAGNOSTICS: tuple[EventSpec, ...] = (
    _spec("RB-DIA-001", "DIAGNÓSTICO", "INFO", "Autotest de protocolo: {passed} correctos, {failed} fallos",
          "Nada si `failed` es 0; si no, revisar el firmware antes de operar."),
    _spec("RB-DIA-002", "DIAGNÓSTICO", "INFO", "Barrido de servos: {count} IDs responden",
          "Anotar los IDs para la calibración."),
    _spec("RB-DIA-003", "DIAGNÓSTICO", "WARN", "Faltan servos en el bus: {detail}",
          "Revisar alimentación y cadena del bus FE-URT-1."),
)

# --- Modelo y gemelo ------------------------------------------------------------------
_MODEL: tuple[EventSpec, ...] = (
    _spec("RB-MDL-001", "MODELO", "INFO", "Modelo cargado: {name} ({links} eslabones)",
          "Nada; el gemelo muestra la cinemática del modelo seleccionado."),
    _spec("RB-MDL-002", "MODELO", "WARN", "No hay ningún modelo seleccionado",
          "Importar o seleccionar un URDF; el gemelo queda sin geometría hasta entonces."),
    _spec("RB-MDL-003", "MODELO", "ERROR", "Importación fallida: {reason}",
          "Revisar la ruta del URDF y los recursos (mallas) referenciados."),
    _spec("RB-MDL-004", "MODELO", "WARN", "Modelo cargado con avisos: {detail}",
          "Revisar las mallas o rutas avisadas; el gemelo puede estar incompleto."),
    _spec("RB-MDL-005", "MODELO", "INFO", "Modelo del robot cargado automáticamente: {name} ({mode})",
          "Es el URDF incluido en el repositorio. Se puede cambiar desde el gestor de modelos."),
)

# --- Interfaz ---------------------------------------------------------------------------
_UI: tuple[EventSpec, ...] = (
    _spec("RB-UI-001", "INTERFAZ", "INFO", "Tema cambiado a {theme}",
          "Nada; la preferencia se guarda para el próximo arranque."),
    _spec("RB-UI-002", "INTERFAZ", "INFO", "Modo {mode} activado",
          "En simulación offline ningún comando llega al robot."),
    _spec("RB-UI-008", "INTERFAZ", "ERROR", "Fallo no controlado: {detail}",
          "Revisar la traza en la consola y reiniciar; informar del fallo con ese detalle."),
    _spec("RB-UI-009", "INTERFAZ", "INFO", "Cierre de la aplicación confirmado por el usuario",
          "Nada: la aplicación se cierra de forma ordenada."),
    _spec("RB-UI-010", "INTERFAZ", "INFO", "Cierre de la aplicación cancelado por el usuario",
          "Nada: la aplicación sigue abierta."),
    # Ojo con la numeración: `RB-PRG-001`..`RB-PRG-009` ya existen (subida, ejecución, pausa…). El
    # editor de secuencia usa el siguiente libre. Un código repetido se colapsaría en el diccionario
    # del catálogo y la comprobación `check_event_codes_unique.py` lo detecta.
    _spec("RB-PRG-010", "PROGRAMA", "INFO", "Secuencia editada: {detail}",
          "Nada: la secuencia se puede simular o compilar cuando esté lista."),
    _spec("RB-PRG-011", "PROGRAMA", "INFO",
          "Secuencia compilada: {instructions} instrucciones, {bytes} B, CRC {crc}",
          "Se puede probar en el gemelo o en el robot antes de guardarla."),
    _spec("RB-PRG-012", "PROGRAMA", "INFO",
          "Prueba en el robot sin guardar: {instructions} instrucciones (programa {program_id})",
          "La EEPROM no se ha tocado; para dejarla guardada, usar «Subir a EEPROM»."),
    _spec("RB-UI-006", "INTERFAZ", "INFO", "Vista del gemelo: {detail}",
          "Nada: es una preferencia de presentación, no afecta al robot."),
    _spec("RB-UI-007", "INTERFAZ", "INFO", "Vista del gemelo reiniciada al encuadre inicial",
          "Nada: no se ha movido ninguna articulación."),
    _spec("RB-UI-003", "INTERFAZ", "WARN", "Modo hardware solicitado sin sesión: {reason}",
          "Conectar el robot para operar el hardware."),
)

# --- Puntos guardados y simulación offline --------------------------------------
# Existen porque el jogging y las secuencias offline necesitan decir qué se guardó, qué se simuló y
# qué **no** se pudo hacer. Guardar un punto no toca el robot: es dato de la aplicación.
_WORKSPACE: tuple[EventSpec, ...] = (
    _spec("RB-WPT-001", "INTERFAZ", "INFO", "Punto guardado: {name} ({angles})",
          "Nada: el punto queda disponible para las secuencias."),
    _spec("RB-WPT-002", "INTERFAZ", "INFO", "Punto eliminado: {name}",
          "Nada si el borrado era lo que se quería."),
    _spec("RB-WPT-003", "INTERFAZ", "WARN", "Punto no disponible: {reason}",
          "Guardar de nuevo el punto o quitarlo de la secuencia."),
    _spec("RB-WPT-004", "INTERFAZ", "WARN", "No se pudo leer el archivo de puntos: {reason}",
          "Revisar assets/waypoints.json; no se ha sobrescrito nada."),
    _spec("RB-SIM-001", "MOVIMIENTO", "INFO", "Simulación iniciada en el gemelo: {detail}",
          "Nada: no se envía ningún comando y no llega nada al robot."),
    _spec("RB-SIM-002", "MOVIMIENTO", "INFO", "Simulación detenida: {detail}",
          "Nada si la parada era lo que se quería."),
    _spec("RB-SIM-003", "MOVIMIENTO", "WARN", "No se puede simular: {reason}",
          "Cargar el modelo del gemelo o revisar la secuencia antes de simular."),
    _spec("RB-WPT-005", "MOVIMIENTO", "INFO", "Movimiento a {detail} en el robot real",
          "Comprobar que el brazo tiene espacio libre alrededor."),
)

# --- Sandbox educativo (E8): editor por bloques ---------------------------------
# Los bloques son **datos** y se compilan al mismo formato de programa que la secuencia
# (`EDU-01`): por eso no hay eventos de "ejecución de código" —no existe— y el resto de la
# trazabilidad (compilar, probar sin guardar, simular) reutiliza `RB-PRG-011`, `RB-PRG-012` y
# `RB-SIM-001`. Solo se añade lo que es propio del editor.
_EDU: tuple[EventSpec, ...] = (
    _spec("RB-EDU-001", "PROGRAMA", "INFO", "Programa por bloques editado: {detail}",
          "Nada: compilar cuando el programa esté listo."),
    _spec("RB-EDU-002", "PROGRAMA", "WARN", "Bloques no compilables: {reason}",
          "Revisar los bloques señalados (puntos guardados, bucles y límites del formato)."),
    _spec("RB-EDU-003", "PROGRAMA", "INFO", "Script de Python ejecutado en el sandbox: {detail}",
          "Nada: el script solo ha construido el programa; ejecutarlo es la acción siguiente."),
    _spec("RB-EDU-004", "PROGRAMA", "WARN", "El script de Python no se pudo ejecutar: {reason}",
          "Revisar el script (la consola del panel señala la línea) y volver a comprobarlo."),
    _spec("RB-EDU-005", "PROGRAMA", "WARN", "Sandbox de Python detenido: {reason}",
          "Si el script se quedó en un bucle, quitar la repetición infinita y volver a lanzarlo."),
)

EVENTS: dict[str, EventSpec] = {
    spec.code: spec
    for spec in (
        *_LINK,
        *_SAFETY,
        *_MOTION,
        *_CALIBRATION,
        *_PROGRAM,
        *_EEPROM,
        *_DIAGNOSTICS,
        *_MODEL,
        *_UI,
        *_WORKSPACE,
        *_EDU,
    )
}


def spec_for(code: str) -> EventSpec:
    """Devuelve la definición del código. Un código desconocido es un error de programación."""
    try:
        return EVENTS[code]
    except KeyError as exc:
        raise KeyError(
            f"código de evento desconocido: {code!r}; añádelo al catálogo (docs/ui/event_catalogue.md)"
        ) from exc


def describe(code: str, **fields: object) -> tuple[str, str, str, str, str]:
    """``(componente, severidad, detalle, acción, etiqueta)`` para un código."""
    spec = spec_for(code)
    return (
        spec.component,
        spec.severity,
        spec.render_detail(**fields),
        spec.action,
        SEVERITY_LABELS[spec.severity],
    )


def catalogue() -> list[EventSpec]:
    """Catálogo ordenado por código, para la documentación y la pestaña de diagnósticos."""
    return [EVENTS[code] for code in sorted(EVENTS)]