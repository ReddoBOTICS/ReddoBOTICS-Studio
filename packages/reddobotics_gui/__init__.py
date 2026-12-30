"""ReddoBOTICS Studio GUI (PySide6).

La GUI es **cliente** del núcleo compartido: nunca abre el puerto serie en su hilo, nunca planifica
por su cuenta y nunca reimplementa MoveJ/MoveL. El trabajo pesado (importación, validación, E/S
serie, planificación) ocurre en hilos aparte y los resultados llegan por señales.

Piezas (E4 + E7):

* ``model_manager`` — diálogo de importación/validación/selección de modelos;
* ``twin`` — gemelo digital con estados de dato real/simulado/anticuado/no disponible;
* ``tokens`` — tokens de diseño y QSS (única fuente de colores, radios y geometría);
* ``icons`` — iconos SVG con contrato verificado;
* ``event_codes`` / ``event_log`` — catálogo y registro de eventos;
* ``telemetry`` / ``ui_policy`` — telemetría medida y política de habilitación (segunda barrera);
* ``shell`` — ventana principal (topbar, riel, gemelo, dock, registro, barra de estado);
* ``panels`` — paneles de trabajo del dock;
* ``startup`` — splash, landing y pantalla de conexión;
* ``session_worker`` — sesión y motor de movimiento en un hilo propio;
 * ``simulation`` — reproducción de la secuencia en el gemelo cuando no hay robot (los puntos
   guardados viven en `reddobotics_core.waypoints`, compartidos con la biblioteca);
* ``app`` — controlador que une todo.
"""

from .app import RobotApp, default_calibrations_dir, install_excepthook, main
from .block_canvas import BlockCanvasView, BlockPalettePanel, BlockVisualEditor
from .block_runner import BlockLiveRunner, LiveRunnerAdapter
from .blocks import Block, BlockError, BlockKind, BlockProgram, BlockWorkspace, CanvasStack
from .calibration_wizard import (
    CALIBRATION_MAX_COUNTS,
    CalibrationWizard,
    JointRow,
    RangeBar,
    assign_detected_ids,
)
from .servo_scan import ServoScanDialog, scan_summary
from .event_codes import EVENTS, EventSpec, catalogue, describe, spec_for
from .event_log import EventLog, LogEvent
from .icons import IconContractError, IconSet
from .log_view import LogBar, LogView
from .model_manager import ModelManagerDialog, default_models_root
from .panels import (
    BlocksPanel,
    CalibrationPanel,
    DelayDelegate,
    DiagnosticsPanel,
    IoPanel,
    JogPanel,
    PanelBase,
    ProgramsPanel,
    RgbPanel,
    RgbRingsIndicator,
    Sparkline,
    StepperPanel,
    TelemetryPanel,
    ToolsPanel,
    WaypointsPanel,
)
from .session_worker import SessionWorker
from .shell import (
    EmergencyClearButton,
    EmergencyOverlay,
    ExecuteConfirmDialog,
    MainWindow,
    StateChip,
)
from .python_sandbox import DEFAULT_TIMEOUT_MS, SandboxWorker
from .simulation import SimulationPlayer
from .startup import ConnectionScreen, LandingScreen, SplashScreen
from .telemetry import (
    SIN_NUMERO_DE_SERIE,
    TelemetrySnapshot,
    fault_labels,
    serial_label,
    state_name,
)
from .tokens import DARK, DEFAULT_THEME, LAYOUT, LIGHT, TOKENS, build_qss, token
from .twin import DataState, DigitalTwinWidget, InertiaCameraStyle, twin_available
from .ui_policy import CONNECTED, DISCONNECTED, OFFLINE, RobotUiState, UiMode, UiPolicy
from .workers import ImportWorker, ValidateWorker, start_worker


__all__ = [
    "CALIBRATION_MAX_COUNTS",
    "CONNECTED",
    "BlocksPanel",
    "BlockLiveRunner",
    "CalibrationPanel",
    "CalibrationWizard",
    "ConnectionScreen",
    "DARK",
    "DEFAULT_THEME",
    "DISCONNECTED",
    "DataState",
    "DelayDelegate",
    "DiagnosticsPanel",
    "DigitalTwinWidget",
    "EVENTS",
    "EmergencyClearButton",
    "EmergencyOverlay",
    "EventLog",
    "EventSpec",
    "ExecuteConfirmDialog",
    "IconContractError",
    "IconSet",
    "ImportWorker",
    "InertiaCameraStyle",
    "IoPanel",
    "JogPanel",
    "JointRow",
    "LAYOUT",
    "LIGHT",
    "LandingScreen",
    "LiveRunnerAdapter",
    "LogBar",
    "LogEvent",
    "LogView",
    "MainWindow",
    "ModelManagerDialog",
    "OFFLINE",
    "PanelBase",
    "ProgramsPanel",
    "RangeBar",
    "DEFAULT_TIMEOUT_MS",
    "SandboxWorker",
    "RgbPanel",
    "RgbRingsIndicator",
    "RobotApp",
    "SIN_NUMERO_DE_SERIE",
    "RobotUiState",
    "ServoScanDialog",
    "SessionWorker",
    "SimulationPlayer",
    "SplashScreen",
    "Sparkline",
    "StateChip",
    "StepperPanel",
    "TOKENS",
    "TelemetryPanel",
    "TelemetrySnapshot",
    "ToolsPanel",
    "UiMode",
    "UiPolicy",
    "ValidateWorker",
    "WaypointsPanel",
    "assign_detected_ids",
    "build_qss",
    "catalogue",
    "default_calibrations_dir",
    "default_models_root",
    "describe",
    "fault_labels",
    "install_excepthook",
    "main",
    "scan_summary",
    "serial_label",
    "spec_for",
    "start_worker",
    "state_name",
    "token",
    "twin_available",
]

