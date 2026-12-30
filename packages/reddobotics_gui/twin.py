"""Digital twin: the imported model rendered in a PyVistaQt widget.

Design rules taken from the approved UX/architecture documents:

* the twin is a **view**: it never opens the serial port and never sends a command;
* dragging without an active tool only moves the **camera**, and the camera has moderate
  visual inertia that affects nothing but the view;
* joint/TCP picking requires an explicitly enabled tool (`set_pick_enabled(True)`);
* the data source is always stated in words (real telemetry, simulated, stale, unavailable):
  colour alone never carries the meaning.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import QLabel, QVBoxLayout, QWidget

from reddobotics_core import Pose, create_backend
from reddobotics_core.urdf_loader import parse_visuals, rpy_to_matrix

from .data_state import STATE_TEXT, STATE_TOKEN, DataState
from .tokens import token

__all__ = [
    "STATE_TEXT",
    "STATE_TOKEN",
    "DataState",
    "DigitalTwinWidget",
    "InertiaCameraStyle",
    "twin_available",
]


def twin_available() -> bool:
    """True when this interpreter can create a PyVistaQt render widget."""
    try:
        from pyvistaqt import QtInteractor  # noqa: F401
    except Exception:  # noqa: BLE001 - missing dependency means "not available"
        return False
    return True


class InertiaCameraStyle:
    """Camera style with smooth 3D orbit, pixel-accurate pan, clamped wheel zoom, and inertia.

    Uses ``vtkInteractorStyleUser`` so VTK's built-in ``TrackballCamera`` bindings (such as right
    click Dolly) do not compete with our controls:
    * Left drag orbits (azimuth/elevation) with moderate visual inertia.
    * Right or middle drag pans the camera ``Position`` and ``FocalPoint`` 1:1 in the view plane.
    * Mouse wheel zooms smoothly toward/away from the focal point within safe distance limits.
    """

    _ROTATE_GAIN = 0.25
    _ZOOM_FACTOR = 1.12
    _MIN_ZOOM_DIST = 0.12
    _MAX_ZOOM_DIST = 12.0

    def __init__(self) -> None:
        import vtk

        self._vtk = vtk
        self.style = vtk.vtkInteractorStyleUser()
        self.velocity = [0.0, 0.0]
        self.pick_enabled = False
        self.on_pick = None
        self._mode: str | None = None
        self._last: tuple[int, int] | None = None
        self._moved = 0
        style = self.style
        style.AddObserver("LeftButtonPressEvent", self._on_left_press)
        style.AddObserver("LeftButtonReleaseEvent", self._on_left_release)
        style.AddObserver("MouseMoveEvent", self._on_move)
        style.AddObserver("MiddleButtonPressEvent", self._on_pan_press)
        style.AddObserver("MiddleButtonReleaseEvent", self._on_release)
        style.AddObserver("RightButtonPressEvent", self._on_pan_press)
        style.AddObserver("RightButtonReleaseEvent", self._on_release)
        style.AddObserver("MouseWheelForwardEvent", self._on_wheel_forward)
        style.AddObserver("MouseWheelBackwardEvent", self._on_wheel_backward)

    # ------------------------------------------------------------- observers
    def _interactor(self):
        return self.style.GetInteractor()

    def _renderer(self):
        return self._interactor().GetRenderWindow().GetRenderers().GetFirstRenderer()

    def _camera(self):
        return self._renderer().GetActiveCamera()

    def _on_left_press(self, _obj, _event) -> None:
        self._mode = "rotate"
        self._last = self._interactor().GetEventPosition()
        self._moved = 0
        self.velocity = [0.0, 0.0]

    def _on_pan_press(self, _obj, _event) -> None:
        self._mode = "pan"
        self._last = self._interactor().GetEventPosition()
        self._moved = 0
        self.velocity = [0.0, 0.0]

    def _on_move(self, _obj, _event) -> None:
        if self._mode is None or self._last is None:
            return
        position = self._interactor().GetEventPosition()
        dx = position[0] - self._last[0]
        dy = position[1] - self._last[1]
        self._last = position
        self._moved += abs(dx) + abs(dy)
        # Pan debe responder 1:1 al puntero sin deslizarse por inercia tras soltar.
        if self._mode == "pan":
            self.velocity = [0.0, 0.0]
        else:
            self.velocity = [0.8 * self.velocity[0] + 0.2 * dx, 0.8 * self.velocity[1] + 0.2 * dy]
        self._apply(dx, dy, mode=self._mode)

    def _on_wheel_forward(self, _obj, _event) -> None:
        self.velocity = [0.0, 0.0]
        self._zoom(self._ZOOM_FACTOR)

    def _on_wheel_backward(self, _obj, _event) -> None:
        self.velocity = [0.0, 0.0]
        self._zoom(1.0 / self._ZOOM_FACTOR)

    def _zoom(self, factor: float) -> None:
        camera = self._camera()
        if not hasattr(camera, "GetPosition") or not hasattr(camera, "GetFocalPoint"):
            return
        pos = np.asarray(camera.GetPosition(), dtype=float)
        fp = np.asarray(camera.GetFocalPoint(), dtype=float)
        vec = fp - pos
        dist = float(np.linalg.norm(vec))
        if dist < 1e-9:
            return
        view_dir = vec / dist
        new_dist = max(self._MIN_ZOOM_DIST, min(self._MAX_ZOOM_DIST, dist / float(factor)))
        new_pos = fp - view_dir * new_dist
        camera.SetPosition(float(new_pos[0]), float(new_pos[1]), float(new_pos[2]))
        self._reset_clipping_and_render()

    def _pan_camera(self, camera, dx: float, dy: float) -> None:
        if not hasattr(camera, "GetPosition") or not hasattr(camera, "GetFocalPoint"):
            center = camera.GetWindowCenter()
            camera.SetWindowCenter(center[0] - dx * 0.002, center[1] + dy * 0.002)
            return
        pos = np.asarray(camera.GetPosition(), dtype=float)
        fp = np.asarray(camera.GetFocalPoint(), dtype=float)
        up = np.asarray(camera.GetViewUp(), dtype=float)
        vec = fp - pos
        dist = float(np.linalg.norm(vec))
        if dist < 1e-9:
            return
        view_dir = vec / dist
        right = np.cross(view_dir, up)
        right_norm = float(np.linalg.norm(right))
        if right_norm < 1e-9:
            return
        right = right / right_norm
        cam_up = np.cross(right, view_dir)
        interactor = self._interactor()
        size = interactor.GetSize() if hasattr(interactor, "GetSize") else (800, 600)
        height_px = max(200.0, float(size[1]))
        view_angle = float(camera.GetViewAngle()) if hasattr(camera, "GetViewAngle") else 30.0
        world_height = 2.0 * dist * math.tan(math.radians(view_angle * 0.5))
        world_per_px = world_height / height_px
        shift = (-float(dx) * right - float(dy) * cam_up) * world_per_px
        new_pos = pos + shift
        new_fp = fp + shift
        camera.SetPosition(float(new_pos[0]), float(new_pos[1]), float(new_pos[2]))
        camera.SetFocalPoint(float(new_fp[0]), float(new_fp[1]), float(new_fp[2]))

    def _reset_clipping_and_render(self) -> None:
        interactor = self._interactor()
        rw = interactor.GetRenderWindow()
        if hasattr(rw, "GetRenderers"):
            renderer = rw.GetRenderers().GetFirstRenderer()
            if renderer is not None and hasattr(renderer, "ResetCameraClippingRange"):
                renderer.ResetCameraClippingRange()
        rw.Render()

    def _apply(
        self, dx: float, dy: float, gain: float = _ROTATE_GAIN, mode: str | None = None
    ) -> None:
        camera = self._camera()
        active_mode = mode if mode is not None else self._mode
        if active_mode == "pan":
            self._pan_camera(camera, dx, dy)
        else:
            camera.Azimuth(-dx * gain)
            camera.Elevation(dy * gain)
            if hasattr(camera, "OrthogonalizeViewUp"):
                camera.OrthogonalizeViewUp()
        self._reset_clipping_and_render()

    def _on_left_release(self, _obj, _event) -> None:
        # A click without movement is a pick request, and only with a tool enabled.
        if (
            self._mode == "rotate"
            and self._moved <= 2
            and self.pick_enabled
            and self.on_pick is not None
        ):
            self.on_pick(self._interactor().GetEventPosition())
        self._mode = None
        self._last = None

    def _on_release(self, _obj, _event) -> None:
        self._mode = None
        self._last = None

    # -------------------------------------------------------------- inertia
    def step(self, decay: float = 0.90, threshold: float = 0.6) -> bool:
        """One inertia tick. Returns True while the camera is still moving."""
        vx, vy = self.velocity
        if abs(vx) < threshold and abs(vy) < threshold:
            self.velocity = [0.0, 0.0]
            return False
        self._apply(vx, vy)
        self.velocity = [vx * decay, vy * decay]
        return True

    def stop(self) -> None:
        """Corta la inercia en el acto (se usa al reiniciar la vista para que no siga girando)."""
        self.velocity = [0.0, 0.0]
        self._mode = None
        self._last = None


class DigitalTwinWidget(QWidget):
    """Embeds a PyVistaQt render widget and shows the robot at a given configuration."""

    joint_picked = Signal(str)
    link_picked = Signal(str)

    def __init__(self, parent: QWidget | None = None, backend_name: str = "numpy") -> None:
        super().__init__(parent)
        from pyvistaqt import QtInteractor

        self._backend_name = backend_name
        self._backend = None
        self._urdf_path: Path | None = None
        self._mesh_actors: dict[str, list] = {}
        self._visual_origins: dict[int, np.ndarray] = {}
        self._frame_actors: dict[str, object] = {}
        self._link_actors: dict[str, list] = {}
        self._state = DataState.UNAVAILABLE
        self._age_s: float | None = None
        self._last_q = None
        # La cuadrícula nace **oculta** (vista limpia por defecto) y la preferencia se recuerda
        # aunque todavía no haya modelo cargado.
        self._grid_visible = False
        self._grid_actor: object | None = None
        self._initial_camera: tuple | None = None

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.plotter = QtInteractor(self)
        layout.addWidget(self.plotter.interactor, 1)

        self._state_label = QLabel(STATE_TEXT[DataState.UNAVAILABLE])
        self._state_label.setObjectName("Data")
        self._state_label.setMargin(8)
        # WidgetAttribute is a Qt enum, not a member of the widget instance: asking the
        # label for it raises AttributeError on PySide6 6.x.
        self._state_label.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
        layout.addWidget(self._state_label)

        self.camera_style = InertiaCameraStyle()
        self.camera_style.on_pick = self._on_pick
        self.plotter.interactor.SetInteractorStyle(self.camera_style.style)

        self._inertia_timer = QTimer(self)
        self._inertia_timer.setInterval(16)  # ~60 Hz
        self._inertia_timer.timeout.connect(self._on_inertia_tick)
        self._inertia_timer.start()

        self._apply_state_style()

    # ----------------------------------------------------------------- model
    @property
    def backend(self):
        return self._backend

    @property
    def model_path(self) -> Path | None:
        return self._urdf_path

    @staticmethod
    def _resolve_visual_mesh_path(base_dir: Path, mesh_path: str) -> Path:
        """Prefer a pre-baked binary ``.vtp`` sibling when present (faster load + per-face RGB)."""
        declared = base_dir / mesh_path
        if declared.suffix.lower() != ".vtp":
            sibling_vtp = declared.with_suffix(".vtp")
            if sibling_vtp.is_file():
                return sibling_vtp
            alt_vtp = base_dir / "meshes" / "vtp" / f"{declared.stem}.vtp"
            if alt_vtp.is_file():
                return alt_vtp
        return declared

    @staticmethod
    def _mesh_rgb_scalars(mesh) -> tuple[str, str] | None:
        """Return ``(array_name, preference)`` if ``mesh`` carries embedded RGB/RGBA colors."""
        for preference, dataset in (("cell", getattr(mesh, "cell_data", None)), ("point", getattr(mesh, "point_data", None))):
            if dataset is None:
                continue
            keys = list(dataset.keys())
            for target in ("rgba", "rgb"):
                for name in keys:
                    if str(name).lower() != target:
                        continue
                    arr = dataset[name]
                    shape = getattr(arr, "shape", ())
                    if len(shape) == 2 and shape[1] in (3, 4):
                        return str(name), preference
        return None

    def load_model(self, urdf_path: str | Path, backend_name: str | None = None) -> tuple:
        """Load a URDF and build one actor per visual mesh.

        Returns ``(model_info, warnings, errors)``. Errors mean the model could not be
        rendered completely; they are returned instead of being hidden.
        """
        path = Path(urdf_path)
        backend = create_backend(path, backend_name or self._backend_name)
        visuals, warnings, errors = parse_visuals(path)
        self.clear()
        self._backend = backend
        self._urdf_path = path

        import pyvista

        for visual in visuals:
            mesh_file = self._resolve_visual_mesh_path(path.parent, visual.mesh_path)
            mesh = pyvista.read(str(mesh_file))
            if tuple(visual.scale) != (1.0, 1.0, 1.0):
                mesh.scale(visual.scale, inplace=True)
            rgb_scalars = self._mesh_rgb_scalars(mesh)
            if rgb_scalars is not None:
                scalar_name, preference = rgb_scalars
                actor = self.plotter.add_mesh(
                    mesh,
                    scalars=scalar_name,
                    rgb=True,
                    preference=preference,
                    show_scalar_bar=False,
                    smooth_shading=False,
                    reset_camera=False,
                    name=f"{visual.link}:{visual.mesh_path}",
                )
            else:
                actor = self.plotter.add_mesh(
                    mesh,
                    color=visual.color or "#9AA3B0",
                    smooth_shading=False,
                    reset_camera=False,
                    name=f"{visual.link}:{visual.mesh_path}",
                )
            origin = np.eye(4)
            origin[:3, :3] = rpy_to_matrix(visual.origin_rpy)
            origin[:3, 3] = visual.origin_xyz
            self._visual_origins[id(actor)] = origin
            self._mesh_actors.setdefault(visual.link, []).append((visual, actor))
            self._link_actors.setdefault(visual.link, []).append(actor)

        # Links without a mesh still get a small marker so the chain stays visible.
        # For models that already carry visual meshes, hide the placeholder sphere on the
        # virtual TCP frame (e.g. ``tool0``) so it does not protrude from the flange mesh.
        has_visual_meshes = bool(self._mesh_actors)
        tcp_frame = getattr(backend.info, "tcp_frame_name", None)
        for link in backend.info.frames:
            if link in self._link_actors:
                continue
            marker = self.plotter.add_mesh(
                pyvista.Sphere(radius=0.008, center=(0, 0, 0)),
                color="#7B8290",
                reset_camera=False,
                name=f"frame:{link}",
            )
            if has_visual_meshes and link == tcp_frame:
                try:
                    marker.SetVisibility(0)
                except AttributeError:
                    pass
            self._frame_actors[link] = marker
            self._link_actors.setdefault(link, []).append(marker)

        self.plotter.add_axes()
        # La cuadrícula (grilla) se crea **oculta**: se enciende con el botón del shell. Así la vista
        # por defecto es limpia (decisión de la revisión de E7) y el usuario la enciende si la quiere.
        self._grid_actor = self.plotter.show_grid(color=token("color-border-subtle"))
        self._apply_grid_visibility()
        self.set_joint_positions(np.zeros(backend.dof), DataState.SIMULATED)
        self.reset_camera()
        # Se guarda el encuadre inicial **completo** (posición, punto focal y vector «arriba») para
        # poder volver a él: `reset_camera()` de VTK reencuadra la distancia pero **conserva** la
        # orientación, así que no sirve para deshacer un giro de cámara (defecto medido: 50,38° de
        # desviación tras girar 70° y pulsar «reiniciar vista»).
        self._initial_camera = self._camera_state()
        return backend.info, warnings, errors

    def clear(self) -> None:
        self.plotter.clear()
        self._mesh_actors.clear()
        self._visual_origins.clear()
        self._frame_actors.clear()
        self._link_actors.clear()
        self._backend = None
        self._urdf_path = None
        self._grid_actor = None  # el actor de la grilla se destruye con la escena
        self._initial_camera = None  # sin modelo no hay encuadre inicial que restaurar

    # ------------------------------------------------------------- posiciones simuladas
    def joint_positions(self):
        """Última configuración dibujada (radianes del modelo), o ``None`` si no hay modelo.

        La usa la simulación: el jogging y las secuencias offline mueven el gemelo a partir de lo
        que hay dibujado, sin inventar una posición inicial.
        """
        return None if self._last_q is None else np.array(self._last_q, dtype=float)

    # ------------------------------------------------------------- positions
    def set_joint_positions(
        self,
        q,
        state: DataState = DataState.SIMULATED,
        age_s: float | None = None,
    ) -> None:
        """Place every link for the configuration ``q`` and state where the data comes from."""
        if self._backend is None:
            self.set_data_state(DataState.UNAVAILABLE)
            return
        q = np.asarray(q, dtype=float)
        self._last_q = q.copy()  # la simulación parte de aquí (nunca de una pose inventada)
        poses = self._backend.link_poses(q)
        for link, entries in self._mesh_actors.items():
            link_pose = poses.get(link)
            if link_pose is None:
                continue
            for visual, actor in entries:
                origin = self._visual_origins.get(id(actor))
                if origin is None:
                    origin = np.eye(4)
                    origin[:3, :3] = rpy_to_matrix(visual.origin_rpy)
                    origin[:3, 3] = visual.origin_xyz
                    self._visual_origins[id(actor)] = origin
                actor.user_matrix = link_pose.matrix @ origin
        for link, marker in self._frame_actors.items():
            link_pose = poses.get(link)
            if link_pose is not None:
                marker.user_matrix = link_pose.matrix
        self.set_data_state(state, age_s)
        self.plotter.render()

    def set_data_state(self, state: DataState, age_s: float | None = None) -> None:
        """State the source of what is displayed. The label says it in words."""
        self._state = state
        self._age_s = age_s
        self._apply_state_style()

    @property
    def data_state(self) -> DataState:
        return self._state

    def state_text(self) -> str:
        return self._state_label.text()

    def _apply_state_style(self) -> None:
        text = STATE_TEXT[self._state]
        if self._state is DataState.STALE and self._age_s is not None:
            text = f"{text} (hace {self._age_s:.1f} s)"
        self._state_label.setText(text)
        object_name = {
            DataState.REAL: "StateOk",
            DataState.SIMULATED: "StateOffline",
            DataState.STALE: "StateAttention",
            DataState.UNAVAILABLE: "Meta",
        }[self._state]
        self._state_label.setObjectName(object_name)
        # Re-polish so the QSS rule for the new object name is applied (tokens, not literals).
        style = self._state_label.style()
        style.unpolish(self._state_label)
        style.polish(self._state_label)

    # ---------------------------------------------------------------- camera
    def set_grid_visible(self, visible: bool) -> None:
        """Muestra u oculta la cuadrícula del suelo. La preferencia se recuerda aunque no haya modelo."""
        self._grid_visible = bool(visible)
        self._apply_grid_visibility()

    def grid_visible(self) -> bool:
        return self._grid_visible

    def _apply_grid_visibility(self) -> None:
        """Aplica la preferencia al actor de la grilla si existe (sin modelo no hay actor todavía)."""
        if self._grid_actor is None:
            return
        try:
            self._grid_actor.SetVisibility(1 if self._grid_visible else 0)
        except AttributeError:  # pragma: no cover - versiones de pyvista sin SetVisibility
            pass
        self.plotter.render()

    def reset_view(self) -> None:
        """Reinicia **solo la visualización**: devuelve la cámara al encuadre inicial.

        No toca posiciones, ni el modelo, ni ningún comando: es una acción de presentación. Existe
        porque es fácil perder el robot de vista moviendo la cámara y no había forma de volver.

        Restaura tanto el encuadre completo (posición, punto focal, vector «arriba») como el centro
        óptico de ventana (``WindowCenter = (0, 0)``) para recuperar al robot aunque se hubiera
        desplazado completamente fuera de pantalla.
        """
        self.camera_style.stop()
        try:
            cam = getattr(self.plotter, "camera", None)
            if cam is not None and hasattr(cam, "SetWindowCenter"):
                cam.SetWindowCenter(0.0, 0.0)
        except Exception:  # noqa: BLE001
            pass
        if self._initial_camera is not None:
            try:
                self.plotter.camera_position = self._initial_camera
                self.plotter.reset_camera_clipping_range()
                self.plotter.render()
                return
            except Exception:  # noqa: BLE001 - si el encuadre guardado no aplica, se reencuadra
                pass
        self.reset_camera()

    def _camera_state(self) -> tuple | None:
        """Encuadre actual de la cámara (posición, punto focal, vector «arriba»), o ``None``."""
        try:
            return tuple(tuple(float(value) for value in axis) for axis in self.plotter.camera_position)
        except Exception:  # noqa: BLE001 - sin renderizador utilizable no hay encuadre que guardar
            return None

    def initial_camera(self) -> tuple | None:
        """Encuadre inicial guardado (lo usa la comprobación de «reiniciar vista»)."""
        return self._initial_camera

    def reset_camera(self) -> None:
        cam = getattr(self.plotter, "camera", None)
        if cam is not None and hasattr(cam, "SetWindowCenter"):
            cam.SetWindowCenter(0.0, 0.0)
        self.plotter.reset_camera()
        self.plotter.reset_camera_clipping_range()
        self.plotter.render()

    def _on_inertia_tick(self) -> None:
        self.camera_style.step()

    def set_pick_enabled(self, enabled: bool) -> None:
        """Enable picking only when an explicit tool is active (UX rule)."""
        self.camera_style.pick_enabled = bool(enabled)

    def pick_enabled(self) -> bool:
        return bool(self.camera_style.pick_enabled)

    def _on_pick(self, position) -> None:
        import vtk

        picker = vtk.vtkPropPicker()
        picker.Pick(position[0], position[1], 0, self.plotter.renderer)
        actor = picker.GetActor()
        if actor is None:
            return
        for link, actors in self._link_actors.items():
            if any(candidate is actor for candidate in actors):
                self.link_picked.emit(link)
                joint_name = self._backend.link_joint_map().get(link)
                if joint_name is not None:
                    self.joint_picked.emit(joint_name)
                return

    def shutdown(self) -> None:
        """Stop the animation timer and close the render window (clean teardown)."""
        self._inertia_timer.stop()
        try:
            self.plotter.close()
        except Exception:  # noqa: BLE001 - closing must never raise
            pass

