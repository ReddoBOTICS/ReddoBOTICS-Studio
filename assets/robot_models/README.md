# Modelos de robot de producción (`assets/robot_models/`)

Este directorio es el **único** lugar admitido para los modelos definitivos (URDF, mallas, metadatos).
`URDF_Files/` es material temporal de prueba y **no** puede usarse como ruta de producción ni copiarse
aquí sin pasar por el contrato de esta guía.

Estado actual: contiene **un modelo de prueba importado** (`hrv2_preliminary_test`) que sirve para
validar el pipeline y el gemelo digital sin depender de `URDF_Files/`. **No** es un modelo de
producción: sus límites y su geometría son los del export preliminar.

## 0. Cómo importar un modelo (implementado)

```powershell
# 1) Analizar sin escribir nada (informe completo, con avisos y errores)
python tools/import_robot_model.py --source ruta\al\modelo.urdf --name mi_modelo --dry-run

# 2) Importar (copia mallas, reescribe package:// y escribe manifest.json con SHA-256)
python tools/import_robot_model.py --source ruta\al\modelo.urdf --name mi_modelo

# 3) Reimportar tras cambiar el origen (reemplaza la carpeta)
python tools/import_robot_model.py --source ruta\al\modelo.urdf --name mi_modelo --overwrite

# 4) Validar un paquete ya importado
python tools/import_robot_model.py --validate-only assets\robot_models\mi_modelo
```

Garantías del importador (probadas en `tests/test_model_import.py`, 18 pruebas):

- el origen se abre **solo en lectura** y nunca se modifica;
- cada recurso (`package://`, `file://`, relativo o absoluto) se copia **dentro** del paquete y
  queda referenciado con una ruta **relativa**; no sobrevive ningún `package://`, `file://` ni
  ruta absoluta;
- se escribe `manifest.json` con metadatos, procedencia y SHA-256 de cada archivo;
- el paquete se valida **antes** de escribir el manifiesto; si algo falla, la carpeta incompleta
  se **elimina** (un paquete a medio importar nunca parece utilizable);
- reimportar contenido idéntico es un *no-op* ("UP TO DATE"); contenido distinto sin `--overwrite`
  se rechaza con un mensaje claro.


## 1. Estructura esperada de un modelo

```
assets/robot_models/
└── <model_id>/                     # p. ej. hrv2_prod_v1
    ├── manifest.json               # metadatos y resolución de recursos
    ├── model.urdf                  # o <model_id>.urdf
    ├── meshes/                     # STL/OBJ/DAE, en metros, nombres estables
    ├── textures/                   # opcional; solo si el formato las usa
    └── PROVENANCE.md               # origen, autor, fecha, CAD, versión, checksum
```

`manifest.json` (contrato **implementado**, esquema `reddobotics.model/1`):

| Campo | Tipo | Descripción |
| --- | --- | --- |
| `schema` | string | `"reddobotics.model/1"`. |
| `format_version` | string | `"1"` (versión del contrato del manifiesto). |
| `name` / `display_name` | string | Identificador y nombre legible. |
| `package_name` | string \| null | Paquete ROS de origen si el URDF usaba `package://` (solo procedencia). |
| `source_urdf`, `source_sha256` | string | Origen exacto y su hash (trazabilidad). |
| `imported_utc` | string | Fecha/hora UTC de la importación. |
| `urdf`, `urdf_sha256` | string | URDF portable dentro del paquete y su hash. |
| `units` | string | `"metres"`: el URDF está en metros; la GUI convierte a mm. |
| `dof`, `joints` | int / array | Grados de libertad y nombres de las articulaciones móviles. |
| `joint_limits` | object | Por articulación, `[min, max]` en **grados** (del URDF) o `null` si es continua. |
| `tool_frames` | array | Frames de herramienta detectados (`tool0`/`tcp*`); **vacío** si el URDF no los declara. |
| `has_tcp_frame` | bool | `false` significa "no hay TCP declarado": no se inventa uno. |
| `files` | array | `{path, sha256, bytes}` por recurso copiado. |
| `checksum_sha256` | object | Hash por ruta relativa (incluye `model.urdf`). |
| `rewritten_references` | array | `{original, portable}` de cada referencia reescrita. |
| `provenance` | object | `source_urdf`, `source_sha256`, `imported_utc`, `tool`. |
| `warnings` | array | Avisos reales de la importación (p. ej. "sin frame de herramienta"). |

`total_bytes` resume el tamaño del paquete. `joint_limits` viene **del URDF**: si el modelo trae una
contradicción conocida (p. ej. J3 con signo invertido respecto al contexto maestro, `C-01`), el
manifiesto la refleja y **no** la corrige en silencio.

## 2. Requisitos que debe cumplir el modelo

Checklist verificable al importar (ver `MODEL-03` en la matriz de requisitos):

- [ ] URDF bien formado y árbol conexo con un único link raíz.
- [ ] **Meshes en metros**, sin escalas implícitas, con nombres estables y sin rutas absolutas.
- [ ] Recursos resolubles **sin ROS**: `package://` resuelto por `manifest.json`, o rutas relativas.
      No se admite depender de `ROS_PACKAGE_PATH`.
- [ ] `base_link` fijado a la mesa/mundo mediante un joint `fixed` documentado.
- [ ] Frame(s) de herramienta definidos como joints `fixed` con offsets verificados físicamente.
- [ ] Límites angulares por eje coherentes con la configuración de producto y con la calibración real;
      **signos documentados** (no se deduce el signo de la geometría).
- [ ] Geometría de **colisión separada y simplificada** (convexa) de la visual.
- [ ] Masas e inercias validadas contra el robot físico, o declaradas explícitamente como aproximadas.
- [ ] Materiales con nombre no vacío; sin depender de texturas inexistentes.
- [ ] `PROVENANCE.md` completo y `checksum_sha256` calculado.
- [ ] Validado en Windows (y en los SO soportados) con el cargador de la aplicación.

## 3. Procedimiento de importación (implementado en §0)

1. Importar con `tools/import_robot_model.py` (ver §0). El importador copia, reescribe y genera el
   manifiesto; el `PROVENANCE.md` opcional se añade a mano si se conoce el CAD de origen.
2. Validar el paquete (`--validate-only`): URDF parseable, referencias relativas existentes, sin
   `package://`/`file://`/rutas absolutas, sin referencias a `URDF_Files/`, y hashes coincidentes.
3. Cargarlo con el núcleo (`reddobotics_core.create_backend`) y comprobar FK/IK antes de usarlo.
4. Si la validación falla, **no** se corrige el modelo a mano sin registrar el motivo: se documenta
   en el manifiesto/`PROVENANCE.md` y, si es una decisión de producto, en `docs/specs/decisions.md`.
5. Los modelos no se renombran ni se mueven una vez referenciados por la configuración del usuario.

## 4. Reglas específicas sobre `URDF_Files/`

- No copiar `URDF_Files/` completo como modelo de producción: contiene andamiaje ROS (`package.xml`,
  `CMakeLists.txt`, `launch/`), un CSV dependiente de configuración regional y un `display.launch` roto.
- Si se parte de ese material para generar el modelo de producción, se hace una **copia** en este
  directorio, se corrigen las contradicciones conocidas (`C-01` J3, `C-02` J6) y se documenta el cambio
  en `PROVENANCE.md`.
- El URDF preliminar nunca se edita in situ (ver `.clinerules/01-project-principles.md` §2).

## 5. Estado de los modelos

| `model_id` | Estado | Notas |
| --- | --- | --- |
| `hrv2_preliminary_test` | **Modelo de PRUEBA importado** | 6 DOF, 7 mallas (3,35 MB), sin frame de herramienta. Origen: export preliminar SolidWorks→URDF, SHA-256 `81f13372…083C`, licencia declarada BSD en el `package.xml` de origen. Sirve para validar el pipeline y el gemelo; **no** es un modelo de producción. Sus límites son los del URDF: J3 aparece como `[-120, +180]`. La contradicción `C-01`/`D-02` está **resuelta** (2026-10-23, `D-47`): el rango real de producto es `-180..+120` y la inversión se aplica en la **tabla de conversión** (`joint_sign[3] = -1`); el manifiesto conserva los límites del URDF **a propósito**, porque describe el artefacto importado y no la configuración de producto. |
| — | Sin modelos de producción | Requieren el checklist de §2 completo (TCP real, colisiones simplificadas, masas verificadas y límites ratificados). |

Comprobación rápida del modelo de prueba:

```powershell
python tools/import_robot_model.py --validate-only assets\robot_models\hrv2_preliminary_test
# -> WARN: no tool frame declared (esperado: el export preliminar no tiene TCP)
```
