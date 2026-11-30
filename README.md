# aeb_ros — el AEB de `aeb_core` como nodo de ROS 2 (El Fantástico)

Nodo de ROS 2 (Humble, Ubuntu 22.04) que recibe los tópicos del vehículo (los mismos que están en los bags de `AEB_Data/`) y publica
la desaceleración del AEB en `/aeb/accel_cmd`. Usa **el mismo `aeb_core`** que la simulación de CARLA, con el perfil del
vehículo real: tope de **3 m/s²** y `btn_on` = 0.65 (contexto y calibración en [`../BTN_D_MAX_3.md`](../BTN_D_MAX_3.md)).

Incluye:
- **`aeb_node`**: el AEB. Arranca en modo sombra.
- **`aeb_monitor`**: tabla en vivo en la terminal y registro en CSV y log.
- **`aeb_sim`**: simulador del ensayo de estacionamiento que publica los mismos tópicos que el vehículo, con el freno
  por el modelo del pedal Nanotec + C5-E.
- Herramientas sin ROS para calibrar con los bags y simular ensayos (`tools/`).

```
 /radar_front/PointCloudObject ─┐
 /spdg/vehicle_speed  (km/h) ───┤
 /spdg/accel_long             ──┤      ┌────────────┐   /aeb/accel_cmd   (Float32, m/s², <0 frena; 0 en sombra)
 /spdg/yaw_rate       (deg/s) ──┼────► │  aeb_node  ├─► /aeb/accel_shadow (lo que mandaría)
 /spdg/throttle               ──┤      │ (aeb_core) │   /aeb/state, /aeb/fault
 /spdg/driver_braking         ──┤      └────────────┘   /aeb/debug (JSON) ──► aeb_monitor ──► ~/aeb_logs/*.csv, *.log
 /supervisor/limits (av_msgs) ──┘
```

## Instalación (una vez)

```bash
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-rosbag2-storage-mcap python3-numpy python3-matplotlib python3-pytest tmux
mkdir -p ~/aeb_ws/src && cd ~/aeb_ws/src
ln -s <repo>/ros2/aeb_ros aeb_ros
ln -s <repo>/AEB_Data/bdi_interfaces-main/av_msgs av_msgs      # opcional: para /supervisor/limits
cd ~/aeb_ws && colcon build                                      # SIN --symlink-install
source ~/aeb_ws/install/setup.bash
```

`setup.py` instala también `aeb_core` y el modelo del pedal (`Pedal_C5E_Posicion/pedal_model.py`, como `aeb_pedal`)
desde el repositorio. **Después de cambiar código hay que volver a correr `colcon build`.** Sin `av_msgs`, el nodo
funciona pero no escucha `/supervisor/limits`. El aviso de colcon
`package init file '../../Pedal_C5E_Posicion/__init__.py' not found` es inofensivo: `aeb_pedal` se instala igual.

El repo, `~/aeb_datos` y `AEB_Data/` tienen que ser del usuario, no de `root` (pasa si se copian desde Windows): si no,
las herramientas no pueden escribir en `results/` ni en `AEB_Data/` y git rechaza el repo
(`sudo chown -R $USER:$USER <repo> ~/aeb_datos`, desde una terminal normal porque pide contraseña).

## Uso: ver el intercambio de mensajes en terminales

Cada terminal empieza con `source /opt/ros/humble/setup.bash && source ~/aeb_ws/install/setup.bash`.

### Todo con un solo comando

```bash
ros2 launch aeb_ros aeb_demo.launch.py                 # una terminal: simulador + AEB + echo de /aeb/accel_cmd
bash ros2/aeb_ros/tools/demo_tmux.sh                   # tmux dividido: monitor arriba, simulador + AEB abajo
```

Ambos aceptan los argumentos del escenario (`v_kmh:=25.0 gap0:=8.0 a_lider:=6.0`, o
`escenario:=grabacion npz:=... prueba:=5`). Para salir de tmux: `tmux kill-session -t aeb`.

### A) Simulación en lazo cerrado (sin vehículo ni bags)

| Terminal | Comando |
|---|---|
| 1 — simulador + AEB | `ros2 launch aeb_ros aeb_sim.launch.py v_kmh:=20.0 gap0:=10.0 a_lider:=5.0` |
| 2 — monitor | `ros2 run aeb_ros aeb_monitor` |
| 3 — mensajes | `ros2 topic echo /aeb/accel_cmd` · `ros2 topic echo /aeb/state` · `ros2 topic hz /radar_front/PointCloudObject` |

Con una prueba real (el líder hace lo que hizo en el bag y el conductor no frena):
`ros2 launch aeb_ros aeb_sim.launch.py escenario:=grabacion npz:=$HOME/aeb_datos/2026-10-30_17-02-02.npz prueba:=2`
(el `.npz` sale de `tools/extraer_bag.py`, ver abajo).

### B) Reproducir un bag real (modo sombra)

| Terminal | Comando |
|---|---|
| 1 — AEB | `ros2 launch aeb_ros aeb.launch.py use_sim_time:=true` |
| 2 — monitor | `ros2 run aeb_ros aeb_monitor --ros-args -p use_sim_time:=true` |
| 3 — bag | ver abajo |

```bash
D=<repo>/AEB_Data/2026-10-30_17-02-02_sin-lidar_emergency-breaking-feature-20261030
ros2 bag reindex -s mcap $D          # una vez por grabación: crea $D/metadata.yaml (tarda < 1 s)
ros2 bag play $D --clock 100 --start-offset 148 \
  --topics /radar_front/PointCloudObject /spdg/vehicle_speed /spdg/accel_long /spdg/yaw_rate \
           /spdg/throttle /spdg/driver_braking /vehicle/slope
```

Los bags están partidos en varios `.mcap` sin `metadata.yaml`. En Humble, `ros2 bag play` no acepta varios `-i`:
`ros2 bag reindex` genera el `metadata.yaml` que une los archivos y luego se reproduce la carpeta. `--start-offset`
salta a una prueba; las de cada grabación están listadas en `results/aeb_ros/reporte/resumen.txt`. Con la grabación
17-02-02 desde 148 s, el nodo pasa `ALERTA -> FRENANDO` a ~11.6 m, en t ≈ 158.0 s del bag (el conductor frena en 158.8 s).

### C) En el vehículo

`ros2 launch aeb_ros aeb.launch.py` corre en modo sombra: se ve en `/aeb/accel_shadow` y en el monitor qué habría hecho.
Para que frene: `ros2 launch aeb_ros aeb.launch.py enable_output:=true limits_required:=true`. Con
`limits_required` no frena sin un `/supervisor/limits` vigente con `longitudinal_authority`. Que ese comando llegue a
los actuadores depende del arbitraje (ver [Integración](#integración-con-el-stack)).

### Lo que muestra y guarda el monitor

Arriba, una **tabla fija de tópicos** (entradas y salidas del AEB): mensajes por segundo, último valor y hace cuánto
llegó; en rojo si un tópico lleva más de 1 s sin llegar. Es como tener `ros2 topic echo` y `ros2 topic hz` de todos a
la vez sin que la pantalla se desplace (`-p topicos:=false` la quita). Abajo:
Estado (con color), velocidad, aceleración y giro del ego, objetivo (distancia, cierre, candidato y confirmación),
decisión (d_req, BTN, TTC), mando y tope. Con el simulador muestra además el gap real, la velocidad del líder y la
varilla del pedal. Cada ciclo se guarda en `~/aeb_logs/aeb_<fecha>.csv` y cada cambio de estado en
`~/aeb_logs/aeb_<fecha>.log`. El nodo también registra los cambios de estado y las fallas en `/rosout`.

## Herramientas sin ROS (`tools/`)

```bash
cd <repo>
# 1. Extraer de los MCAP lo que usa el AEB (~1 min por grabación; necesita ROS 2 para leer el bag)
source /opt/ros/humble/setup.bash && source ~/aeb_ws/install/setup.bash
python3 ros2/aeb_ros/tools/extraer_bag.py AEB_Data/2026-10-30_17-02-02_*/ -o ~/aeb_datos/2026-10-30_17-02-02.npz
# 2. Reporte: pruebas, activaciones falsas, contrafactual (¿qué pasa si el conductor no frena?) y gráficas
python3 ros2/aeb_ros/tools/reporte_replay.py ~/aeb_datos/*.npz -o results/aeb_ros/reporte
python3 ros2/aeb_ros/tools/reporte_replay.py ~/aeb_datos/*.npz --set aeb.btn_on=0.75   # probar otro umbral
# 3. Simulación en Python puro (guion, una prueba real, o barrido velocidad × frenada del líder)
python3 ros2/aeb_ros/tools/simular_ensayo.py guion --v-kmh 20 --gap 10 --a-lider 5
python3 ros2/aeb_ros/tools/simular_ensayo.py grabacion ~/aeb_datos/2026-10-30_17-02-02.npz --prueba 2
python3 ros2/aeb_ros/tools/simular_ensayo.py barrido --gap 10
```

Validar una corrida a partir del CSV del monitor (gráficas listas para presentar):

```bash
python3 ros2/aeb_ros/tools/validar_log.py                                  # último ~/aeb_logs/*.csv
python3 ros2/aeb_ros/tools/validar_log.py <csv> --python results/aeb_ros/sim/<misma_prueba>.csv   # ROS vs Python
```

Diagrama de la arquitectura: `diagramas/ros2_aeb_arquitectura.png` (`.svg`, fuente `.dot`).

Las grabaciones mezclan varias pruebas con los tiempos en que los vehículos se acomodan. `aeb_ros/analisis.py` las
separa: una prueba es una frenada del conductor de al menos 1.5 m/s² desde más de 8 km/h. Cualquier activación fuera
de ellas cuenta como falsa.

## Paquete de entrega (para el vehículo)

```bash
python3 ros2/aeb_ros/tools/empaquetar.py      # -> dist/nodo/ y dist/completo/, cada uno con su .tar.gz
```

- **`dist/nodo/`: lo que se le pasa a Bloom Drive.** Solo el nodo: `aeb_node`, `aeb_core`, el config y
  `aeb.launch.py` (modo sombra). Sin monitor, pruebas ni README.
- `dist/completo/`: además el monitor, `test/test_aeb_ros.py` y un README de uso.

Los dos son paquetes **autónomos** (`aeb_core` va adentro, no dependen de este repo) y se llaman `aeb_ros`: se copian
a `src/` de cualquier workspace y se compilan con `colcon build`. Los archivos propios de la entrega están en
`entrega/`. El código se copia del repo cada vez: `dist/` no se edita ni se versiona. `VERSION` registra el commit y
avisa si había cambios sin commit (el `.tar.gz` termina en `-sucio`): hacer commit antes de entregar.

## Pruebas

```bash
cd ros2/aeb_ros && python3 -m pytest test -q     # test_aeb_ros.py (AEB, 12) y test_simulacion.py (pedal, lazo cerrado, 5)
cd <repo> && python3 test_core.py                # núcleo (sin cambios de comportamiento en CARLA)
```

## Integración con el stack

`/aeb/accel_cmd` es un tópico nuevo, así que **nada del stack lo escucha todavía**. Propuesta para
`command_assembler` (repo HighLevelControl), que ya publica `/vehicle/cmd/control` en `MODE_ACCELERATION`:

```
target_accel = min(accel_cmd_del_ACC, /aeb/accel_cmd)       # el más negativo gana
# si /aeb/accel_cmd < 0: control_mode = MODE_ACCELERATION aunque el ACC esté en MODE_VELOCITY
# /aeb/accel_cmd viejo (> 0.3 s) = 0 (el AEB no frena), igual que tx_input_timeout_s de vehicle_interface
```

- `vehicle_interface` ya recorta con `/supervisor/limits` y manda `acc_stp`. El AEB respeta el mismo límite
  (`min_accel`) y su propio tope de 3 m/s².
- `hl_speed_loop` limita el jerk a −3 m/s³. Si el comando del AEB pasa por ahí, llegar a 3 m/s² toma 1 s más: mejor
  arbitrarlo después.
- `/aeb/accel_cmd` se publica siempre a 20 Hz (0 si no frena), así un AEB colgado se detecta por timeout.

## Qué cambió respecto del plan y por qué

1. **El objetivo sale de la lista de objetos del radar (`/radar_front/PointCloudObject`), no de las detecciones
   crudas.** En los bags, la elevación de cada detección del ARS548 es muy ruidosa: los puntos de un auto a 10 m van
   de z = −3.7 a +0.3 m. El filtro de altura descartaba al líder y dejaba pasar reflejos estáticos: 30 activaciones
   falsas en 28 min y la mayoría de las pruebas sin detectar. La lista de objetos viene ya agrupada y filtrada por el
   tracker del propio radar. Las detecciones siguen disponibles con `objects.source: detecciones`.
2. **Filtros calibrados contra los bags** (`aeb_ros/objects.py`):
   - corredor curvo según el giro;
   - descartar objetos bajos (z < 0.4 m: piso y topes);
   - descartar objetos que aparecen ya pegados a la defensa (< 4 m);
   - confirmación de 0.3 s: la distancia tiene que bajar lo que predice la velocidad de cierre.
3. **La retención en parada (`DETENIDO`) se libera al pisar el acelerador** (`/spdg/throttle` > 16) o si el ego
   vuelve a moverse. En el núcleo solo se liberaba con un override.
4. **Restricción por giro** en el núcleo (`yaw_rate_max_brake`, 15 °/s): girando, solo alerta. Es opcional y está
   apagada en CARLA.

## Notas de Humble

- **Cierre del simulador.** En Humble, `rclpy.try_shutdown()` dentro de un callback no hace volver a `rclpy.spin()` y el
  proceso queda colgado (el launch no se cerraba al terminar el ensayo). `sim_node.py` marca `self.salir` y su `main()`
  gira con `spin_once` hasta verlo.
- **`ros2 topic echo` muere con `xmlrpc.client.Fault ... !rclpy.ok()`.** Es el daemon de `ros2` que quedó en mal estado
  (por ejemplo, después de matar un launch). Se arregla con `ros2 daemon stop; ros2 daemon start`.
- Al cerrar `aeb_demo.launch.py` aparece `echo_accel_cmd ... process has died ... exit code 2`: es el echo
  interrumpido por el cierre, no un error.

