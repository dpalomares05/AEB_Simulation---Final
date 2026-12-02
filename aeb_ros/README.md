# aeb_ros: AEB de El Fantástico (modo sombra)

Paquete de ROS 2 Humble con un nodo de **frenado autónomo de emergencia (AEB)** para El Fantástico. El nodo usa los
objetos que ya detecta y sigue el stack (`/tracking/fastpoly_smart/tracks`, LiDAR + radar) y la velocidad del
vehículo, decide si hay que frenar para no chocar con lo que tiene adelante y publica la desaceleración que mandaría.

**Arranca en modo sombra: no frena.** Calcula y publica lo que haría, pero el mando real (`/aeb/accel_cmd`) vale
siempre 0. El objetivo de esta etapa es verlo funcionar en el carro y grabar sus decisiones junto con los datos.

## Lo que garantiza

- **No cambia nada del stack.** Solo lee tópicos que el vehículo ya publica y solo publica tópicos nuevos bajo
  `/aeb/`, que ningún nodo escucha.
- **No frena.** Hasta que se acuerde la integración, no hay que usar `enable_output:=true`.
- **Es ligero:** Python a 20 Hz.
- **Es autónomo:** trae su propia lógica (`aeb_core`) y no depende de otro repositorio.

## Instalación

En la PC de percepción (donde corre el stack), dentro del workspace:

```bash
cd <workspace>/src
git clone https://github.com/dpalomares05/AEB_Simulation---Final.git aeb_ros
cd <workspace>
colcon build --packages-select aeb_ros
source install/setup.bash
```

Dependencias: `autoware_perception_msgs` (de `bdi_interfaces`, ya está en el workspace del vehículo) y las estándar
de Humble (`rclpy`, `std_msgs`, `sensor_msgs`, `geometry_msgs`, `numpy`). Si `av_msgs` está en el mismo workspace, el
nodo también lee `/supervisor/limits`; en modo sombra no hace falta.

**Los tracks solo se publican con la percepción encendida** (botón "Percepción" de la HMI). Sin ellos el nodo reporta
`lider` en `/aeb/fault` y no actúa.

## Uso

```bash
ros2 launch aeb_ros aeb.launch.py
```

Para verlo en vivo:

```bash
ros2 topic echo /aeb/state           # INACTIVO / ALERTA / FRENANDO / DETENIDO
ros2 topic echo /aeb/accel_shadow    # desaceleración que mandaría (m/s², negativa al frenar)
```

Tiene que haber **un solo `aeb_node`** corriendo (`ros2 node list`).

## Lo que pedimos

1. Arrancar el nodo durante las pruebas con `ros2 launch aeb_ros aeb.launch.py`, sin otros argumentos.
2. **Agregar estos tópicos al grabador** (las entradas ya se graban):
   ```
   /aeb/accel_shadow  /aeb/accel_cmd  /aeb/state  /aeb/fault  /aeb/debug
   ```
3. Avisar si algún tópico de entrada tiene otro nombre en el vehículo. Se cambia en `config/aeb_fantastico.yaml`
   (`topics.*`), sin tocar el código.

## Freno por CAN (aeb_can)

`aeb_can` manda la desaceleración del AEB a la Speedgoat por `/to_can_bus` (`can_msgs/Frame`), con la trama
**0xD2** (11 bits, 4 bytes, Intel, **50 Hz**):

| Bytes | Señal | Tipo | Escala |
|---|---|---|---|
| 0–1 | `AEB_DecelReq` | int16 | 0.001 m/s² por bit, **negativa al frenar** (0 sin frenar) |
| 2 (bit 0) | `AEB_BrakeReq` | 1 bit | 1 = el AEB pide frenar |
| 3 | `AEB_Counter` | uint8 | +1 por trama, vuelve a 0 después de 255 |

Ejemplo: −2.5 m/s² con el contador en 7 → `3C F6 01 07`.

```bash
ros2 launch aeb_ros aeb.launch.py can:=true enable_output:=true     # el AEB frena (manejo manual)
ros2 launch aeb_ros aeb.launch.py can:=true                         # trama al bus, pero siempre en 0 (sombra)
```

- `BrakeReq = 1` solo en `FRENANDO` o `DETENIDO`, con `enable_output:=true`. Si no, `BrakeReq = 0` y `DecelReq = 0`.
- **El conductor frenando** NO cancela el pedido por defecto: en el vehículo `/spdg/driver_braking` se activa con el
  propio frenado del AEB. La Speedgoat le da prioridad al pedal del conductor. Con `cancelar_con_freno:=true`, sí lo
  cancela de inmediato y no vuelve a pedir hasta
  que el AEB sale de `FRENANDO`/`DETENIDO`.
- Si `aeb_node` deja de publicar más de 0.2 s, la trama sigue saliendo con `BrakeReq = 0` y `DecelReq = 0`.
- Sin `can:=true` no se escribe nada en el bus.
- Con `can:=true`, `aeb_node` y `aeb_can` corren en **un solo proceso** (`aeb_node_can`): ocupa un solo participante DDS.

## Entradas

| Tópico | Tipo | Unidad |
|---|---|---|
| `/tracking/fastpoly_smart/tracks` | `autoware_perception_msgs/TrackedObjects` | objetos del stack en `base_footprint` |
| `/spdg/vehicle_speed` | `std_msgs/Float64` | km/h |
| `/spdg/accel_long` | `std_msgs/Float64` | m/s² |
| `/spdg/yaw_rate` | `std_msgs/Float64` | deg/s, positivo a la izquierda |
| `/spdg/throttle` | `std_msgs/Float64` | crudo (14.9 en reposo) |
| `/spdg/driver_braking` | `std_msgs/Float64` | 0/1 |
| `/supervisor/limits` | `av_msgs/CommandLimits` | opcional |

## Salidas (20 Hz, siempre publicadas)

| Tópico | Tipo | Contenido |
|---|---|---|
| `/aeb/accel_shadow` | `std_msgs/Float32` | **lo que mandaría el AEB**: m/s², negativo al frenar, 0 sin frenar |
| `/aeb/accel_cmd` | `std_msgs/Float32` | mando real: **siempre 0 en modo sombra** |
| `/aeb/state` | `std_msgs/String` | `INACTIVO`, `ALERTA`, `FRENANDO`, `DETENIDO` |
| `/aeb/fault` | `std_msgs/String` | entrada que dejó de llegar (`ego`, `lider`); vacío si todo llega |
| `/aeb/debug` | `std_msgs/String` (JSON) | distancia, velocidades, desaceleración requerida, TTC, tope |

## Cómo decide

1. Toma como objetivo el track más cercano cuya caja entra en el carril propio (±1.25 m, curvado según el giro); la
   distancia se mide de la esquina más cercana de la caja a la defensa delantera. Un objeto quieto (autos
   estacionados) solo cuenta si además está en el carril recto. El objetivo se acepta cuando el mismo track (mismo
   ID) aparece en 2 mensajes seguidos, y su distancia se proyecta al instante actual (los tracks llegan ~0.15 s
   después de su `header.stamp`).
2. Calcula la desaceleración necesaria para detenerse a 2.5 m del vehículo de adelante, considerando 0.5 s de
   retardo del freno.
3. Si esa desaceleración llega a ~2 m/s² (65 % del tope), pasa a `FRENANDO` y pide `min(necesaria, 3 m/s²)`.
   Antes de eso, `ALERTA`.
4. Al detenerse queda en `DETENIDO` y mantiene el freno hasta que el conductor acelera o el vehículo se mueve.

- No frena por debajo de 10 km/h, ni girando a más de 15 °/s (solo alerta).
- Tope de 3 m/s², o menos si `/supervisor/limits` lo pide.

Los parámetros están calibrados con las grabaciones del 2026-10-30 y viven en `config/aeb_fantastico.yaml`.

## Estructura

```
aeb_ros/        adaptador a ROS: nodo, conversión de unidades, selección del objetivo, aeb_can (trama CAN)
aeb_core/       lógica del AEB, sin ROS
config/         parámetros y nombres de tópicos
launch/         aeb.launch.py
```
