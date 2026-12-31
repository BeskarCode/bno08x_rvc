# bno08x_rvc

[![build](https://github.com/BeskarCode/bno08x_rvc/actions/workflows/build.yaml/badge.svg)](https://github.com/BeskarCode/bno08x_rvc/actions/workflows/build.yaml)

*In English: [README.md](README.md)*

Un driver pequeño de ROS 2, en C++, para la IMU **BNO080 / BNO085 / BNO086** en modo **UART-RVC**. El propio chip
combina los sensores y manda la orientación ya calculada 100 veces por segundo por un solo cable; este nodo la lee y
publica `sensor_msgs/Imu`. Sin I2C y sin configurar el sensor.

Nos hizo falta para nuestro R2-D2: sale del nodo de la IMU que [ROS2D2](https://github.com/BeskarCode/ROS2D2) lleva
dentro del droide, sin las partes que solo tienen sentido en R2. Lo compartimos por si a alguien le sirve. Somos nuevos
en ROS, así que se agradecen consejos y correcciones.

**Contenido**

- [¿Es el que necesitas?](#es-el-que-necesitas)
- [Sensores compatibles](#sensores-compatibles)
- [Conexiones](#conexiones)
- [Compilar y arrancar](#compilar-y-arrancar)
- [El nodo](#el-nodo)
- [Ejemplos](#ejemplos)
- [Si no llega nada](#si-no-llega-nada)
- [Qué se ha probado](#qué-se-ha-probado)
- [Ayuda y colaboración](#ayuda-y-colaboración)
- [Licencia](#licencia)

## ¿Es el que necesitas?

- **En modo RVC el chip manda** orientación (yaw, pitch, roll) y aceleración, y nada más: es un límite del modo, no de
  este driver, y al chip no se le puede pedir más.
- **Lo que este driver calcula con eso**: la velocidad de giro, la aceleración sin gravedad y el rumbo 0 donde se lo
  pidas.
- **Lo que no puede dar**: lecturas reales del giroscopio o del magnetómetro, ni el norte. El yaw empieza en 0 al
  encender el chip y deriva poco a poco; para corregirlo hace falta otra fuente, como la odometría o un lidar.
- Si necesitas eso, o más frecuencia, mira [`bno08x_driver`](https://github.com/bnbhat/bno08x_ros2_driver), que habla el
  protocolo completo del chip (no admite RVC).
- También hay un nodo en Python para este mismo modo, para Humble:
  [`bno085-ros2-uart-rvc`](https://github.com/alcad1us/bno085-ros2-uart-rvc).

## Sensores compatibles

| Sensor | Estado |
|---|---|
| BNO085 | Probada, en la placa de Adafruit (4754) |
| BNO080, BNO086 | Deberían funcionar, porque tienen el mismo modo RVC; sin probar |

ROS 2 Jazzy y Lyrical, en Linux.

## Conexiones

Un solo cable de datos: el sensor solo habla, no se le manda nada.

```
 BNO085 (Adafruit 4754)            Ordenador
 ----------------------            ------------------------------
 VIN ----------------------------- 3,3 V
 GND ----------------------------- GND
 SDA (su TX en este modo) -------- RX de la UART o del adaptador USB
 P0  (PS0) ----------------------- 3,3 V
```

El modo se lee al arrancar el chip: después de conectar P0, apágalo y enciéndelo. Tu usuario tiene que estar en el
grupo `dialout`.

## Compilar y arrancar

```
cd ~/ros2_ws/src && git clone https://github.com/BeskarCode/bno08x_rvc.git
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -y
colcon build --packages-select bno08x_rvc && source install/setup.bash
ros2 launch bno08x_rvc bno08x_rvc.launch.py port:=/dev/ttyUSB0
```

## El nodo

### Topic que publica

Publica `imu/data` (`sensor_msgs/Imu`): orientación, y aceleración en m/s² con la gravedad incluida.

Este es el mensaje de la trama de ejemplo de la hoja de datos del chip (yaw 0,01°, pitch -1,10°, roll 20,85°), sin la hora:

```yaml
header:
  frame_id: imu_link
orientation:
  x: -0.0095
  y: 0.1809
  z: -0.0017
  w: 0.9834
orientation_covariance: [0.0001, 0, 0, 0, 0.0001, 0, 0, 0, 0.0001]
angular_velocity: {x: 0.0, y: 0.0, z: 0.0}
angular_velocity_covariance: [-1, 0, 0, 0, 0, 0, 0, 0, 0]
linear_acceleration:
  x: -3.638
  y: -0.196
  z: 9.581
linear_acceleration_covariance: [0.0025, 0, 0, 0, 0.0025, 0, 0, 0, 0.0025]
```

La orientación sale en los ejes del sensor. En modo RVC, lo que el chip llama pitch es el giro alrededor de su eje x, y
roll el de alrededor de y; el nodo lo tiene en cuenta y así cuadra con la aceleración. Antes de fiarte, gira la placa con la mano y
comprueba que cada ángulo crece hacia donde espera tu robot; cómo está montada va en tu URDF o en un transform estático.

### Servicio

`ros2 service call /imu/zero_heading std_srvs/srv/Trigger` pone a 0 el rumbo actual, hasta que se reinicie el nodo.

### Parámetros

| Parámetro | Por defecto | Qué es |
|---|---|---|
| `port` | `/dev/ttyUSB0` | El puerto serie (115200 baudios, fijos en el chip) |
| `frame_id` | `imu_link` | El frame del mensaje |
| `publish_hz` | `100.0` | Mensajes por segundo: el chip manda 100 y esto deja uno de cada tantos |
| `estimate_angular_velocity` | `false` | `false`: sin velocidad angular, su covarianza empieza por -1. `true`: calculada con dos orientaciones seguidas; **no** es una lectura del giroscopio |
| `remove_gravity` | `false` | `true`: aceleración sin gravedad, restada con la orientación |
| `orientation_stddev`, `angular_velocity_stddev`, `linear_acceleration_stddev` | `0.01`, `0.02`, `0.05` | Para las covarianzas: valores aproximados, mide los tuyos |
| `reconnect_sec` | `5.0` | Cada cuánto lo vuelve a intentar si el puerto no se abre o se pierde |

## Ejemplos

```
# el sensor en una UART de la Raspberry Pi
ros2 launch bno08x_rvc bno08x_rvc.launch.py port:=/dev/ttyAMA3

# 50 mensajes por segundo, con la velocidad de giro calculada y sin gravedad
ros2 run bno08x_rvc bno08x_rvc_node --ros-args -p port:=/dev/ttyUSB0 \
  -p publish_hz:=50.0 -p estimate_angular_velocity:=true -p remove_gravity:=true

# tus ajustes en un fichero (el puerto, siempre como argumento: gana al fichero)
cp $(ros2 pkg prefix --share bno08x_rvc)/config/bno08x_rvc.yaml my_imu.yaml
ros2 launch bno08x_rvc bno08x_rvc.launch.py params_file:=my_imu.yaml port:=/dev/ttyUSB0

# dónde está el sensor en el robot: aquí, 30 cm por encima de base_link
ros2 run tf2_ros static_transform_publisher --z 0.30 --frame-id base_link --child-frame-id imu_link

# ¿está llegando? unos 100 por segundo
ros2 topic hz /imu/data
```

## Si no llega nada

- `cannot open ...`: el nombre del puerto, o tu usuario no está en el grupo `dialout` (vuelve a entrar después de añadirlo).
- `no frames for ...`: P0 tiene que estar a 3,3 V **cuando arranca el chip**, y el SDA del sensor en el RX del puerto, no en el TX.
- `frames with a wrong checksum`: un cable flojo, u otra cosa usando el mismo puerto (una consola de Linux, por ejemplo).

## Qué se ha probado

- **Con una BNO085 real**, en una Raspberry Pi 4 con **Lyrical** (Ubuntu 26.04), el 31-12-2026: 100 mensajes por segundo,
  rumbo a 0 al pedirlo, y entre 0,02 y 0,04 m/s² de resto en reposo con `remove_gravity`. La placa estaba quieta y boca abajo.
- Las pruebas unitarias y una del nodo entero con un puerto serie simulado pasan ahí y en **Jazzy** (Raspberry Pi 5):
  `colcon test --packages-select bno08x_rvc`.
- El nodo de ROS2D2 del que sale, con el mismo lector de tramas y casi el mismo lector del puerto serie, funciona en nuestro
  R2-D2 con Lyrical y también ha funcionado con **Jazzy** (Raspberry Pi 5). Gasta un 2 % de un núcleo de una Pi 4, frente al
  10 % de nuestra versión en Python. En Jazzy, este paquete suelto todavía no se ha
  probado con el sensor real.

## Ayuda y colaboración

Dudas, fallos e ideas: [abre una incidencia](https://github.com/BeskarCode/bno08x_rvc/issues). Los pull requests son bienvenidos;
las pruebas se pasan solas en Jazzy y Lyrical. Si lo pruebas con una BNO080 o una BNO086, cuéntanos qué tal. Qué cambia en
cada versión: [CHANGELOG.rst](CHANGELOG.rst).

## Licencia

Licencia MIT. Tal cual, sin garantía.
