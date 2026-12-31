# bno08x_rvc

*In English: [README.md](README.md)*

Un driver pequeño de ROS 2, en C++, para la IMU **BNO080 / BNO085 / BNO086** en modo **UART-RVC**. El propio chip
combina los sensores y manda la orientación ya calculada 100 veces por segundo por un solo cable; este nodo la lee y
publica `sensor_msgs/Imu`. Sin I2C y sin configurar el sensor.

Nos hizo falta para nuestro R2-D2: sale del nodo de la IMU que [ROS2D2](https://github.com/BeskarCode/ROS2D2) lleva
dentro del droide, sin las partes que solo tienen sentido en R2. Lo compartimos por si a alguien le sirve. Somos nuevos
en ROS, así que se agradecen consejos y correcciones.

## ¿Es el que necesitas?

- **El modo RVC da** orientación (yaw, pitch, roll) y aceleración. **No da** el giroscopio, el magnetómetro ni un rumbo
  calibrado: el yaw empieza en 0 al encender el chip y deriva poco a poco.
- Si necesitas eso, o más frecuencia, mira [`bno08x_driver`](https://github.com/bnbhat/bno08x_ros2_driver), que habla el
  protocolo completo del chip (no admite RVC).
- También hay un nodo en Python para este mismo modo, para Humble:
  [`bno085-ros2-uart-rvc`](https://github.com/alcad1us/bno085-ros2-uart-rvc).

## Conexiones

| Sensor (Adafruit 4754) | Ordenador |
|---|---|
| VIN | 3,3 V |
| GND | GND |
| SDA (su TX en este modo) | RX de una UART, o de un adaptador USB-serie de 3,3 V |
| P0 (PS0) | 3,3 V: elige UART-RVC (P1 se queda en GND) |

El modo se lee al arrancar el chip: después de conectar P0, apágalo y enciéndelo. Tu usuario tiene que estar en el
grupo `dialout`.

## Compilar y arrancar

```
cd ~/ros2_ws/src && git clone https://github.com/BeskarCode/bno08x_rvc.git
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -y
colcon build --packages-select bno08x_rvc && source install/setup.bash
ros2 launch bno08x_rvc bno08x_rvc.launch.py port:=/dev/ttyUSB0
```

## Topic y parámetros

Publica `imu/data` (`sensor_msgs/Imu`): orientación, y aceleración en m/s² con la gravedad incluida.

| Parámetro | Por defecto | Qué es |
|---|---|---|
| `port` | `/dev/ttyUSB0` | El puerto serie (115200 baudios, fijos en el chip) |
| `frame_id` | `imu_link` | El frame del mensaje |
| `publish_hz` | `100.0` | Mensajes por segundo: el chip manda 100 y esto deja uno de cada tantos |
| `estimate_angular_velocity` | `false` | `false`: sin velocidad angular, su covarianza empieza por -1. `true`: calculada con dos orientaciones seguidas; **no** es una lectura del giroscopio |
| `orientation_stddev`, `angular_velocity_stddev`, `linear_acceleration_stddev` | `0.01`, `0.02`, `0.05` | Para las covarianzas: valores aproximados, mide los tuyos |
| `reconnect_sec` | `5.0` | Cada cuánto lo vuelve a intentar si el puerto no se abre o se pierde |

La orientación sale en los ejes del sensor, tal como la manda el chip. Antes de fiarte, gira la placa con la mano y
comprueba que cada ángulo crece hacia donde espera tu robot; cómo está montada va en tu URDF o en un transform estático.

## Qué se ha probado

- Las pruebas unitarias (tramas, checksums, cálculos) y una del nodo entero con un puerto serie simulado pasan en
  **Lyrical** (Raspberry Pi 4, Ubuntu 26.04): `colcon test --packages-select bno08x_rvc`.
- Con una BNO085 real, lo que funciona a diario es el nodo de ROS2D2 del que sale este, con el mismo lector de tramas y
  casi el mismo lector del puerto serie. **Este paquete en sí todavía no se ha usado con el sensor**, ni en otras versiones de ROS.
- Aquel nodo gasta un 2 % de un núcleo de una Pi 4, frente al 10 % de nuestra versión en Python.

Licencia MIT. Tal cual, sin garantía.
