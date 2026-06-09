# Robot Diferencial con micro-ROS, ESP32 y ROS2 Jazzy

## Autor

Nombre: Raul Giraldo Escalier
        GONZALES BARRERO, ALAN
        VASQUEZ LUPA, CLARISA EDEN
        CAMPOS HUANCA, IVAN RICARDO


Correo: raul.giraldo@ucb.edu.bo

---

# Descripción

Proyecto de robot móvil diferencial controlado mediante ROS2 Jazzy y micro-ROS.

El sistema permite:

- Comunicación entre ROS2 y ESP32 mediante micro-ROS.
- Recepción de comandos de velocidad mediante `/cmd_vel`.
- Control de dos motores DC con driver puente H.
- Lectura de encoders incrementales.
- Cálculo de RPM de cada rueda.
- Implementación de control PID para regulación de velocidad.
- Cálculo de odometría diferencial.
- Publicación de odometría en ROS2 mediante `/odom`.
- Visualización en RViz.

---

# Hardware utilizado

## Controlador

- ESP32-WROOM

## Motores

- 2 motores DC con encoder CH-N20-3
- Relación de reducción aproximada: 1:30

## Encoders

- Encoder cuadratura integrado
- 140 ticks por revolución (valor experimental utilizado)

## Geometría del robot

- Diámetro rueda: 45 mm
- Radio rueda: 22.5 mm
- Distancia entre centros de ruedas: 176 mm

---

# Asignación de pines

## Motor izquierdo

| Señal | Pin ESP32 |
|---------|---------|
| PWM1 | GPIO 32 |
| IN1 | GPIO 22 |
| IN2 | GPIO 23 |

## Motor derecho

| Señal | Pin ESP32 |
|---------|---------|
| PWM2 | GPIO 26 |
| IN3 | GPIO 33 |
| IN4 | GPIO 25 |

## Encoder izquierdo

| Señal | Pin ESP32 |
|---------|---------|
| A | GPIO 21 |
| B | GPIO 19 |

## Encoder derecho

| Señal | Pin ESP32 |
|---------|---------|
| A | GPIO 17 |
| B | GPIO 18 |

## LED

| Señal | Pin ESP32 |
|---------|---------|
| LED | GPIO 2 |

---

# Software utilizado

## PC

- Ubuntu 24.04
- ROS2 Jazzy
- RViz2
- micro_ros_agent

## ESP32

- Arduino IDE 2.x
- Librería micro_ros_arduino

---
## Parámetros físicos

Diámetro de rueda:

45 mm

Distancia entre centros de ruedas:

176 mm

Resolución encoder utilizada:

140 ticks por revolución

---

## Valores finales del PID

Kp = 0.08

Ki = 0.02

Kd = 0.001

Estos valores fueron ajustados experimentalmente para obtener una respuesta estable del robot.

---

# Compilación y carga del firmware

Abrir Arduino IDE.

Seleccionar:

```text
ESP32-WROOM-DA Module
```

Puerto:

```text
/dev/ttyUSB0
```
Abrir el archivo:

firmware/robot_pid_esp32.ino

Compilar utilizando:

* ESP32 Boards 2.0.17
* Arduino IDE 2.3.9

Subir a la ESP32.

---


Compilar y cargar el firmware.

---

# Ejecución del agente micro-ROS

Abrir terminal:

```bash
cd ~/robot_pid_exam/ros2/micro_ros_ws

source install/setup.bash

ros2 run micro_ros_agent micro_ros_agent serial \
--dev /dev/ttyUSB0 -b 115200
```

---

# Verificación de conexión

Verificar nodos:

```bash
ros2 node list
```

Resultado esperado:

```text
/micro_ros_arduino_node
```

Verificar tópicos:

```bash
ros2 topic list
```

Resultado esperado:

```text
/odom
/cmd_vel
/parameter_events
/rosout
```

---

# Control del robot

## Avanzar

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.2}, angular: {z: 0.0}}"
```

## Retroceder

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: -0.2}, angular: {z: 0.0}}"
```

## Giro izquierda

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0}, angular: {z: 1.0}}"
```

## Giro derecha

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0}, angular: {z: -1.0}}"
```

## Detener robot

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0}, angular: {z: 0.0}}"
```

---

# Visualización de odometría

Verificar publicación:

```bash
ros2 topic echo /odom
```

Abrir RViz:

```bash
rviz2
```

Agregar:

- TF
- RobotModel
- Odometry

Configurar:

```text
Fixed Frame = odom
```

Topic:

```text
/odom
```

---
## Funcionamiento

1. ROS2 publica velocidades en `/cmd_vel`.
2. micro-ROS recibe el mensaje en la ESP32.
3. Se calculan velocidades objetivo para cada rueda.
4. Los encoders miden la velocidad real.
5. El controlador PID calcula el PWM necesario.
6. El TB6612FNG acciona los motores.
7. El robot ejecuta el movimiento solicitado.

---


# Resultados obtenidos

- Comunicación micro-ROS funcional.
- Recepción de comandos `/cmd_vel`.
- Control diferencial de motores.
- Lectura de encoders.
- Cálculo de RPM.
- Control PID implementado.
- Publicación de odometría.
- Visualización en RViz.

---

# Estructura del repositorio

```text
firmware/
│
├── robot_pid.ino

ros2/
│
├── micro_ros_ws/
│
README.md
```

## Video

Se adjunta un video mostrando:

* Conexión micro-ROS.
* Recepción de comandos.
* Movimiento hacia adelante.
* Respuesta del controlador PID.
- Publicación de odometría.
- Visualización en RViz.
