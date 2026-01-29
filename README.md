# Proyecto de Paletizado con Robot y Visión Artificial

Este proyecto implementa un sistema de control para un robot Dobot, utilizando una cámara de profundidad Intel RealSense y detección de AprilTags para realizar tareas de localización y manipulación de objetos en un entorno de paletizado.

El sistema está desarrollado sobre ROS 2 y se compone de varios nodos que se encargan de la visión, el control del robot y la calibración.

## Características Principales

- **Detección de Objetos:** Utiliza una cámara RealSense y la librería `pupil_apriltags` para detectar y localizar AprilTags en el espacio 3D.
- **Control de Robot:** Se comunica con un robot Dobot a través de TCP/IP, ofreciendo servicios para mover el brazo y obtener su posición.
- **Calibración Cámara-Robot:** Incluye un nodo interactivo para calibrar el sistema, generando una transformación afín que traduce las coordenadas de la cámara al sistema de coordenadas del robot.
- **Arquitectura Modular:** Separación clara entre la lógica de visión, el control del robot y las interfaces de comunicación.

---

## Estructura del Proyecto

El espacio de trabajo (`paletizado_ws`) está organizado de la siguiente manera:

- `src/paletizado_interfaces/`: Paquete que define las interfaces de comunicación personalizadas del proyecto.
  - `msg/TagDetection.msg`: Información de un tag individual (ID, posición 3D, centro 2D).
  - `msg/TagArray.msg`: Un arreglo de todos los tags detectados en un frame.
  - `srv/GetPose.srv`: Servicio para solicitar la pose actual del robot.
  - `srv/MoveLinear.srv`: Servicio para comandar un movimiento lineal del robot.
- `src/paletizado_jugos/`: Paquete que contiene toda la lógica y los nodos ejecutables.
  - `vision_node.py`: Nodo que procesa la imagen de la cámara, detecta tags y los publica.
  - `dobot_node.py`: Nodo que actúa como puente de comunicación con el robot Dobot.
  - `calibration_node.py`: Script interactivo para realizar la calibración cámara-robot.
  - `alignment_node.py`: Nodo de ejemplo que utiliza la calibración para mover el robot hacia un tag.
- `calibration_config.json`: Archivo de configuración generado por el nodo de calibración. **Es fundamental para el funcionamiento del sistema.**

---

## Instalación

### Prerrequisitos

- Ubuntu 22.04 con ROS 2 Humble.
- Python 3.10+.
- Cámara Intel RealSense (serie D400 recomendada) y su SDK (`pyrealsense2`).

### Pasos

1.  **Clonar el repositorio:**
    ```bash
    git clone <URL_DEL_REPOSITORIO> paletizado_ws/src
    cd paletizado_ws
    ```

2.  **Instalar dependencias de Python:**
    Es fundamental instalar las librerías para la cámara RealSense y la detección de AprilTags.
    ```bash
    pip install numpy opencv-python pyrealsense2 pupil-apriltags
    ```

3.  **Instalar dependencias de ROS:**
    `rosdep` instalará las dependencias de paquetes de ROS (como `sensor_msgs`).
    ```bash
    rosdep install --from-paths src -y -i
    ```

4.  **Construir el espacio de trabajo:**
    ```bash
    colcon build --symlink-install
    ```

5.  **Configurar el entorno:**
    Cada vez que abras una nueva terminal, recuerda cargar la configuración del espacio de trabajo.
    ```bash
    source install/setup.bash
    ```

---

## 1. Calibración del Sistema

Antes de poder usar el sistema, es **obligatorio** realizar una calibración para que el robot sepa dónde están los objetos que ve la cámara.

### Paso 1: Iniciar los Nodos Base

Abre **tres terminales separadas**. En cada una, ejecuta `source install/setup.bash`.

- **Terminal 1 (Visión):** Inicia el nodo de la cámara. Deberías ver una ventana de OpenCV con la imagen de la cámara.
  ```bash
  ros2 run paletizado_jugos vision_camara
  ```

- **Terminal 2 (Robot):** Inicia el nodo del robot. Verifica que la IP del robot sea la correcta (por defecto `192.168.5.1`). El nodo intentará conectarse y habilitar el robot automáticamente.
  ```bash
  ros2 run paletizado_jugos dobot_control
  ```

### Paso 2: Ejecutar el Nodo de Calibración

- **Terminal 3 (Calibración):** Ejecuta el script interactivo.
  ```bash
  ros2 run paletizado_jugos calibracion
  ```
  El script te guiará a través de los siguientes pasos:
  1.  Verificará que todos los servicios y tópicos estén activos.
  2.  Te pedirá que muevas manualmente el TCP (la punta) del robot al centro de varios AprilTags (IDs 10, 11, 12, 13).
  3.  Cuando el robot esté en posición, presiona la tecla `Espacio` para registrar el par de coordenadas (cámara y robot).
  4.  Una vez registrados al menos 3 puntos, te pedirá que muevas el robot a una altura de trabajo segura (eje Z).
  5.  Finalmente, calculará la transformación y guardará el resultado en `calibration_config.json` en la raíz del proyecto.

> ⚠️ **Importante:** Si el proceso de calibración se interrumpe, se guardará un archivo `calibration_progress.json` para que puedas continuar después sin perder el trabajo.

---

## 2. Uso

Una vez que el archivo `calibration_config.json` ha sido creado, puedes ejecutar la lógica de la aplicación.

### Requisitos

- El archivo `calibration_config.json` debe existir.
- Los nodos `vision_camara` y `dobot_control` deben estar en ejecución.

### Ejecución

1.  **Inicia los nodos base** como se describe en el Paso 1 de la calibración (Terminal 1 y Terminal 2).
2.  **Inicia el nodo de alineación** (o tu propia aplicación) en una tercera terminal.
    ```bash
    ros2 run paletizado_jugos alinear
    ```
    El nodo `alinear` buscará un tag específico, usará la matriz de calibración para convertir su posición al sistema de coordenadas del robot y comandará un movimiento hacia él.

---

## Nodos y API del Sistema

### Nodos Ejecutables

| Nodo | Descripción |
| :--- | :--- |
| `vision_camara` | Activa la cámara, detecta AprilTags y publica sus posiciones. |
| `dobot_control` | Se conecta al robot Dobot y expone sus funciones a través de servicios ROS. |
| `calibracion` | Script interactivo para calibrar la relación espacial entre la cámara y el robot. |
| `alinear` | Nodo de ejemplo que mueve el robot a un tag detectado usando la calibración. |

### Tópicos Publicados

| Tópico | Tipo | Publicado por | Descripción |
| :--- | :--- | :--- | :--- |
| `/vision/tags_detected` | `TagArray` | `vision_camara` | Lista de todos los AprilTags detectados y su información. |
| `/vision/camera_info` | `CameraInfo` | `vision_camara` | Intrínsecos de la cámara, necesarios para la calibración. |
| `/dobot/pose` | `Pose` | `dobot_control` | Publica la pose actual del robot periódicamente. |

### Servicios Ofrecidos

| Servicio | Tipo | Ofrecido por | Descripción |
| :--- | :--- | :--- | :--- |
| `/dobot/enable` | `Trigger` | `dobot_control` | Habilita el robot. Se llama automáticamente al inicio. |
| `/dobot/get_pose` | `GetPose` | `dobot_control` | Devuelve la pose cartesiana actual del robot (X, Y, Z, R). |
| `/dobot/move_linear` | `MoveLinear` | `dobot_control` | Comanda un movimiento lineal a una pose cartesiana (X, Y, Z, R). |

