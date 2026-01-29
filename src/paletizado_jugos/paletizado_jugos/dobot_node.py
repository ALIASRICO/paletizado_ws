#!/usr/bin/env python3
"""
Nodo ROS 2 para controlar el robot Dobot CR20V.
Enfocado exclusivamente en movimiento del brazo.
Sin lógica de herramientas ni ventosas.

CORREGIDO: Orden de inicialización del socket.
"""

import rclpy
from rclpy.node import Node
import socket
import time

# Interfaces de servicio personalizadas
from paletizado_interfaces.srv import MoveLinear, GetPose

# Interfaces estándar
from std_srvs.srv import Trigger
from geometry_msgs.msg import Pose


class DobotNode(Node):
    """
    Nodo ROS 2 que encapsula la comunicación TCP/IP con el Dobot CR20V.
    Solo ofrece servicios de habilitación y movimiento.
    """

    def __init__(self):
        super().__init__('dobot_node')
        
        # ============================================
        # PARÁMETROS DEL NODO
        # ============================================
        self.declare_parameter('robot_ip', '192.168.5.1')
        self.declare_parameter('robot_port', 29999)
        self.declare_parameter('timeout', 5.0)
        
        self.robot_ip = self.get_parameter('robot_ip').value
        self.robot_port = self.get_parameter('robot_port').value
        self.timeout = self.get_parameter('timeout').value
        
        self.get_logger().info('=' * 50)
        self.get_logger().info('DOBOT NODE - Iniciando...')
        self.get_logger().info(f'IP: {self.robot_ip} | Puerto: {self.robot_port}')
        self.get_logger().info('=' * 50)

        # ============================================
        # SOCKET TCP PERSISTENTE
        # ============================================
        self.socket = None
        self.connected = False
        self.robot_enabled = False
        
        # Conectar socket PRIMERO
        self._connect_socket()
        
        # Habilitar robot AUTOMÁTICAMENTE después de conectar
        if self.connected:
            self._enable_robot_auto()

        # ============================================
        # SERVICIOS ROS 2
        # ============================================
        
        # Servicio: Habilitar Robot
        self.srv_enable = self.create_service(
            Trigger,
            'dobot/enable',
            self.callback_enable_robot
        )
        self.get_logger().info('🔌 Servicio creado: /dobot/enable')
        
        # Servicio: Movimiento Lineal
        self.srv_move_linear = self.create_service(
            MoveLinear,
            'dobot/move_linear',
            self.callback_move_linear
        )
        self.get_logger().info('📍 Servicio creado: /dobot/move_linear')
        
        # Servicio: Obtener Pose
        self.srv_get_pose = self.create_service(
            GetPose,
            'dobot/get_pose',
            self.callback_get_pose
        )
        self.get_logger().info('📐 Servicio creado: /dobot/get_pose')

        # ============================================
        # PUBLISHER DE POSE
        # ============================================
        self.pose_publisher = self.create_publisher(
            Pose,
            'dobot/pose',
            10
        )
        self.get_logger().info('📡 Publisher creado: /dobot/pose')
        
        # Timer para publicar pose cada 1 segundo
        self.timer_pose = self.create_timer(1.0, self.timer_publish_pose)

        # ============================================
        # NODO LISTO
        # ============================================
        self.get_logger().info('=' * 50)
        if self.robot_enabled:
            self.get_logger().info('✅ DOBOT NODE - Robot habilitado y listo para mover')
        else:
            self.get_logger().info('⚠️ DOBOT NODE - Robot NO habilitado (verificar conexión)')
        self.get_logger().info('=' * 50)

    # ============================================
    # CONEXIÓN TCP
    # ============================================

    def _connect_socket(self):
        """
        Establece conexión TCP persistente con el robot.
        Solo conecta el socket, no habilita el robot.
        """
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.socket.settimeout(self.timeout)
            
            self.get_logger().info(f'Conectando socket a {self.robot_ip}:{self.robot_port}...')
            self.socket.connect((self.robot_ip, self.robot_port))
            
            # Limpiar buffer inicial
            time.sleep(0.5)
            self._clear_buffer()
            
            self.connected = True
            self.get_logger().info('✅ Socket TCP conectado')
            
        except socket.timeout:
            self.get_logger().error('❌ Timeout de conexión')
            self.connected = False
        except ConnectionRefusedError:
            self.get_logger().error('❌ Conexión rechazada. ¿Robot encendido?')
            self.connected = False
        except Exception as e:
            self.get_logger().error(f'❌ Error de conexión: {str(e)}')
            self.connected = False

    def _enable_robot_auto(self):
        """
        Habilita el robot automáticamente al iniciar.
        Secuencia: RequestControl -> PowerOn (10s) -> ClearError -> EnableRobot
        """
        self.get_logger().info('=' * 50)
        self.get_logger().info('🔌 HABILITANDO ROBOT AUTOMÁTICAMENTE...')
        self.get_logger().info('=' * 50)
        
        try:
            # PASO 1: RequestControl
            self.get_logger().info('Paso 1/4: RequestControl...')
            result = self._send_command('RequestControl()')
            self.get_logger().info(f'   Respuesta: {result}')
            time.sleep(0.5)
            
            # PASO 2: PowerOn (esperar 10 segundos)
            self.get_logger().info('Paso 2/4: PowerOn...')
            result = self._send_command('PowerOn()')
            self.get_logger().info(f'   Respuesta: {result}')
            self.get_logger().info('   Esperando 10 segundos para encendido...')
            for i in range(10, 0, -1):
                self.get_logger().info(f'   {i} segundos restantes...')
                time.sleep(1)
            
            # PASO 3: ClearError
            self.get_logger().info('Paso 3/4: ClearError...')
            result = self._send_command('ClearError()')
            self.get_logger().info(f'   Respuesta: {result}')
            time.sleep(0.5)
            
            # PASO 4: EnableRobot
            self.get_logger().info('Paso 4/4: EnableRobot...')
            result = self._send_command('EnableRobot()')
            self.get_logger().info(f'   Respuesta: {result}')
            
            if self._check_response(result):
                self.robot_enabled = True
                self.get_logger().info('=' * 50)
                self.get_logger().info('✅ ROBOT HABILITADO Y LISTO')
                self.get_logger().info('=' * 50)
            else:
                self.robot_enabled = False
                self.get_logger().error(f'❌ Error habilitando robot: {result}')
                
        except Exception as e:
            self.get_logger().error(f'❌ Excepción habilitando robot: {str(e)}')
            self.robot_enabled = False

    def _send_command(self, cmd_str):
        """
        Envía comando TCP y recibe respuesta.
        
        Args:
            cmd_str: Comando ASCII (se añade ; si no lo tiene)
            
        Returns:
            str: Respuesta del robot o None si hay error
        """
        if not self.socket:
            self.get_logger().error('Socket no disponible')
            return None
        
        try:
            if not cmd_str.endswith(';'):
                cmd_str += ';'
            
            self.get_logger().debug(f'TX: {cmd_str}')
            self.socket.sendall(cmd_str.encode('ascii'))
            
            response = self.socket.recv(1024).decode('ascii').strip()
            self.get_logger().debug(f'RX: {response}')
            
            return response
            
        except socket.timeout:
            self.get_logger().warn(f'Timeout en comando: {cmd_str}')
            return None
        except Exception as e:
            self.get_logger().error(f'Error en comando: {str(e)}')
            return None

    def _clear_buffer(self):
        """
        Limpia el buffer de recepción del socket.
        """
        try:
            self.socket.setblocking(False)
            while True:
                try:
                    self.socket.recv(1024)
                except BlockingIOError:
                    break
            self.socket.setblocking(True)
            self.socket.settimeout(self.timeout)
        except Exception:
            pass

    def _check_response(self, response):
        """
        Verifica si la respuesta indica éxito (ErrorID = 0).
        
        Args:
            response: Respuesta del robot
            
        Returns:
            bool: True si ErrorID es 0
        """
        if response is None:
            return False
        return response.startswith('0,')

    # ============================================
    # CALLBACK: HABILITAR ROBOT
    # ============================================

    def callback_enable_robot(self, request, response):
        """
        Servicio: Habilitar robot.
        Secuencia: RequestControl -> PowerOn (10s) -> ClearError -> EnableRobot
        """
        self.get_logger().info('=' * 40)
        self.get_logger().info('🔌 HABILITANDO ROBOT...')
        self.get_logger().info('=' * 40)
        
        if not self.connected:
            response.success = False
            response.message = 'Socket no conectado'
            self.get_logger().error('❌ Socket no conectado')
            return response
        
        try:
            # ========================================
            # PASO 1: RequestControl
            # ========================================
            self.get_logger().info('Paso 1/4: RequestControl...')
            result = self._send_command('RequestControl();')
            self.get_logger().info(f'   Respuesta: {result}')
            
            if not self._check_response(result):
                self.get_logger().warn(f'   Advertencia en RequestControl: {result}')
            
            time.sleep(0.5)
            
            # ========================================
            # PASO 2: PowerOn (esperar 10 segundos)
            # ========================================
            self.get_logger().info('Paso 2/4: PowerOn...')
            result = self._send_command('PowerOn();')
            self.get_logger().info(f'   Respuesta: {result}')
            
            if not self._check_response(result):
                self.get_logger().warn(f'   Advertencia en PowerOn: {result}')
            
            self.get_logger().info('   Esperando 10 segundos para encendido...')
            for i in range(10, 0, -1):
                self.get_logger().info(f'   {i} segundos restantes...')
                time.sleep(1)
            
            # ========================================
            # PASO 3: ClearError
            # ========================================
            self.get_logger().info('Paso 3/4: ClearError...')
            result = self._send_command('ClearError();')
            self.get_logger().info(f'   Respuesta: {result}')
            
            if not self._check_response(result):
                self.get_logger().warn(f'   Advertencia en ClearError: {result}')
            
            time.sleep(0.5)
            
            # ========================================
            # PASO 4: EnableRobot
            # ========================================
            self.get_logger().info('Paso 4/4: EnableRobot...')
            result = self._send_command('EnableRobot();')
            self.get_logger().info(f'   Respuesta: {result}')
            
            if self._check_response(result):
                self.robot_enabled = True
                response.success = True
                response.message = 'Robot habilitado correctamente'
                self.get_logger().info('=' * 40)
                self.get_logger().info('✅ ROBOT HABILITADO Y LISTO')
                self.get_logger().info('=' * 40)
            else:
                self.robot_enabled = False
                response.success = False
                response.message = f'Error en EnableRobot: {result}'
                self.get_logger().error(f'❌ Error habilitando robot: {result}')
            
        except Exception as e:
            response.success = False
            response.message = f'Excepción: {str(e)}'
            self.get_logger().error(f'❌ Excepción: {str(e)}')
        
        return response

    # ============================================
    # CALLBACK: MOVIMIENTO LINEAL
    # ============================================

    def callback_move_linear(self, request, response):
        """
        Servicio: Movimiento lineal cartesiano.
        Usa comando MovL con orientación fija (180, 0, r).
        """
        self.get_logger().info(
            f'📍 MoveLinear solicitado: '
            f'X={request.x:.2f} Y={request.y:.2f} Z={request.z:.2f} R={request.r:.2f}'
        )
        
        # Verificar conexión
        if not self.connected:
            response.success = False
            response.message = 'Socket no conectado'
            self.get_logger().error('❌ Socket no conectado')
            return response
        
        # Verificar que el robot está habilitado
        if not self.robot_enabled:
            response.success = False
            response.message = 'Robot no habilitado. Llama primero a /dobot/enable'
            self.get_logger().error('❌ Robot no habilitado')
            return response
        
        # Formato: MovL(pose={x,y,z,rx,ry,rz},v=velocidad,a=aceleracion);
        # rx=180, ry=0 (herramienta mirando hacia abajo)
        cmd = f'MovL(pose={{{request.x},{request.y},{request.z},180,0,{request.r}}},v=10,a=10);'
        
        self.get_logger().info(f'   Comando: {cmd}')
        result = self._send_command(cmd)
        self.get_logger().info(f'   Respuesta: {result}')
        
        if self._check_response(result):
            response.success = True
            response.message = 'Movimiento iniciado correctamente'
            self.get_logger().info('✅ MovL aceptado')
        else:
            response.success = False
            response.message = f'Error: {result}'
            self.get_logger().error(f'❌ MovL rechazado: {result}')
        
        return response

    # ============================================
    # CALLBACK: OBTENER POSE
    # ============================================

    def callback_get_pose(self, request, response):
        """
        Servicio: Obtener pose actual del robot.
        """
        self.get_logger().debug('📐 GetPose solicitado')
        
        if not self.connected:
            response.success = False
            response.message = 'Socket no conectado'
            response.x = 0.0
            response.y = 0.0
            response.z = 0.0
            response.r = 0.0
            return response
        
        result = self._send_command('GetPose();')
        
        if result is None:
            response.success = False
            response.message = 'Sin respuesta del robot'
            response.x = 0.0
            response.y = 0.0
            response.z = 0.0
            response.r = 0.0
            return response
        
        try:
            # Parsear respuesta: 0,{x,y,z,rx,ry,rz},...
            start = result.find('{')
            end = result.find('}')
            
            if start == -1 or end == -1:
                response.success = False
                response.message = f'Formato inválido: {result}'
                response.x = 0.0
                response.y = 0.0
                response.z = 0.0
                response.r = 0.0
                return response
            
            pose_str = result[start + 1:end]
            values = pose_str.split(',')
            
            if len(values) >= 6:
                response.x = float(values[0])
                response.y = float(values[1])
                response.z = float(values[2])
                response.r = float(values[5])  # rz es la rotación de muñeca
                response.success = True
                response.message = 'Pose obtenida correctamente'
                
                self.get_logger().debug(
                    f'   Pose: X={response.x:.2f} Y={response.y:.2f} '
                    f'Z={response.z:.2f} R={response.r:.2f}'
                )
            else:
                response.success = False
                response.message = 'Datos insuficientes en respuesta'
                response.x = 0.0
                response.y = 0.0
                response.z = 0.0
                response.r = 0.0
                
        except ValueError as e:
            response.success = False
            response.message = f'Error parseando valores: {str(e)}'
            response.x = 0.0
            response.y = 0.0
            response.z = 0.0
            response.r = 0.0
        except Exception as e:
            response.success = False
            response.message = f'Error: {str(e)}'
            response.x = 0.0
            response.y = 0.0
            response.z = 0.0
            response.r = 0.0
        
        return response

    # ============================================
    # TIMER: PUBLICAR POSE
    # ============================================

    def timer_publish_pose(self):
        """
        Timer: Publica la pose actual cada 1 segundo.
        """
        if not self.connected:
            return
        
        result = self._send_command('GetPose();')
        
        if result is None:
            return
        
        try:
            start = result.find('{')
            end = result.find('}')
            
            if start == -1 or end == -1:
                return
            
            pose_str = result[start + 1:end]
            values = pose_str.split(',')
            
            if len(values) >= 6:
                # Crear mensaje Pose
                pose_msg = Pose()
                
                # Posición en metros (convertir de mm)
                pose_msg.position.x = float(values[0]) / 1000.0
                pose_msg.position.y = float(values[1]) / 1000.0
                pose_msg.position.z = float(values[2]) / 1000.0
                
                # Orientación simplificada
                pose_msg.orientation.x = 0.0
                pose_msg.orientation.y = 0.0
                pose_msg.orientation.z = float(values[5]) / 180.0
                pose_msg.orientation.w = 1.0
                
                # Publicar
                self.pose_publisher.publish(pose_msg)
                
        except Exception:
            pass

    # ============================================
    # LIMPIEZA
    # ============================================

    def destroy_node(self):
        """
        Limpieza al cerrar el nodo.
        """
        self.get_logger().info('🛑 Cerrando Dobot Node...')
        
        if self.socket and self.connected:
            try:
                # Deshabilitar robot
                self.get_logger().info('Deshabilitando robot...')
                self._send_command('DisableRobot();')
                time.sleep(0.5)
                
                # Cerrar socket
                self.socket.close()
                self.get_logger().info('✅ Conexión cerrada')
            except Exception as e:
                self.get_logger().error(f'Error cerrando: {str(e)}')
        
        super().destroy_node()


def main(args=None):
    """
    Función principal del nodo.
    """
    rclpy.init(args=args)
    
    node = None
    try:
        node = DobotNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Error fatal: {str(e)}')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
