#!/usr/bin/env python3
"""
Nodo de Alineación Perpendicular del Robot
Presiona P para corregir la rotación R y que la punta mire al suelo.
Solo ajusta rotación, no mueve X, Y, Z.
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

import numpy as np
import time
import threading
import sys
import termios
import tty

from paletizado_interfaces.msg import TagArray
from paletizado_interfaces.srv import MoveLinear, GetPose
from std_srvs.srv import Trigger


class AlignmentNode(Node):

    def __init__(self):
        super().__init__('alignment_node')

        self.get_logger().info('=' * 50)
        self.get_logger().info('   ALINEACIÓN PERPENDICULAR')
        self.get_logger().info('   Presiona P para enderezar el robot')
        self.get_logger().info('=' * 50)

        # ============================================
        # CONFIGURACIÓN
        # ============================================
        self.TAG_ROBOT = 99
        self.TOLERANCE_DEGREES = 1.0  # Tolerancia en grados

        # ============================================
        # ESTADO
        # ============================================
        self.current_tag_rotation = None
        self.tags_lock = threading.Lock()
        self.robot_enabled = False
        self.running = True

        # ============================================
        # CALLBACK GROUP
        # ============================================
        self.callback_group = ReentrantCallbackGroup()

        # ============================================
        # SUSCRIPTOR
        # ============================================
        self.tags_subscriber = self.create_subscription(
            TagArray,
            '/vision/tags_detected',
            self.tags_callback,
            10,
            callback_group=self.callback_group
        )

        # ============================================
        # CLIENTES DE SERVICIOS
        # ============================================
        self.client_enable = self.create_client(
            Trigger, '/dobot/enable', callback_group=self.callback_group)
        self.client_move = self.create_client(
            MoveLinear, '/dobot/move_linear', callback_group=self.callback_group)
        self.client_pose = self.create_client(
            GetPose, '/dobot/get_pose', callback_group=self.callback_group)

        # Esperar servicios
        self.get_logger().info('⏳ Esperando servicios...')
        self.client_move.wait_for_service(timeout_sec=10.0)
        self.client_pose.wait_for_service(timeout_sec=10.0)
        self.get_logger().info('✅ Servicios conectados')

        # ============================================
        # HABILITAR ROBOT AL INICIO
        # ============================================
        self.startup_thread = threading.Thread(target=self.startup_sequence)
        self.startup_thread.daemon = True
        self.startup_thread.start()

        # ============================================
        # THREAD DE TECLADO
        # ============================================
        self.keyboard_thread = threading.Thread(target=self.keyboard_listener)
        self.keyboard_thread.daemon = True
        self.keyboard_thread.start()

        # ============================================
        # TIMER PARA MOSTRAR ROTACIÓN (2 Hz)
        # ============================================
        self.display_timer = self.create_timer(0.5, self.display_callback)

    # ============================================
    # INICIO AUTOMÁTICO
    # ============================================

    def startup_sequence(self):
        time.sleep(2.0)
        print('\n🔌 Habilitando robot (10 segundos)...')
        
        if self.enable_robot():
            self.robot_enabled = True
            print('\n✅ ROBOT LISTO')
            print('\n' + '=' * 50)
            print('CONTROLES:')
            print('  P = Enderezar robot (perpendicular)')
            print('  Q = Salir')
            print('=' * 50 + '\n')
        else:
            print('❌ Error habilitando robot')

    # ============================================
    # CALLBACK DE TAGS
    # ============================================

    def tags_callback(self, msg):
        with self.tags_lock:
            self.current_tag_rotation = None
            for detection in msg.detections:
                if detection.id == self.TAG_ROBOT:
                    # Calcular rotación desde las coordenadas del centro
                    # El nodo de visión debería publicar esto
                    # Por ahora guardamos los datos raw
                    self.current_tag_data = {
                        'u': detection.center_u,
                        'v': detection.center_v,
                        'z': detection.z
                    }
                    break

    # ============================================
    # MOSTRAR ESTADO
    # ============================================

    def display_callback(self):
        if not self.robot_enabled:
            return

        pose = self.get_robot_pose()
        if pose:
            print(f'📍 Robot R = {pose[3]:.1f}°', end='')
            
            with self.tags_lock:
                if hasattr(self, 'current_tag_data') and self.current_tag_data:
                    print(f' | Tag 99 visible ✓')
                else:
                    print(f' | Tag 99 NO visible ✗')

    # ============================================
    # TECLADO
    # ============================================

    def keyboard_listener(self):
        time.sleep(3.0)
        
        while self.running:
            try:
                key = self.get_key()
                
                if key.lower() == 'p':
                    self.align_perpendicular()
                
                elif key.lower() == 'q':
                    print('\n👋 Saliendo...')
                    self.running = False
                    rclpy.shutdown()
                    break

            except Exception:
                pass

    def get_key(self):
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            key = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return key

    # ============================================
    # ALINEAR PERPENDICULAR
    # ============================================

    def align_perpendicular(self):
        """
        Corrige SOLO la rotación R para que el tag quede derecho.
        No mueve X, Y, Z.
        """
        print('\n' + '=' * 50)
        print('🎯 ALINEANDO PERPENDICULAR...')
        print('=' * 50)

        if not self.robot_enabled:
            print('❌ Robot no habilitado')
            return

        # Obtener pose actual
        pose = self.get_robot_pose()
        if pose is None:
            print('❌ No se puede leer pose del robot')
            return

        current_x, current_y, current_z, current_r = pose
        print(f'\n📍 Pose actual:')
        print(f'   X={current_x:.1f} Y={current_y:.1f} Z={current_z:.1f} R={current_r:.1f}°')

        # La corrección es simple: poner R = 0
        # Esto hace que la muñeca quede en posición neutral (perpendicular)
        target_r = 0.0

        print(f'\n🔄 Corrigiendo rotación: {current_r:.1f}° → {target_r:.1f}°')

        # Mover solo cambiando R, mantener X, Y, Z
        success = self.move_robot(current_x, current_y, current_z, target_r)

        if success:
            time.sleep(2.0)  # Esperar a que llegue
            
            # Verificar pose final
            final_pose = self.get_robot_pose()
            if final_pose:
                print(f'\n✅ ROBOT PERPENDICULAR')
                print(f'   Rotación final: R={final_pose[3]:.1f}°')
        else:
            print('❌ Error en movimiento')

        print('=' * 50 + '\n')

    # ============================================
    # SERVICIOS
    # ============================================

    def get_robot_pose(self):
        try:
            request = GetPose.Request()
            future = self.client_pose.call_async(request)
            
            start = time.time()
            while not future.done() and time.time() - start < 2.0:
                time.sleep(0.02)
            
            if future.done() and future.result().success:
                r = future.result()
                return (r.x, r.y, r.z, r.r)
        except Exception as e:
            self.get_logger().error(f'Error: {e}')
        return None

    def move_robot(self, x, y, z, r):
        try:
            request = MoveLinear.Request()
            request.x = float(x)
            request.y = float(y)
            request.z = float(z)
            request.r = float(r)
            
            future = self.client_move.call_async(request)
            
            start = time.time()
            while not future.done() and time.time() - start < 5.0:
                time.sleep(0.02)
            
            return future.done() and future.result().success
        except Exception as e:
            self.get_logger().error(f'Error: {e}')
            return False

    def enable_robot(self):
        try:
            if not self.client_enable.wait_for_service(timeout_sec=5.0):
                return False
            
            future = self.client_enable.call_async(Trigger.Request())
            
            start = time.time()
            while not future.done() and time.time() - start < 30.0:
                time.sleep(0.1)
            
            return future.done() and future.result().success
        except Exception:
            return False

    def destroy_node(self):
        self.running = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AlignmentNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
