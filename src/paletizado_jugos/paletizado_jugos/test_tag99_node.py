#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
TEST TAG 99 - Mover robot a cualquier tag dentro del área calibrada
Con validación de error visual

Uso:
    Terminal 1: ros2 run paletizado_jugos vision_camara
    Terminal 2: ros2 run paletizado_jugos dobot_control
    Terminal 3: ros2 run paletizado_jugos test_tag99
"""

import os
import sys
import json
import time
import threading
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from paletizado_interfaces.msg import TagArray
from paletizado_interfaces.srv import MoveLinear, GetPose


# ============================================================
# COLORES
# ============================================================
class Color:
    RESET = "\033[0m"
    BOLD = "\033[1m"
    RED = "\033[91m"
    GREEN = "\033[92m"
    YELLOW = "\033[93m"
    BLUE = "\033[94m"
    MAGENTA = "\033[95m"
    CYAN = "\033[96m"


def cprint(msg, color=Color.RESET, bold=False):
    prefix = Color.BOLD if bold else ""
    print(f"{prefix}{color}{msg}{Color.RESET}")


# ============================================================
# NODO TEST TAG 99
# ============================================================
class TestTag99Node(Node):
    def __init__(self):
        super().__init__('test_tag99_node')
        self.cb = ReentrantCallbackGroup()
        
        # Configuración
        self.TARGET_TAG = 99
        self.config_path = os.path.expanduser('~/paletizado_ws/calibration_config.json')
        
        # Cargar calibración
        if not self.load_calibration():
            return
        
        # Tags
        self.tags = {}
        self.tags_lock = threading.Lock()
        self.sub_tags = self.create_subscription(
            TagArray, '/vision/tags_detected',
            self.tags_cb, 10, callback_group=self.cb
        )
        
        # Servicios
        self.cli_move = self.create_client(MoveLinear, '/dobot/move_linear', callback_group=self.cb)
        self.cli_pose = self.create_client(GetPose, '/dobot/get_pose', callback_group=self.cb)
        
        # Estado
        self.last_prediction = None  # (cam_xy, rob_xy_pred)
        self.test_results = []  # Lista de resultados de pruebas
        
        # Verificar conexiones
        if not self.verify_connections():
            return
        
        # Iniciar
        self.running = True
        self.main_thread = threading.Thread(target=self.run_test, daemon=True)
        self.main_thread.start()

    def load_calibration(self):
        """Cargar calibración"""
        if not os.path.exists(self.config_path):
            cprint(f"❌ No existe: {self.config_path}", Color.RED)
            return False
        
        try:
            with open(self.config_path, 'r') as f:
                self.cfg = json.load(f)
            
            self.A = self.cfg['affine_belt_2x3']
            self.z_trabajo = self.cfg.get('z_trabajo_mm', 200.0)
            
            cprint("\n" + "="*60, Color.CYAN)
            cprint("TEST TAG 99 - Mover robot a tag arbitrario", Color.CYAN, bold=True)
            cprint("="*60, Color.CYAN)
            cprint(f"   Z trabajo: {self.z_trabajo:.2f} mm", Color.CYAN)
            cprint(f"   Tag objetivo: {self.TARGET_TAG}", Color.CYAN)
            
            return True
        except Exception as e:
            cprint(f"❌ Error cargando calibración: {e}", Color.RED)
            return False

    def verify_connections(self):
        """Verificar servicios"""
        cprint("\n⏳ Verificando conexiones...", Color.YELLOW)
        
        if not self.cli_move.wait_for_service(timeout_sec=5.0):
            cprint("❌ /dobot/move_linear no disponible", Color.RED)
            return False
        
        if not self.cli_pose.wait_for_service(timeout_sec=5.0):
            cprint("❌ /dobot/get_pose no disponible", Color.RED)
            return False
        
        # Verificar vision
        cprint("⏳ Verificando cámara...", Color.YELLOW)
        t0 = time.time()
        while time.time() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            with self.tags_lock:
                if len(self.tags) > 0:
                    break
        
        with self.tags_lock:
            if len(self.tags) == 0:
                cprint("⚠️ No se detectan tags. Verifica la cámara.", Color.YELLOW)
            else:
                cprint(f"✅ Tags visibles: {list(self.tags.keys())}", Color.GREEN)
        
        cprint("✅ Servicios conectados", Color.GREEN)
        return True

    def tags_cb(self, msg: TagArray):
        """Callback de tags"""
        with self.tags_lock:
            self.tags.clear()
            for det in msg.detections:
                if det.z > 0.05:
                    self.tags[int(det.id)] = {
                        'x': float(det.x) * 1000,  # a mm
                        'y': float(det.y) * 1000,
                        'z': float(det.z) * 1000,
                    }

    def get_tag(self, tag_id):
        """Obtener tag"""
        with self.tags_lock:
            return dict(self.tags.get(tag_id, {})) if tag_id in self.tags else None

    def transform_cam_to_rob(self, x_mm, y_mm):
        """Transformar CamXY a RobXY"""
        xr = self.A[0][0] * x_mm + self.A[0][1] * y_mm + self.A[0][2]
        yr = self.A[1][0] * x_mm + self.A[1][1] * y_mm + self.A[1][2]
        return xr, yr

    def get_robot_pose(self):
        """Obtener pose actual del robot"""
        try:
            req = GetPose.Request()
            future = self.cli_pose.call_async(req)
            
            t0 = time.time()
            while not future.done():
                if time.time() - t0 > 5.0:
                    return None
                rclpy.spin_once(self, timeout_sec=0.05)
            
            result = future.result()
            if result and result.success:
                return (result.x, result.y, result.z, result.r)
        except Exception as e:
            cprint(f"❌ Error get_pose: {e}", Color.RED)
        return None

    def move_robot(self, x, y, z, r=0.0):
        """Mover robot"""
        try:
            req = MoveLinear.Request()
            req.x, req.y, req.z, req.r = float(x), float(y), float(z), float(r)
            
            future = self.cli_move.call_async(req)
            
            t0 = time.time()
            while not future.done():
                if time.time() - t0 > 30.0:
                    return False
                rclpy.spin_once(self, timeout_sec=0.1)
            
            return future.result().success if future.result() else False
        except Exception as e:
            cprint(f"❌ Error: {e}", Color.RED)
            return False

    def capture_tag_position(self, tag_id, num_samples=30):
        """Capturar posición del tag"""
        cprint(f"\n📷 Capturando posición del Tag {tag_id}...", Color.CYAN)
        
        samples = []
        t0 = time.time()
        
        while len(samples) < num_samples and time.time() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            
            tag = self.get_tag(tag_id)
            if tag:
                samples.append([tag['x'], tag['y']])
                print(f"\r   Muestras: {len(samples)}/{num_samples}", end="", flush=True)
        
        print()
        
        if len(samples) < 10:
            cprint(f"❌ Solo {len(samples)} muestras. Tag no visible.", Color.RED)
            return None
        
        arr = np.array(samples)
        median_xy = np.median(arr, axis=0)
        std_xy = np.std(arr, axis=0)
        
        cprint(f"✅ Tag {tag_id} detectado:", Color.GREEN)
        cprint(f"   CamXY: ({median_xy[0]:+.1f}, {median_xy[1]:+.1f}) mm", Color.GREEN)
        cprint(f"   Desv.std: ({std_xy[0]:.2f}, {std_xy[1]:.2f}) mm", Color.BLUE)
        
        return median_xy

    def measure_error(self):
        """Medir error después de mover el robot"""
        if self.last_prediction is None:
            cprint("❌ No hay movimiento pendiente. Primero mueve el robot.", Color.RED)
            return None
        
        cam_xy, rob_xy_pred = self.last_prediction
        
        cprint(f"\n📏 Midiendo error...", Color.CYAN, bold=True)
        
        # Obtener pose real del robot
        pose = self.get_robot_pose()
        if not pose:
            cprint("❌ No se pudo leer pose del robot", Color.RED)
            return None
        
        real_x, real_y = pose[0], pose[1]
        pred_x, pred_y = rob_xy_pred
        
        # Calcular error
        error_x = real_x - pred_x
        error_y = real_y - pred_y
        error_total = np.sqrt(error_x**2 + error_y**2)
        
        # Guardar resultado
        result = {
            'cam_xy': cam_xy,
            'pred_xy': rob_xy_pred,
            'real_xy': (real_x, real_y),
            'error_x': error_x,
            'error_y': error_y,
            'error_total': error_total
        }
        self.test_results.append(result)
        
        # Mostrar resultado
        cprint(f"\n   📍 RESULTADO:", Color.CYAN, bold=True)
        cprint(f"      CamXY:    ({cam_xy[0]:+.1f}, {cam_xy[1]:+.1f}) mm", Color.BLUE)
        cprint(f"      Predicho: ({pred_x:+.1f}, {pred_y:+.1f}) mm", Color.BLUE)
        cprint(f"      Real:     ({real_x:+.1f}, {real_y:+.1f}) mm", Color.BLUE)
        cprint(f"      Error:    ΔX={error_x:+.2f} ΔY={error_y:+.2f} mm", Color.YELLOW)
        
        if error_total <= 3.0:
            cprint(f"      Distancia: {error_total:.2f} mm ✅ EXCELENTE", Color.GREEN, bold=True)
        elif error_total <= 5.0:
            cprint(f"      Distancia: {error_total:.2f} mm ⚠️ ACEPTABLE", Color.YELLOW, bold=True)
        else:
            cprint(f"      Distancia: {error_total:.2f} mm ❌ FUERA DE TOLERANCIA", Color.RED, bold=True)
        
        return result

    def show_summary(self):
        """Mostrar resumen de todas las pruebas"""
        if not self.test_results:
            cprint("\n⚠️ No hay resultados de pruebas todavía.", Color.YELLOW)
            return
        
        cprint("\n" + "="*60, Color.CYAN)
        cprint("📊 RESUMEN DE PRUEBAS", Color.CYAN, bold=True)
        cprint("="*60, Color.CYAN)
        
        total_error = 0
        for i, r in enumerate(self.test_results, 1):
            err = r['error_total']
            total_error += err
            
            if err <= 3.0:
                status = "✅"
                color = Color.GREEN
            elif err <= 5.0:
                status = "⚠️"
                color = Color.YELLOW
            else:
                status = "❌"
                color = Color.RED
            
            cprint(f"   Prueba {i}: {err:.2f} mm {status}", color)
        
        avg_error = total_error / len(self.test_results)
        cprint(f"\n   Promedio: {avg_error:.2f} mm", Color.CYAN, bold=True)
        cprint(f"   Total pruebas: {len(self.test_results)}", Color.CYAN)
        
        if avg_error <= 3.0:
            cprint("\n   🎉 Calibración EXCELENTE", Color.GREEN, bold=True)
        elif avg_error <= 5.0:
            cprint("\n   👍 Calibración ACEPTABLE", Color.YELLOW, bold=True)
        else:
            cprint("\n   ⚠️ Calibración necesita mejora", Color.RED, bold=True)
        
        cprint("="*60, Color.CYAN)

    def print_menu(self):
        """Mostrar menú"""
        cprint("\n" + "="*60, Color.CYAN)
        cprint("COMANDOS", Color.CYAN, bold=True)
        cprint("="*60, Color.CYAN)
        cprint("  [ENTER] = Capturar Tag 99 y mover robot", Color.CYAN)
        cprint("  [e]     = Medir ERROR (después de que llegue el robot)", Color.CYAN)
        cprint("  [s]     = Mostrar RESUMEN de pruebas", Color.CYAN)
        cprint("  [h]     = Mostrar este menú", Color.CYAN)
        cprint("  [q]     = Salir", Color.CYAN)
        cprint("="*60, Color.CYAN)

    def run_test(self):
        """Ejecutar prueba"""
        time.sleep(1.0)
        
        self.print_menu()
        
        while self.running:
            cprint("\n" + "-"*40, Color.YELLOW)
            cprint("Coloca el Tag 99 donde quieras probar", Color.YELLOW)
            cprint("Comando (ENTER=mover, e=medir, s=resumen, q=salir): ", Color.CYAN)
            
            try:
                resp = input(">>> ").strip().lower()
            except EOFError:
                break
            
            if resp == 'q':
                cprint("\n👋 Saliendo...", Color.YELLOW)
                self.running = False
                break
            
            elif resp == 'e':
                self.measure_error()
            
            elif resp == 's':
                self.show_summary()
            
            elif resp == 'h':
                self.print_menu()
            
            elif resp == '' or resp == 'm':
                # Capturar posición del Tag 99
                pos = self.capture_tag_position(self.TARGET_TAG)
                if pos is None:
                    cprint("\n⚠️ No se pudo capturar Tag 99. Intenta de nuevo.", Color.YELLOW)
                    continue
                
                cam_x, cam_y = pos[0], pos[1]
                
                # Transformar a coordenadas del robot
                rob_x, rob_y = self.transform_cam_to_rob(cam_x, cam_y)
                
                cprint(f"\n🎯 Posición calculada:", Color.CYAN, bold=True)
                cprint(f"   CamXY:  ({cam_x:+.1f}, {cam_y:+.1f}) mm", Color.CYAN)
                cprint(f"   RobXY:  ({rob_x:+.1f}, {rob_y:+.1f}) mm", Color.CYAN)
                cprint(f"   Z:      {self.z_trabajo:.1f} mm", Color.CYAN)
                
                cprint(f"\n¿Mover robot? (s/n): ", Color.MAGENTA)
                confirm = input(">>> ").strip().lower()
                
                if confirm != 's':
                    cprint("   ⏭️ Cancelado", Color.YELLOW)
                    self.last_prediction = None
                    continue
                
                # Guardar predicción
                self.last_prediction = ((cam_x, cam_y), (rob_x, rob_y))
                
                # Mover robot
                cprint(f"\n🤖 Moviendo robot...", Color.YELLOW)
                
                if self.move_robot(rob_x, rob_y, self.z_trabajo):
                    cprint("✅ Robot en posición", Color.GREEN, bold=True)
                    cprint("\n👁️ Verifica visualmente si el TCP está sobre el Tag 99", Color.MAGENTA)
                    cprint("📏 Presiona 'e' para medir el error", Color.YELLOW, bold=True)
                else:
                    cprint("❌ Error moviendo robot", Color.RED)
                    self.last_prediction = None
        
        # Mostrar resumen final
        if self.test_results:
            self.show_summary()
        
        cprint("\n" + "="*60, Color.GREEN)
        cprint("TEST FINALIZADO", Color.GREEN, bold=True)
        cprint("="*60, Color.GREEN)

    def destroy_node(self):
        self.running = False
        super().destroy_node()


# ============================================================
# MAIN
# ============================================================
def main(args=None):
    rclpy.init(args=args)
    node = None
    
    try:
        node = TestTag99Node()
        rclpy.spin(node)
    except KeyboardInterrupt:
        cprint("\n⚠️ Interrumpido por usuario", Color.YELLOW)
    finally:
        if node:
            node.destroy_node()
        try:
            rclpy.shutdown()
        except:
            pass


if __name__ == "__main__":
    main()
