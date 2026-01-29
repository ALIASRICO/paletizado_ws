#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
VALIDACIÓN DE CALIBRACIÓN (ROS2) - SIN TAG99
Prueba la matriz affine moviendo el robot a tags conocidos y midiendo el error.

Flujo:
    1. Seleccionar tag (1-4)
    2. Capturar posición del tag (c)
    3. Mover robot a posición predicha (m)
    4. Esperar confirmación del usuario
    5. Medir error comparando posición predicha vs real

Uso:
    Terminal 1: ros2 run paletizado_jugos vision_camara
    Terminal 2: ros2 run paletizado_jugos dobot_control
    Terminal 3: ros2 run paletizado_jugos validate_calibration
"""

import os
import sys
import json
import time
import threading
import traceback

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from paletizado_interfaces.msg import TagArray
from paletizado_interfaces.srv import MoveLinear, GetPose


# ============================================================
# COLORES ANSI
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


def print_error(msg, solution=None):
    cprint(f"\n❌ ERROR: {msg}", Color.RED, bold=True)
    if solution:
        cprint(f"   💡 Solución: {solution}", Color.YELLOW)


def print_success(msg):
    cprint(f"✅ {msg}", Color.GREEN)


def print_warning(msg):
    cprint(f"⚠️ {msg}", Color.YELLOW)


def print_info(msg):
    cprint(f"ℹ️ {msg}", Color.CYAN)


# ============================================================
# INPUT NO BLOQUEANTE
# ============================================================
class KeyboardInput:
    def __init__(self):
        self.fd = None
        self.old_settings = None
        self.active = False
    
    def start(self):
        try:
            import termios
            import tty
            self.fd = sys.stdin.fileno()
            self.old_settings = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
            self.active = True
            return True
        except Exception as e:
            print_warning(f"Modo teclado no disponible: {e}")
            self.active = False
            return False
    
    def stop(self):
        if self.old_settings and self.fd is not None:
            try:
                import termios
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)
            except Exception:
                pass
        self.active = False
    
    def get_key(self):
        if not self.active:
            return None
        try:
            import select
            if select.select([sys.stdin], [], [], 0.0)[0]:
                key = sys.stdin.read(1)
                return key.lower() if key else None
        except Exception:
            pass
        return None


# ============================================================
# NODO DE VALIDACIÓN
# ============================================================
class ValidateCalibrationNode(Node):
    def __init__(self):
        super().__init__('validate_calibration_node')
        self.cb = ReentrantCallbackGroup()

        # Configuración
        self.TAGS_BELT = [10, 11, 12, 13]
        self.config_path = os.path.expanduser('~/paletizado_ws/calibration_config.json')

        # Estado
        self.cfg = None
        self.A = None
        self.z_trabajo = None
        
        # Cargar calibración
        if not self.load_calibration():
            print_error("No se pudo cargar calibration_config.json")
            return

        # Tags
        self.tags = {}
        self.tags_lock = threading.Lock()
        self.tags_received = False
        self.selected_tag = 10
        self.saved_positions = {}  # {tag_id: (x_mm, y_mm)}
        
        # Resultados de validación
        self.validation_results = {}  # {tag_id: {'pred': (x,y), 'real': (x,y), 'error': float}}
        
        # Última predicción (para medir después)
        self.last_prediction = None  # (tag_id, xr, yr)
        
        # Keyboard
        self.keyboard = KeyboardInput()
        self.running = True

        # Subscripción a tags
        self.sub_tags = self.create_subscription(
            TagArray, '/vision/tags_detected',
            self.tags_cb, 10, callback_group=self.cb
        )

        # Clientes de servicios
        self.cli_move = self.create_client(MoveLinear, '/dobot/move_linear', callback_group=self.cb)
        self.cli_pose = self.create_client(GetPose, '/dobot/get_pose', callback_group=self.cb)

        # Verificar conexiones
        if not self.verify_connections():
            return

        # Iniciar loop interactivo
        self.main_thread = threading.Thread(target=self.run_interactive, daemon=True)
        self.main_thread.start()

    def load_calibration(self):
        """Cargar archivo de calibración"""
        if not os.path.exists(self.config_path):
            print_error(f"No existe: {self.config_path}", "Ejecuta primero la calibración")
            return False
        
        try:
            with open(self.config_path, 'r') as f:
                self.cfg = json.load(f)
            
            # Cargar affine (requerido)
            if 'affine_belt_2x3' not in self.cfg:
                print_error("No hay affine_belt_2x3 en el archivo")
                return False
            self.A = self.cfg['affine_belt_2x3']
            
            # Cargar z_trabajo (nuevo formato)
            if 'z_trabajo_mm' in self.cfg:
                self.z_trabajo = self.cfg['z_trabajo_mm']
            else:
                self.z_trabajo = 200.0
                print_warning(f"No se encontró z_trabajo_mm, usando default: {self.z_trabajo} mm")
            
            # Info de la calibración
            rmse = self.cfg.get('metrics', {}).get('belt_rmse_mm', 0.0)
            points = self.cfg.get('metrics', {}).get('belt_points', 0)
            tags = self.cfg.get('calibrated_tags', [])
            
            cprint("\n" + "="*60, Color.CYAN)
            print_success(f"Calibración cargada: {self.config_path}")
            cprint(f"   RMSE: {rmse:.2f} mm", Color.CYAN)
            cprint(f"   Puntos: {points}", Color.CYAN)
            cprint(f"   Tags: {tags}", Color.CYAN)
            cprint(f"   Z trabajo: {self.z_trabajo:.2f} mm", Color.CYAN)
            cprint("="*60, Color.CYAN)
            
            return True
        except Exception as e:
            print_error(f"Error cargando calibración: {e}")
            traceback.print_exc()
            return False

    def verify_connections(self):
        """Verificar conexiones"""
        cprint("\n" + "="*60, Color.CYAN)
        cprint("VERIFICANDO CONEXIONES", Color.CYAN, bold=True)
        cprint("="*60, Color.CYAN)
        
        all_ok = True
        
        # Servicio move_linear
        print_info("Verificando /dobot/move_linear...")
        if self.cli_move.wait_for_service(timeout_sec=5.0):
            print_success("Servicio /dobot/move_linear conectado")
        else:
            print_error("/dobot/move_linear no disponible", "Ejecuta: ros2 run paletizado_jugos dobot_control")
            all_ok = False
        
        # Servicio get_pose
        print_info("Verificando /dobot/get_pose...")
        if self.cli_pose.wait_for_service(timeout_sec=5.0):
            print_success("Servicio /dobot/get_pose conectado")
        else:
            print_error("/dobot/get_pose no disponible", "Ejecuta: ros2 run paletizado_jugos dobot_control")
            all_ok = False
        
        # Topic de tags
        print_info("Verificando /vision/tags_detected...")
        t0 = time.time()
        while time.time() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.tags_received:
                break
        
        if self.tags_received:
            print_success("Topic /vision/tags_detected activo")
            visible = self.get_visible_tags()
            if visible:
                cprint(f"   Tags visibles: {visible}", Color.GREEN)
        else:
            print_error("/vision/tags_detected sin datos", "Ejecuta: ros2 run paletizado_jugos vision_camara")
            all_ok = False
        
        # Probar pose
        print_info("Probando lectura de pose...")
        pose = self.get_robot_pose()
        if pose:
            print_success(f"Pose actual: X={pose[0]:.1f} Y={pose[1]:.1f} Z={pose[2]:.1f}")
        else:
            print_error("No se puede leer pose del robot")
            all_ok = False
        
        if all_ok:
            cprint("\n✅ Todas las conexiones OK", Color.GREEN, bold=True)
        else:
            cprint("\n❌ Hay problemas de conexión", Color.RED, bold=True)
        
        return all_ok

    def tags_cb(self, msg: TagArray):
        """Callback de detección de tags"""
        try:
            with self.tags_lock:
                self.tags.clear()
                for det in msg.detections:
                    if det.z > 0.05:  # Validar Z
                        self.tags[int(det.id)] = {
                            "x": float(det.x),
                            "y": float(det.y),
                            "z": float(det.z),
                        }
                self.tags_received = True
        except Exception as e:
            self.get_logger().error(f"Error en tags_cb: {e}")

    def get_tag(self, tag_id):
        """Obtener datos de un tag"""
        with self.tags_lock:
            d = self.tags.get(tag_id)
            return dict(d) if d else None

    def get_visible_tags(self):
        """Obtener lista de tags visibles"""
        visible = []
        with self.tags_lock:
            for tid in self.TAGS_BELT:
                if tid in self.tags:
                    visible.append(tid)
        return visible

    def transform_cam_to_rob(self, x_mm, y_mm):
        """Aplicar affine: CameraXY -> RobotXY (mm)"""
        xr = self.A[0][0] * x_mm + self.A[0][1] * y_mm + self.A[0][2]
        yr = self.A[1][0] * x_mm + self.A[1][1] * y_mm + self.A[1][2]
        return xr, yr

    def get_robot_pose(self):
        """Obtener pose actual del robot con spin"""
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
            self.get_logger().error(f"Error get_pose: {e}")
        return None

    def move_robot(self, x, y, z, r=0.0):
        """Mover robot a posición"""
        try:
            req = MoveLinear.Request()
            req.x = float(x)
            req.y = float(y)
            req.z = float(z)
            req.r = float(r)
            
            future = self.cli_move.call_async(req)
            
            t0 = time.time()
            while not future.done():
                if time.time() - t0 > 30.0:
                    print_error("Timeout moviendo robot")
                    return False
                rclpy.spin_once(self, timeout_sec=0.1)
            
            result = future.result()
            return result.success if result else False
        except Exception as e:
            print_error(f"Error moviendo robot: {e}")
            return False

    def capture_tag_position(self, tag_id, num_samples=20):
        """Capturar posición de un tag"""
        cprint(f"\n📷 Capturando posición del tag {tag_id}...", Color.CYAN)
        
        samples = []
        t0 = time.time()
        
        while len(samples) < num_samples and time.time() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.02)
            
            tag = self.get_tag(tag_id)
            if tag:
                samples.append([tag['x'] * 1000, tag['y'] * 1000])  # Convertir a mm
                print(f"\r   Muestras: {len(samples)}/{num_samples}", end="", flush=True)
            
            time.sleep(0.03)
        
        print()
        
        if len(samples) < 5:
            print_error(f"Solo {len(samples)} muestras. Tag no visible.")
            return False
        
        arr = np.array(samples)
        median_xy = np.median(arr, axis=0)
        std_xy = np.std(arr, axis=0)
        
        self.saved_positions[tag_id] = (median_xy[0], median_xy[1])
        
        print_success(f"Posición GUARDADA:")
        cprint(f"      CamXY: ({median_xy[0]:+.1f}, {median_xy[1]:+.1f}) mm", Color.GREEN)
        cprint(f"      Desv.std: ({std_xy[0]:.2f}, {std_xy[1]:.2f}) mm", Color.BLUE)
        
        # Calcular posición predicha del robot
        xr, yr = self.transform_cam_to_rob(median_xy[0], median_xy[1])
        cprint(f"      RobXY predicho: ({xr:+.1f}, {yr:+.1f}) mm", Color.CYAN)
        
        return True

    def move_to_tag(self):
        """Mover robot al tag seleccionado (sin medir error todavía)"""
        if self.selected_tag not in self.saved_positions:
            print_error(f"No hay posición guardada del tag {self.selected_tag}", 
                       "Primero presiona 'c' para capturar")
            return
        
        cam_xy = self.saved_positions[self.selected_tag]
        xr, yr = self.transform_cam_to_rob(cam_xy[0], cam_xy[1])
        
        cprint(f"\n🎯 Moviendo a Tag {self.selected_tag}:", Color.CYAN, bold=True)
        cprint(f"   CamXY: ({cam_xy[0]:+.1f}, {cam_xy[1]:+.1f}) mm", Color.CYAN)
        cprint(f"   RobXY predicho: ({xr:+.1f}, {yr:+.1f}) mm", Color.CYAN)
        cprint(f"   Z trabajo: {self.z_trabajo:.1f} mm", Color.CYAN)
        
        # Mover a la posición
        cprint(f"\n   Moviendo...", Color.YELLOW)
        if not self.move_robot(xr, yr, self.z_trabajo):
            print_error("Error en movimiento")
            self.last_prediction = None
            return
        
        # Guardar predicción para medir después
        self.last_prediction = (self.selected_tag, xr, yr, cam_xy)
        
        print_success("Robot en posición")
        cprint(f"\n   👁️ Verifica visualmente si el TCP está centrado sobre el tag", Color.MAGENTA)
        cprint(f"   📏 Presiona 'e' para medir el error cuando estés listo", Color.YELLOW, bold=True)

    def measure_error(self):
        """Medir error después de que el robot llegó a la posición"""
        if self.last_prediction is None:
            print_error("No hay movimiento pendiente", "Primero usa 'm' para mover el robot")
            return
        
        tag_id, xr_pred, yr_pred, cam_xy = self.last_prediction
        
        cprint(f"\n📏 Midiendo error para Tag {tag_id}...", Color.CYAN, bold=True)
        
        # Obtener pose real
        pose = self.get_robot_pose()
        if not pose:
            print_error("No se pudo leer pose del robot")
            return
        
        real_x, real_y = pose[0], pose[1]
        
        # Calcular error
        error_x = real_x - xr_pred
        error_y = real_y - yr_pred
        error_total = np.sqrt(error_x**2 + error_y**2)
        
        # Guardar resultado
        self.validation_results[tag_id] = {
            'cam_xy': cam_xy,
            'pred_xy': (xr_pred, yr_pred),
            'real_xy': (real_x, real_y),
            'error': error_total
        }
        
        cprint(f"\n   📍 RESULTADO Tag {tag_id}:", Color.CYAN, bold=True)
        cprint(f"      Predicho: ({xr_pred:+.1f}, {yr_pred:+.1f}) mm", Color.BLUE)
        cprint(f"      Real:     ({real_x:+.1f}, {real_y:+.1f}) mm", Color.BLUE)
        cprint(f"      Error:    ΔX={error_x:+.2f} ΔY={error_y:+.2f} mm", Color.YELLOW)
        
        if error_total <= 3.0:
            cprint(f"      Distancia: {error_total:.2f} mm ✅ EXCELENTE", Color.GREEN, bold=True)
        elif error_total <= 5.0:
            cprint(f"      Distancia: {error_total:.2f} mm ⚠️ ACEPTABLE", Color.YELLOW, bold=True)
        else:
            cprint(f"      Distancia: {error_total:.2f} mm ❌ FUERA DE TOLERANCIA", Color.RED, bold=True)
        
        # Limpiar predicción
        self.last_prediction = None

    def show_visible_tags(self):
        """Mostrar tags visibles"""
        rclpy.spin_once(self, timeout_sec=0.1)
        
        cprint("\n📷 Tags visibles:", Color.CYAN, bold=True)
        
        for tid in self.TAGS_BELT:
            tag = self.get_tag(tid)
            if tag:
                x_mm = tag['x'] * 1000
                y_mm = tag['y'] * 1000
                xr, yr = self.transform_cam_to_rob(x_mm, y_mm)
                
                marker = " ◀" if tid == self.selected_tag else ""
                saved = " ✓" if tid in self.saved_positions else ""
                
                cprint(f"   Tag {tid}: CamXY=({x_mm:+.1f}, {y_mm:+.1f}) → RobXY=({xr:+.1f}, {yr:+.1f}){saved}{marker}", Color.GREEN)
            else:
                cprint(f"   Tag {tid}: no visible", Color.RED)

    def show_residuals(self):
        """Mostrar residuales de calibración"""
        cprint("\n📊 Residuales de calibración:", Color.CYAN, bold=True)
        
        cam = self.cfg['samples_belt']['cam_xy_mm']
        rob = self.cfg['samples_belt']['rob_xy_mm']
        tags = self.cfg.get('calibrated_tags', list(range(len(cam))))
        
        total_sq = 0
        worst = (0, None)
        
        for tid, (c, r) in zip(tags, zip(cam, rob)):
            xr, yr = self.transform_cam_to_rob(c[0], c[1])
            dx = r[0] - xr
            dy = r[1] - yr
            err = np.sqrt(dx*dx + dy*dy)
            total_sq += err*err
            
            color = Color.GREEN if err <= 3.0 else (Color.YELLOW if err <= 5.0 else Color.RED)
            cprint(f"   Tag {tid}: error = {err:.2f} mm  (dX={dx:+.2f}, dY={dy:+.2f})", color)
            
            if err > worst[0]:
                worst = (err, tid)
        
        rmse = np.sqrt(total_sq / len(cam))
        cprint(f"\n   RMSE: {rmse:.2f} mm", Color.CYAN)
        if worst[1] is not None:
            cprint(f"   Peor punto: Tag {worst[1]} con {worst[0]:.2f} mm", Color.YELLOW)

    def show_validation_summary(self):
        """Mostrar resumen de validación"""
        if not self.validation_results:
            print_warning("No hay resultados de validación. Usa 'c' → 'm' → 'e' para validar tags.")
            return
        
        cprint("\n📊 RESUMEN DE VALIDACIÓN:", Color.CYAN, bold=True)
        cprint("="*60, Color.CYAN)
        
        total_error = 0
        count = 0
        
        for tid in sorted(self.validation_results.keys()):
            r = self.validation_results[tid]
            err = r['error']
            total_error += err
            count += 1
            
            color = Color.GREEN if err <= 3.0 else (Color.YELLOW if err <= 5.0 else Color.RED)
            status = "✅" if err <= 3.0 else ("⚠️" if err <= 5.0 else "❌")
            
            cprint(f"   Tag {tid}: {err:.2f} mm {status}", color)
        
        if count > 0:
            avg_error = total_error / count
            cprint(f"\n   Promedio: {avg_error:.2f} mm", Color.CYAN, bold=True)
            
            if avg_error <= 3.0:
                cprint("   🎉 Calibración EXCELENTE", Color.GREEN, bold=True)
            elif avg_error <= 5.0:
                cprint("   👍 Calibración ACEPTABLE", Color.YELLOW, bold=True)
            else:
                cprint("   ⚠️ Calibración necesita mejora", Color.RED, bold=True)
        
        cprint("="*60, Color.CYAN)

    def run_all_validation(self):
        """Validar todos los tags automáticamente"""
        self.keyboard.stop()
        
        cprint("\n🔄 VALIDACIÓN AUTOMÁTICA DE TODOS LOS TAGS", Color.CYAN, bold=True)
        
        for tid in self.TAGS_BELT:
            cprint(f"\n{'='*40}", Color.YELLOW)
            cprint(f"Tag {tid}", Color.YELLOW, bold=True)
            cprint(f"{'='*40}", Color.YELLOW)
            
            self.selected_tag = tid
            
            # Capturar
            if not self.capture_tag_position(tid):
                cprint(f"   ⏭️ Saltando tag {tid}", Color.YELLOW)
                continue
            
            # Mover
            self.move_to_tag()
            
            # Esperar confirmación
            cprint(f"\n   Presiona ENTER cuando el robot haya llegado...", Color.MAGENTA)
            input()
            
            # Medir error
            self.measure_error()
        
        # Mostrar resumen
        self.show_validation_summary()
        
        self.keyboard.start()

    def print_menu(self):
        """Mostrar menú"""
        cprint("\n" + "="*60, Color.CYAN)
        cprint("VALIDACIÓN DE CALIBRACIÓN (SIN TAG99)", Color.CYAN, bold=True)
        cprint("="*60, Color.CYAN)
        cprint(f"Tag seleccionado: {self.selected_tag}", Color.YELLOW)
        
        if self.selected_tag in self.saved_positions:
            pos = self.saved_positions[self.selected_tag]
            cprint(f"Posición guardada: ({pos[0]:+.1f}, {pos[1]:+.1f}) mm ✓", Color.GREEN)
        else:
            cprint("Posición guardada: (ninguna)", Color.RED)
        
        if self.last_prediction:
            cprint(f"⏳ Movimiento pendiente: Tag {self.last_prediction[0]} (presiona 'e' para medir)", Color.YELLOW)
        
        cprint("\nComandos:", Color.CYAN)
        cprint("  1-4  = Seleccionar tag (10-13)", Color.CYAN)
        cprint("  v    = Ver tags visibles", Color.CYAN)
        cprint("  c    = CAPTURAR posición del tag", Color.CYAN)
        cprint("  m    = MOVER robot al tag", Color.CYAN)
        cprint("  e    = MEDIR ERROR (después de que el robot llegue)", Color.CYAN)
        cprint("  a    = Validar TODOS los tags automáticamente", Color.CYAN)
        cprint("  s    = Mostrar resumen de validación", Color.CYAN)
        cprint("  r    = Ver residuales de calibración", Color.CYAN)
        cprint("  h    = Mostrar este menú", Color.CYAN)
        cprint("  q    = Salir", Color.CYAN)
        cprint("\nFlujo: 1 → c → m → (esperar) → e → 2 → c → m → e → ... → s", Color.YELLOW)
        cprint("="*60, Color.CYAN)

    def run_interactive(self):
        """Loop interactivo"""
        time.sleep(0.5)
        
        self.print_menu()
        
        if not self.keyboard.start():
            # Modo alternativo sin teclado no bloqueante
            self.run_input_mode()
            return
        
        try:
            while self.running:
                rclpy.spin_once(self, timeout_sec=0.01)
                
                key = self.keyboard.get_key()
                
                if key == '1':
                    self.selected_tag = 10
                    cprint(f"\n✅ Tag 10 seleccionado", Color.GREEN)
                elif key == '2':
                    self.selected_tag = 11
                    cprint(f"\n✅ Tag 11 seleccionado", Color.GREEN)
                elif key == '3':
                    self.selected_tag = 12
                    cprint(f"\n✅ Tag 12 seleccionado", Color.GREEN)
                elif key == '4':
                    self.selected_tag = 13
                    cprint(f"\n✅ Tag 13 seleccionado", Color.GREEN)
                elif key == 'v':
                    self.show_visible_tags()
                elif key == 'c':
                    self.capture_tag_position(self.selected_tag)
                elif key == 'm':
                    self.move_to_tag()
                elif key == 'e':
                    self.measure_error()
                elif key == 'a':
                    self.run_all_validation()
                elif key == 's':
                    self.show_validation_summary()
                elif key == 'r':
                    self.show_residuals()
                elif key == 'h':
                    self.print_menu()
                elif key == 'q':
                    cprint("\n👋 Saliendo...", Color.YELLOW)
                    self.running = False
                    break
                
                time.sleep(0.03)
        
        except Exception as e:
            print_error(f"Error: {e}")
            traceback.print_exc()
        finally:
            self.keyboard.stop()

    def run_input_mode(self):
        """Modo alternativo usando input()"""
        print_warning("Usando modo input() (escribe comando y ENTER)")
        
        while self.running:
            try:
                cmd = input("\nComando (1-4/v/c/m/e/a/s/r/h/q): ").strip().lower()
                
                if cmd == '1':
                    self.selected_tag = 10
                    cprint("✅ Tag 10 seleccionado", Color.GREEN)
                elif cmd == '2':
                    self.selected_tag = 11
                    cprint("✅ Tag 11 seleccionado", Color.GREEN)
                elif cmd == '3':
                    self.selected_tag = 12
                    cprint("✅ Tag 12 seleccionado", Color.GREEN)
                elif cmd == '4':
                    self.selected_tag = 13
                    cprint("✅ Tag 13 seleccionado", Color.GREEN)
                elif cmd == 'v':
                    self.show_visible_tags()
                elif cmd == 'c':
                    self.capture_tag_position(self.selected_tag)
                elif cmd == 'm':
                    self.move_to_tag()
                elif cmd == 'e':
                    self.measure_error()
                elif cmd == 'a':
                    self.run_all_validation()
                elif cmd == 's':
                    self.show_validation_summary()
                elif cmd == 'r':
                    self.show_residuals()
                elif cmd == 'h':
                    self.print_menu()
                elif cmd == 'q':
                    cprint("👋 Saliendo...", Color.YELLOW)
                    self.running = False
                    break
            except EOFError:
                break
            except KeyboardInterrupt:
                break

    def destroy_node(self):
        self.running = False
        self.keyboard.stop()
        super().destroy_node()


# ============================================================
# MAIN
# ============================================================
def main(args=None):
    rclpy.init(args=args)
    node = None
    
    try:
        node = ValidateCalibrationNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        cprint("\n⚠️ Interrumpido por usuario", Color.YELLOW)
    except Exception as e:
        print_error(f"Error: {e}")
        traceback.print_exc()
    finally:
        if node:
            node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
