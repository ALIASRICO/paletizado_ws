#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
CALIBRACIÓN SIMPLE Y ROBUSTA (SIN TAG99)
Solo usa los centros de los tags 10, 11, 12, 13

Características:
- Manejo completo de errores
- Validaciones en cada paso
- Guardado automático de progreso
- Reintentos automáticos
- Timeouts configurables
- Mensajes claros con soluciones

Flujo:
1. Verificar conexiones (visión + robot)
2. Para cada tag (10-13):
   - Capturar posición del tag (CamXY)
   - Mover robot "a ojo" al centro del tag
   - ESPACIO para guardar el par (CamXY, RobXY)
   - Guardado automático después de cada punto
3. Definir Z de trabajo segura
4. Calcular affine y guardar

Uso:
    Terminal 1: ros2 run paletizado_jugos vision_camara
    Terminal 2: ros2 run paletizado_jugos dobot_control
    Terminal 3: ros2 run paletizado_jugos calibracion
"""

import os
import sys
import json
import time
import threading
import traceback

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from paletizado_interfaces.msg import TagArray
from paletizado_interfaces.srv import GetPose


# ============================================================
# CONFIGURACIÓN
# ============================================================
class Config:
    # Tags a calibrar
    TAGS_BELT = [10, 11, 12, 13]
    
    # Timeouts (segundos)
    SERVICE_TIMEOUT = 15.0
    POSE_TIMEOUT = 5.0
    TAG_CAPTURE_TIMEOUT = 10.0
    
    # Muestras para captura de tag
    TAG_SAMPLES = 20
    TAG_MIN_SAMPLES = 10
    
    # Desviación estándar máxima aceptable (metros)
    MAX_STD_DEV = 0.005  # 5mm
    
    # Reintentos
    MAX_RETRIES = 3
    RETRY_DELAY = 1.0
    
    # Archivo de configuración
    CONFIG_PATH = os.path.expanduser('~/paletizado_ws/calibration_config.json')
    BACKUP_PATH = os.path.expanduser('~/paletizado_ws/calibration_progress.json')


# ============================================================
# COLORES ANSI PARA TERMINAL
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
    WHITE = "\033[97m"


def cprint(msg, color=Color.RESET, bold=False):
    """Print con colores"""
    prefix = Color.BOLD if bold else ""
    print(f"{prefix}{color}{msg}{Color.RESET}")


def print_error(msg, solution=None):
    """Imprimir error con solución sugerida"""
    cprint(f"\n❌ ERROR: {msg}", Color.RED, bold=True)
    if solution:
        cprint(f"   💡 Solución: {solution}", Color.YELLOW)


def print_success(msg):
    """Imprimir éxito"""
    cprint(f"✅ {msg}", Color.GREEN)


def print_warning(msg):
    """Imprimir advertencia"""
    cprint(f"⚠️ {msg}", Color.YELLOW)


def print_info(msg):
    """Imprimir información"""
    cprint(f"ℹ️ {msg}", Color.CYAN)


# ============================================================
# INPUT NO BLOQUEANTE (UBUNTU/LINUX)
# ============================================================
class KeyboardInput:
    """Manejo de teclado no bloqueante para Linux"""
    
    def __init__(self):
        self.fd = None
        self.old_settings = None
        self.active = False
    
    def start(self):
        """Iniciar modo de captura de teclas"""
        try:
            import termios
            import tty
            self.fd = sys.stdin.fileno()
            self.old_settings = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
            self.active = True
            return True
        except Exception as e:
            print_warning(f"No se pudo iniciar captura de teclado: {e}")
            self.active = False
            return False
    
    def stop(self):
        """Restaurar modo normal de terminal"""
        if self.old_settings and self.fd is not None:
            try:
                import termios
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)
            except Exception:
                pass
        self.active = False
    
    def get_key(self):
        """Obtener tecla presionada (no bloqueante)"""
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
# FUNCIONES MATEMÁTICAS
# ============================================================
def estimate_affine2d(cam_xy_mm, rob_xy_mm):
    """
    Estimar transformación affine 2D
    
    Args:
        cam_xy_mm: Lista de puntos [[x,y], ...] en mm (cámara)
        rob_xy_mm: Lista de puntos [[x,y], ...] en mm (robot)
    
    Returns:
        tuple: (matriz_affine_2x3, rmse, num_inliers)
    """
    if len(cam_xy_mm) < 3:
        return None, None, 0

    try:
        cam = np.asarray(cam_xy_mm, dtype=np.float32)
        rob = np.asarray(rob_xy_mm, dtype=np.float32)
        
        # Validar que no haya NaN o Inf
        if np.any(np.isnan(cam)) or np.any(np.isnan(rob)):
            print_error("Datos contienen valores NaN")
            return None, None, 0
        
        if np.any(np.isinf(cam)) or np.any(np.isinf(rob)):
            print_error("Datos contienen valores infinitos")
            return None, None, 0

        if len(cam_xy_mm) == 3:
            # Exactamente 3 puntos: usar getAffineTransform
            A = cv2.getAffineTransform(cam, rob)
            return A, 0.0, 3
        else:
            # 4+ puntos: usar estimateAffine2D con RANSAC
            A, inliers = cv2.estimateAffine2D(
                cam, rob,
                method=cv2.RANSAC,
                ransacReprojThreshold=5.0
            )
            
            if A is None:
                print_error("cv2.estimateAffine2D retornó None")
                return None, None, 0
            
            # Calcular error
            proj = (A[:, :2] @ cam.T + A[:, 2:3]).T
            errors = np.linalg.norm(proj - rob, axis=1)
            rmse = float(np.sqrt(np.mean(errors**2)))
            inl = int(inliers.sum()) if inliers is not None else len(cam)
            
            return A, rmse, inl
            
    except Exception as e:
        print_error(f"Error calculando affine: {e}")
        return None, None, 0


def validate_affine(A):
    """Validar que la matriz affine sea razonable"""
    if A is None:
        return False, "Matriz es None"
    
    try:
        # Verificar forma
        if A.shape != (2, 3):
            return False, f"Forma incorrecta: {A.shape}, esperado (2, 3)"
        
        # Verificar NaN/Inf
        if np.any(np.isnan(A)) or np.any(np.isinf(A)):
            return False, "Matriz contiene NaN o Inf"
        
        # Verificar escala razonable (entre 0.5 y 2.0)
        scale_x = np.sqrt(A[0, 0]**2 + A[0, 1]**2)
        scale_y = np.sqrt(A[1, 0]**2 + A[1, 1]**2)
        
        if not (0.5 < abs(scale_x) < 2.0):
            return False, f"Escala X fuera de rango: {scale_x:.3f}"
        
        if not (0.5 < abs(scale_y) < 2.0):
            return False, f"Escala Y fuera de rango: {scale_y:.3f}"
        
        return True, "OK"
        
    except Exception as e:
        return False, f"Error validando: {e}"


# ============================================================
# NODO DE CALIBRACIÓN ROBUSTA
# ============================================================
class CalibrationNodeRobust(Node):
    def __init__(self):
        super().__init__('calibration_node')
        
        self.cb = ReentrantCallbackGroup()
        
        # Estado
        self.tags = {}
        self.tags_lock = threading.Lock()
        self.tags_received = False
        self.last_tags_time = 0
        
        # Datos de calibración
        self.z_trabajo = None
        self.cam_xy_mm = []
        self.rob_xy_mm = []
        self.calibrated_tags = []
        
        # Control
        self.running = True
        self.keyboard = KeyboardInput()
        
        # Intentar cargar progreso anterior
        self.load_progress()
        
        # Crear subscripción a tags
        self.sub_tags = self.create_subscription(
            TagArray, '/vision/tags_detected',
            self.tags_cb, 10,
            callback_group=self.cb
        )
        
        # Crear cliente de pose
        self.cli_pose = self.create_client(
            GetPose, '/dobot/get_pose',
            callback_group=self.cb
        )
        
        # Verificar conexiones
        if not self.verify_connections():
            return
        
        # Iniciar thread de calibración
        self.calib_thread = threading.Thread(target=self.run_calibration_safe, daemon=True)
        self.calib_thread.start()

    # --------------------------------------------------------
    # VERIFICACIÓN DE CONEXIONES
    # --------------------------------------------------------
    def verify_connections(self):
        """Verificar que todos los servicios estén disponibles"""
        cprint("\n" + "="*60, Color.CYAN)
        cprint("VERIFICANDO CONEXIONES", Color.CYAN, bold=True)
        cprint("="*60, Color.CYAN)
        
        all_ok = True
        
        # 1. Verificar servicio del robot
        print_info("Verificando servicio /dobot/get_pose...")
        if self.cli_pose.wait_for_service(timeout_sec=Config.SERVICE_TIMEOUT):
            print_success("Servicio /dobot/get_pose conectado")
        else:
            print_error(
                "Servicio /dobot/get_pose no disponible",
                "Ejecuta: ros2 run paletizado_jugos dobot_control"
            )
            all_ok = False
        
        # 2. Verificar que llegan tags (CON SPIN_ONCE)
        print_info("Verificando topic /vision/tags_detected...")
        t0 = time.time()
        while time.time() - t0 < 5.0:
            rclpy.spin_once(self, timeout_sec=0.1)  # <-- IMPORTANTE
            if self.tags_received:
                break
        
        if self.tags_received:
            print_success("Topic /vision/tags_detected activo")
        else:
            print_error(
                "No llegan mensajes de /vision/tags_detected",
                "Ejecuta: ros2 run paletizado_jugos vision_camara"
            )
            all_ok = False
        
        # 3. Verificar que hay tags visibles
        if self.tags_received:
            visible = self.get_visible_tags()
            if len(visible) > 0:
                print_success(f"Tags visibles: {visible}")
            else:
                print_warning("No hay tags de cinta visibles (10-13)")
        
        # 4. Probar lectura de pose
        print_info("Probando lectura de pose del robot...")
        pose = self.get_pose_safe()
        if pose:
            print_success(f"Pose actual: X={pose[0]:.1f} Y={pose[1]:.1f} Z={pose[2]:.1f} R={pose[3]:.1f}")
        else:
            print_error(
                "No se puede leer pose del robot",
                "Verifica que el robot esté habilitado"
            )
            all_ok = False
        
        if all_ok:
            cprint("\n✅ Todas las conexiones OK", Color.GREEN, bold=True)
        else:
            cprint("\n❌ Hay problemas de conexión", Color.RED, bold=True)
            cprint("   Corrige los errores antes de continuar", Color.YELLOW)
        
        return all_ok

    # --------------------------------------------------------
    # CALLBACKS
    # --------------------------------------------------------
    def tags_cb(self, msg: TagArray):
        """Callback para mensajes de tags"""
        try:
            with self.tags_lock:
                self.tags.clear()
                for d in msg.detections:
                    tag_id = int(d.id)
                    # Validar datos
                    if not (np.isnan(d.x) or np.isnan(d.y) or np.isnan(d.z)):
                        self.tags[tag_id] = {
                            "x": float(d.x),
                            "y": float(d.y),
                            "z": float(d.z),
                        }
                self.tags_received = True
                self.last_tags_time = time.time()
        except Exception as e:
            self.get_logger().error(f"Error en tags_cb: {e}")

    # --------------------------------------------------------
    # HELPERS CON MANEJO DE ERRORES
    # --------------------------------------------------------
    def get_tag(self, tag_id):
        """Obtener datos de un tag con validación"""
        try:
            with self.tags_lock:
                d = self.tags.get(tag_id)
                if d is None:
                    return None
                # Validar que Z sea razonable (> 5cm)
                if d["z"] < 0.05:
                    return None
                return dict(d)
        except Exception:
            return None

    def get_visible_tags(self):
        """Obtener lista de tags de cinta visibles"""
        visible = []
        try:
            with self.tags_lock:
                for tid in Config.TAGS_BELT:
                    if tid in self.tags and self.tags[tid]["z"] > 0.05:
                        visible.append(tid)
        except Exception:
            pass
        return visible

    def get_pose_safe(self, retries=None):
        """Obtener pose del robot con reintentos"""
        if retries is None:
            retries = Config.MAX_RETRIES
        
        for attempt in range(retries):
            try:
                req = GetPose.Request()
                future = self.cli_pose.call_async(req)
                
                t0 = time.time()
                while not future.done():
                    if time.time() - t0 > Config.POSE_TIMEOUT:
                        if attempt < retries - 1:
                            print_warning(f"Timeout leyendo pose (intento {attempt + 1}/{retries})")
                            time.sleep(Config.RETRY_DELAY)
                        break
                    rclpy.spin_once(self, timeout_sec=0.02)  # <-- IMPORTANTE
                
                if future.done():
                    res = future.result()
                    if res and res.success:
                        return (float(res.x), float(res.y), float(res.z), float(res.r))
                    elif res:
                        self.get_logger().warn(f"get_pose falló: {res.message}")
                        
            except Exception as e:
                self.get_logger().error(f"Error en get_pose: {e}")
                if attempt < retries - 1:
                    time.sleep(Config.RETRY_DELAY)
        
        return None

    def capture_tag_position(self, tag_id):
        """Capturar posición del tag con validación robusta"""
        cprint(f"\n📷 Capturando posición del tag {tag_id}...", Color.CYAN)
        
        samples = []
        t0 = time.time()
        
        while len(samples) < Config.TAG_SAMPLES:
            # Timeout
            if time.time() - t0 > Config.TAG_CAPTURE_TIMEOUT:
                break
            
            # Procesar callbacks de ROS2
            rclpy.spin_once(self, timeout_sec=0.01)  # <-- IMPORTANTE
            
            d = self.get_tag(tag_id)
            if d:
                samples.append([d["x"], d["y"], d["z"]])
                print(f"\r   Muestras: {len(samples)}/{Config.TAG_SAMPLES}", end="", flush=True)
            
            time.sleep(0.03)
        
        print()  # Nueva línea
        
        if len(samples) < Config.TAG_MIN_SAMPLES:
            print_error(
                f"Solo {len(samples)} muestras (mínimo {Config.TAG_MIN_SAMPLES})",
                f"Asegúrate de que el tag {tag_id} esté visible y bien iluminado"
            )
            return None
        
        # Calcular estadísticas
        arr = np.array(samples)
        median_xyz = np.median(arr, axis=0)
        std_xyz = np.std(arr, axis=0)
        
        # Validar estabilidad
        if np.any(std_xyz > Config.MAX_STD_DEV):
            print_warning(f"Alta variabilidad en lecturas (std > {Config.MAX_STD_DEV*1000:.1f}mm)")
            print_warning("Considera estabilizar la cámara o el tag")
        
        cprint(f"   ✅ Posición capturada:", Color.GREEN)
        cprint(f"      X={median_xyz[0]*1000:.1f} Y={median_xyz[1]*1000:.1f} Z={median_xyz[2]*1000:.1f} mm", Color.GREEN)
        cprint(f"      Desv.std: X={std_xyz[0]*1000:.2f} Y={std_xyz[1]*1000:.2f} Z={std_xyz[2]*1000:.2f} mm", Color.BLUE)
        
        return median_xyz

    # --------------------------------------------------------
    # GUARDADO Y CARGA DE PROGRESO
    # --------------------------------------------------------
    def save_progress(self):
        """Guardar progreso actual (backup)"""
        try:
            progress = {
                "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                "calibrated_tags": self.calibrated_tags,
                "cam_xy_mm": self.cam_xy_mm,
                "rob_xy_mm": self.rob_xy_mm,
                "z_trabajo": self.z_trabajo
            }
            with open(Config.BACKUP_PATH, "w") as f:
                json.dump(progress, f, indent=4)
            self.get_logger().debug(f"Progreso guardado en {Config.BACKUP_PATH}")
        except Exception as e:
            self.get_logger().warn(f"No se pudo guardar progreso: {e}")

    def load_progress(self):
        """Cargar progreso anterior si existe"""
        if not os.path.exists(Config.BACKUP_PATH):
            return
        
        try:
            with open(Config.BACKUP_PATH, "r") as f:
                progress = json.load(f)
            
            if progress.get("cam_xy_mm") and len(progress["cam_xy_mm"]) > 0:
                cprint("\n📂 Se encontró progreso anterior:", Color.YELLOW)
                cprint(f"   Tags calibrados: {progress.get('calibrated_tags', [])}", Color.CYAN)
                cprint(f"   Puntos: {len(progress.get('cam_xy_mm', []))}", Color.CYAN)
                
                resp = input("   ¿Continuar desde el progreso anterior? (s/n): ").strip().lower()
                if resp == 's':
                    self.calibrated_tags = progress.get("calibrated_tags", [])
                    self.cam_xy_mm = progress.get("cam_xy_mm", [])
                    self.rob_xy_mm = progress.get("rob_xy_mm", [])
                    self.z_trabajo = progress.get("z_trabajo")
                    print_success("Progreso cargado")
                else:
                    # Eliminar progreso anterior
                    os.remove(Config.BACKUP_PATH)
                    print_info("Progreso anterior descartado")
        except Exception as e:
            self.get_logger().warn(f"Error cargando progreso: {e}")

    def save_config(self):
        """Guardar configuración final con validaciones"""
        cprint("\n💾 Guardando configuración...", Color.CYAN)
        
        # Calcular affine
        A, rmse, inl = estimate_affine2d(self.cam_xy_mm, self.rob_xy_mm)
        
        if A is None:
            print_error("No se pudo calcular la matriz affine")
            return False
        
        # Validar affine
        is_valid, msg = validate_affine(A)
        if not is_valid:
            print_error(f"Matriz affine inválida: {msg}")
            return False
        
        # Crear configuración
        cfg = {
            "status": "complete",
            "method": "manual_tcp_alignment_v2",
            "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
            "calibrated_tags": self.calibrated_tags,
            "z_trabajo_mm": self.z_trabajo,
            "samples_belt": {
                "cam_xy_mm": self.cam_xy_mm,
                "rob_xy_mm": self.rob_xy_mm
            },
            "affine_belt_2x3": A.tolist(),
            "metrics": {
                "belt_rmse_mm": rmse if rmse is not None else 0.0,
                "belt_inliers": inl,
                "belt_points": len(self.cam_xy_mm)
            }
        }
        
        try:
            # Crear backup del archivo anterior si existe
            if os.path.exists(Config.CONFIG_PATH):
                backup_name = Config.CONFIG_PATH.replace('.json', '_prev.json')
                os.rename(Config.CONFIG_PATH, backup_name)
                print_info(f"Backup anterior: {backup_name}")
            
            # Guardar nuevo archivo
            with open(Config.CONFIG_PATH, "w") as f:
                json.dump(cfg, f, indent=4)
            
            print_success(f"Configuración guardada: {Config.CONFIG_PATH}")
            
            # Eliminar archivo de progreso
            if os.path.exists(Config.BACKUP_PATH):
                os.remove(Config.BACKUP_PATH)
            
            return True
            
        except Exception as e:
            print_error(f"Error guardando archivo: {e}")
            return False

    # --------------------------------------------------------
    # CALIBRAR UN TAG
    # --------------------------------------------------------
    def calibrate_one_tag(self, tag_id):
        """Calibrar un tag individual"""
        cprint("\n" + "="*60, Color.MAGENTA)
        cprint(f"CALIBRANDO TAG {tag_id}", Color.MAGENTA, bold=True)
        cprint("="*60, Color.MAGENTA)
        
        # Verificar si ya está calibrado
        if tag_id in self.calibrated_tags:
            cprint(f"   ℹ️ Tag {tag_id} ya fue calibrado", Color.CYAN)
            resp = input("   ¿Recalibrar? (s/n): ").strip().lower()
            if resp != 's':
                return True
            else:
                # Eliminar datos anteriores de este tag
                idx = self.calibrated_tags.index(tag_id)
                self.calibrated_tags.pop(idx)
                self.cam_xy_mm.pop(idx)
                self.rob_xy_mm.pop(idx)
        
        # Procesar callbacks antes de verificar
        rclpy.spin_once(self, timeout_sec=0.1)
        
        # Verificar visibilidad del tag
        if self.get_tag(tag_id) is None:
            print_warning(f"Tag {tag_id} no visible actualmente")
            cprint("   Opciones:", Color.CYAN)
            cprint("   [e] Esperar a que sea visible", Color.CYAN)
            cprint("   [s] Saltar este tag", Color.CYAN)
            cprint("   [q] Salir", Color.CYAN)
            
            resp = input("   Opción: ").strip().lower()
            if resp == 'q':
                return False
            elif resp == 's':
                return True
            elif resp == 'e':
                cprint("   Esperando tag...", Color.YELLOW)
                t0 = time.time()
                while time.time() - t0 < 30.0:
                    rclpy.spin_once(self, timeout_sec=0.1)  # <-- IMPORTANTE
                    if self.get_tag(tag_id):
                        print_success(f"Tag {tag_id} detectado")
                        break
                else:
                    print_error("Timeout esperando tag")
                    return True  # Saltar
            else:
                return True  # Saltar
        
        # Capturar posición del tag
        target_xyz = None
        for attempt in range(Config.MAX_RETRIES):
            target_xyz = self.capture_tag_position(tag_id)
            if target_xyz is not None:
                break
            if attempt < Config.MAX_RETRIES - 1:
                print_warning(f"Reintentando captura ({attempt + 2}/{Config.MAX_RETRIES})...")
                time.sleep(Config.RETRY_DELAY)
        
        if target_xyz is None:
            print_error(f"No se pudo capturar posición del tag {tag_id}")
            resp = input("   ¿Saltar este tag? (s/n): ").strip().lower()
            return resp == 's'
        
        target_xy_mm = (target_xyz[0] * 1000, target_xyz[1] * 1000)
        
        # Instrucciones para alineación
        cprint(f"\n📌 ALINEACIÓN MANUAL", Color.YELLOW, bold=True)
        cprint(f"   Mueve el TCP del robot al centro del tag {tag_id}", Color.YELLOW)
        cprint(f"   Alinea 'a ojo' lo mejor posible", Color.YELLOW)
        cprint(f"\n   Comandos:", Color.CYAN)
        cprint(f"     ESPACIO = Capturar punto actual", Color.CYAN)
        cprint(f"     R = Recapturar posición del tag", Color.CYAN)
        cprint(f"     S = Saltar este tag", Color.CYAN)
        cprint(f"     Q = Salir y guardar progreso", Color.CYAN)
        
        if not self.keyboard.start():
            # Fallback si no funciona el teclado
            print_warning("Modo teclado no disponible, usando input()")
            return self._calibrate_tag_input_mode(tag_id, target_xy_mm)
        
        try:
            while self.running:
                # Procesar callbacks de ROS2
                rclpy.spin_once(self, timeout_sec=0.01)  # <-- IMPORTANTE
                
                key = self.keyboard.get_key()
                
                if key == ' ':  # ESPACIO - Capturar
                    pose = self.get_pose_safe()
                    if pose:
                        self.cam_xy_mm.append([target_xy_mm[0], target_xy_mm[1]])
                        self.rob_xy_mm.append([pose[0], pose[1]])
                        self.calibrated_tags.append(tag_id)
                        
                        cprint(f"\n   ✅ PUNTO CAPTURADO", Color.GREEN, bold=True)
                        cprint(f"      Cámara (tag): ({target_xy_mm[0]:+.1f}, {target_xy_mm[1]:+.1f}) mm", Color.GREEN)
                        cprint(f"      Robot (TCP):  ({pose[0]:+.1f}, {pose[1]:+.1f}) mm", Color.GREEN)
                        
                        # Guardar progreso automáticamente
                        self.save_progress()
                        cprint(f"      💾 Progreso guardado ({len(self.cam_xy_mm)} puntos)", Color.BLUE)
                        
                        self.keyboard.stop()
                        return True
                    else:
                        print_error("No se pudo leer pose del robot")
                
                elif key == 'r':
                    cprint("\n   🔄 Recapturando posición del tag...", Color.CYAN)
                    self.keyboard.stop()
                    new_target = self.capture_tag_position(tag_id)
                    if new_target is not None:
                        target_xyz = new_target
                        target_xy_mm = (target_xyz[0] * 1000, target_xyz[1] * 1000)
                    self.keyboard.start()
                    cprint(f"\n   Comandos: ESPACIO=capturar, R=recapturar, S=saltar, Q=salir", Color.CYAN)
                
                elif key == 's':
                    cprint(f"\n   ⏭️ Saltando tag {tag_id}", Color.YELLOW)
                    self.keyboard.stop()
                    return True
                
                elif key == 'q':
                    cprint("\n   🛑 Guardando progreso y saliendo...", Color.YELLOW)
                    self.save_progress()
                    self.running = False
                    self.keyboard.stop()
                    return False
                
                time.sleep(0.03)
        
        except Exception as e:
            print_error(f"Error durante calibración: {e}")
            self.keyboard.stop()
            return False
        
        finally:
            self.keyboard.stop()
        
        return True

    def _calibrate_tag_input_mode(self, tag_id, target_xy_mm):
        """Modo alternativo usando input() en lugar de teclado no bloqueante"""
        while True:
            cmd = input("\n   Comando (espacio/r/s/q): ").strip().lower()
            
            if cmd in ['', ' ', 'espacio']:
                pose = self.get_pose_safe()
                if pose:
                    self.cam_xy_mm.append([target_xy_mm[0], target_xy_mm[1]])
                    self.rob_xy_mm.append([pose[0], pose[1]])
                    self.calibrated_tags.append(tag_id)
                    
                    cprint(f"\n   ✅ PUNTO CAPTURADO", Color.GREEN, bold=True)
                    self.save_progress()
                    return True
                else:
                    print_error("No se pudo leer pose")
            
            elif cmd == 'r':
                target_xyz = self.capture_tag_position(tag_id)
                if target_xyz:
                    target_xy_mm = (target_xyz[0] * 1000, target_xyz[1] * 1000)
            
            elif cmd == 's':
                return True
            
            elif cmd == 'q':
                self.save_progress()
                self.running = False
                return False

    # --------------------------------------------------------
    # FLUJO PRINCIPAL
    # --------------------------------------------------------
    def run_calibration_safe(self):
        """Ejecutar calibración con manejo de excepciones"""
        try:
            self.run_calibration()
        except KeyboardInterrupt:
            cprint("\n\n⚠️ Interrumpido por usuario", Color.YELLOW)
            self.save_progress()
        except Exception as e:
            print_error(f"Error inesperado: {e}")
            traceback.print_exc()
            self.save_progress()
            cprint("\n   💾 Progreso guardado antes del error", Color.BLUE)

    def run_calibration(self):
        """Flujo principal de calibración"""
        time.sleep(0.5)
        
        cprint("\n" + "="*60, Color.CYAN, bold=True)
        cprint("   CALIBRACIÓN MANUAL (SIN TAG99)", Color.CYAN, bold=True)
        cprint("   Tags: 10, 11, 12, 13", Color.CYAN, bold=True)
        cprint("="*60, Color.CYAN, bold=True)
        
        cprint("\n📋 INSTRUCCIONES:", Color.YELLOW, bold=True)
        cprint("   1. Para cada tag, mueve el TCP del robot al centro del tag", Color.YELLOW)
        cprint("   2. Alinea 'a ojo' lo mejor posible", Color.YELLOW)
        cprint("   3. Presiona ESPACIO para capturar el punto", Color.YELLOW)
        cprint("   4. Al final, define la Z de trabajo segura", Color.YELLOW)
        
        # Mostrar estado actual
        if len(self.cam_xy_mm) > 0:
            cprint(f"\n📊 Estado actual:", Color.CYAN)
            cprint(f"   Puntos capturados: {len(self.cam_xy_mm)}", Color.CYAN)
            cprint(f"   Tags calibrados: {self.calibrated_tags}", Color.CYAN)
        
        # Mostrar tags visibles
        rclpy.spin_once(self, timeout_sec=0.1)
        visible = self.get_visible_tags()
        cprint(f"\n👁️ Tags visibles ahora: {visible if visible else 'ninguno'}", Color.CYAN)
        
        # Tags pendientes
        pending = [t for t in Config.TAGS_BELT if t not in self.calibrated_tags]
        if pending:
            cprint(f"📝 Tags pendientes: {pending}", Color.CYAN)
        
        input("\n   Presiona ENTER para comenzar...")
        
        # Calibrar cada tag pendiente
        for tag_id in Config.TAGS_BELT:
            if not self.running:
                break
            if not self.calibrate_one_tag(tag_id):
                break
        
        # Verificar puntos mínimos
        if len(self.cam_xy_mm) < 3:
            print_error(
                f"Solo hay {len(self.cam_xy_mm)} puntos (mínimo 3)",
                "Calibra al menos 3 tags para continuar"
            )
            self.save_progress()
            return
        
        # Definir Z de trabajo
        if self.running:
            cprint("\n" + "="*60, Color.YELLOW)
            cprint("DEFINIR Z DE TRABAJO SEGURA", Color.YELLOW, bold=True)
            cprint("="*60, Color.YELLOW)
            
            cprint("\n   Mueve el robot a la altura de trabajo segura.", Color.YELLOW)
            cprint("   Esta Z se usará para TODOS los movimientos.", Color.YELLOW)
            cprint("\n   ⚠️ IMPORTANTE: Elige una altura donde NO haya colisiones", Color.RED)
            
            input("\n   Presiona ENTER cuando esté en posición...")
            
            pose = self.get_pose_safe()
            if pose:
                self.z_trabajo = pose[2]
                cprint(f"\n   ✅ Z_TRABAJO = {self.z_trabajo:.2f} mm", Color.GREEN, bold=True)
            else:
                print_error("No se pudo leer la pose")
                self.z_trabajo = 200.0  # Valor por defecto
                cprint(f"   ⚠️ Usando valor por defecto: {self.z_trabajo} mm", Color.YELLOW)
        
        # Guardar configuración final
        if self.running and len(self.cam_xy_mm) >= 3:
            if self.save_config():
                # Mostrar resumen
                cprint("\n" + "="*60, Color.GREEN, bold=True)
                cprint("   ✅ CALIBRACIÓN COMPLETADA", Color.GREEN, bold=True)
                cprint("="*60, Color.GREEN, bold=True)
                
                cprint(f"\n   📊 Resumen:", Color.CYAN)
                cprint(f"      Puntos capturados: {len(self.cam_xy_mm)}", Color.CYAN)
                cprint(f"      Tags: {self.calibrated_tags}", Color.CYAN)
                cprint(f"      Z trabajo: {self.z_trabajo:.2f} mm", Color.CYAN)
                
                # Cargar y mostrar métricas
                try:
                    cfg = json.load(open(Config.CONFIG_PATH))
                    rmse = cfg["metrics"]["belt_rmse_mm"]
                    cprint(f"      RMSE: {rmse:.2f} mm", Color.CYAN)
                    
                    if rmse <= 3.0:
                        cprint("\n   🎉 ¡Calibración EXCELENTE!", Color.GREEN, bold=True)
                    elif rmse <= 5.0:
                        cprint("\n   👍 Calibración BUENA", Color.GREEN)
                    elif rmse <= 10.0:
                        cprint("\n   ⚠️ Calibración aceptable", Color.YELLOW)
                    else:
                        cprint("\n   ❌ Calibración con errores altos", Color.RED)
                        cprint("      Considera recalibrar algunos puntos", Color.YELLOW)
                except Exception:
                    pass
                
                cprint(f"\n   📁 Archivo: {Config.CONFIG_PATH}", Color.BLUE)
            else:
                print_error("No se pudo guardar la configuración")
        
        cprint("\n" + "="*60 + "\n", Color.CYAN)

    # --------------------------------------------------------
    # CLEANUP
    # --------------------------------------------------------
    def destroy_node(self):
        """Limpieza al cerrar"""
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
        node = CalibrationNodeRobust()
        rclpy.spin(node)
    except KeyboardInterrupt:
        cprint("\n\n⚠️ Interrumpido por usuario", Color.YELLOW)
    except Exception as e:
        cprint(f"\n❌ Error fatal: {e}", Color.RED)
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
