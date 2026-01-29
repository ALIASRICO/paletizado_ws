#!/usr/bin/env python3
"""
vision_camara (estable y simple)
- RealSense + filtros de profundidad
- AprilTags (pupil_apriltags)
- Publica /vision/tags_detected con:
    id, centro (u,v), 3D (x,y,z) del centro, y esquinas (u,v) TL,TR,BR,BL
- Publica /vision/camera_info con intrínsecos (NECESARIO PARA CALIBRACIÓN)
- Muestra ventana OpenCV
- NO usa cv_bridge (evita conflicto NumPy2 vs cv_bridge)
"""

import rclpy
from rclpy.node import Node
import pyrealsense2 as rs
import numpy as np
import cv2
from pupil_apriltags import Detector
from collections import deque

from paletizado_interfaces.msg import TagDetection, TagArray
from sensor_msgs.msg import CameraInfo  # <-- AGREGADO


class VisionNode(Node):

    def __init__(self):
        super().__init__('vision_node')
        self.get_logger().info('Iniciando cámara (sin cv_bridge)...')

        # Config
        self.WIDTH = 640
        self.HEIGHT = 480
        self.MIN_DEPTH = 0.1
        self.MAX_DEPTH = 16.0

        self.HISTORY_SIZE = 10
        self.tag_history = {}
        self.MOVEMENT_THRESHOLD = 0.05

        # RealSense
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.config.enable_stream(rs.stream.depth, self.WIDTH, self.HEIGHT, rs.format.z16, 30)
        self.config.enable_stream(rs.stream.color, self.WIDTH, self.HEIGHT, rs.format.bgr8, 30)

        # Filtros (los que venían funcionando)
        self.spatial_filter = rs.spatial_filter()
        self.spatial_filter.set_option(rs.option.filter_magnitude, 2)
        self.spatial_filter.set_option(rs.option.filter_smooth_alpha, 0.5)
        self.spatial_filter.set_option(rs.option.filter_smooth_delta, 20)
        self.spatial_filter.set_option(rs.option.holes_fill, 2)

        self.temporal_filter = rs.temporal_filter()
        self.temporal_filter.set_option(rs.option.filter_smooth_alpha, 0.3)
        self.temporal_filter.set_option(rs.option.filter_smooth_delta, 40)

        self.hole_filling_filter = rs.hole_filling_filter()
        self.hole_filling_filter.set_option(rs.option.holes_fill, 2)

        self.align = rs.align(rs.stream.color)

        # Iniciar cámara
        try:
            self.profile = self.pipeline.start(self.config)

            depth_sensor = self.profile.get_device().first_depth_sensor()
            try:
                if depth_sensor.supports(rs.option.visual_preset):
                    depth_sensor.set_option(rs.option.visual_preset, 4)
            except Exception:
                pass

            try:
                if depth_sensor.supports(rs.option.laser_power):
                    max_laser = depth_sensor.get_option_range(rs.option.laser_power).max
                    depth_sensor.set_option(rs.option.laser_power, max_laser)
            except Exception:
                pass

            self.get_logger().info('✅ Cámara iniciada')
        except Exception as e:
            self.get_logger().error(f'❌ Error cámara: {e}')
            raise

        # Warmup
        for _ in range(60):
            frames = self.pipeline.wait_for_frames()
            aligned = self.align.process(frames)
            depth = aligned.get_depth_frame()
            if depth:
                _ = self.apply_filters(depth)

        # Intrínsecos (color)
        frames = self.pipeline.wait_for_frames()
        aligned = self.align.process(frames)
        color_frame = aligned.get_color_frame()
        self.intrinsics = color_frame.profile.as_video_stream_profile().intrinsics

        # AprilTags
        self.detector = Detector(
            families='tag36h11',
            nthreads=4,
            quad_decimate=1.0,
            quad_sigma=0.0,
            refine_edges=True,
            decode_sharpening=0.25
        )

        # Publisher tags
        self.tags_publisher = self.create_publisher(TagArray, '/vision/tags_detected', 10)
        
        # Publisher camera_info <-- AGREGADO
        self.camera_info_publisher = self.create_publisher(CameraInfo, '/vision/camera_info', 10)

        # Ventana
        self.window_name = 'Camara'
        cv2.namedWindow(self.window_name, cv2.WINDOW_AUTOSIZE)

        self.timer = self.create_timer(0.033, self.loop)
        self.running = True

        self.get_logger().info('🚀 vision_camara listo (publica /vision/tags_detected y /vision/camera_info)')

    def apply_filters(self, depth_frame):
        filtered = depth_frame
        filtered = self.spatial_filter.process(filtered)
        filtered = self.temporal_filter.process(filtered)
        filtered = self.hole_filling_filter.process(filtered)
        return filtered

    def publish_camera_info(self):
        """Publica los intrínsecos de la cámara - NECESARIO PARA CALIBRACIÓN"""
        msg = CameraInfo()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        msg.width = self.WIDTH
        msg.height = self.HEIGHT
        
        # Matriz K (intrínsecos) - 3x3 aplanada
        msg.k = [
            float(self.intrinsics.fx), 0.0, float(self.intrinsics.ppx),
            0.0, float(self.intrinsics.fy), float(self.intrinsics.ppy),
            0.0, 0.0, 1.0
        ]
        
        # Matriz P (proyección) - para cámara monocular es similar a K
        msg.p = [
            float(self.intrinsics.fx), 0.0, float(self.intrinsics.ppx), 0.0,
            0.0, float(self.intrinsics.fy), float(self.intrinsics.ppy), 0.0,
            0.0, 0.0, 1.0, 0.0
        ]
        
        # Matriz R (rotación) - identidad
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        
        # Distorsión (RealSense ya viene rectificada, pero incluimos los coeficientes)
        msg.distortion_model = 'plumb_bob'
        msg.d = [float(c) for c in self.intrinsics.coeffs]
        
        self.camera_info_publisher.publish(msg)

    def get_depth_at_point(self, depth_frame, raw_depth_frame, cx, cy):
        cx = max(5, min(cx, self.WIDTH - 6))
        cy = max(5, min(cy, self.HEIGHT - 6))

        depths = []
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                try:
                    d = depth_frame.get_distance(cx + dx, cy + dy)
                    if self.MIN_DEPTH < d < self.MAX_DEPTH:
                        depths.append(d)
                except Exception:
                    pass

        if len(depths) >= 3:
            return float(np.median(depths))

        if raw_depth_frame:
            depths = []
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    try:
                        d = raw_depth_frame.get_distance(cx + dx, cy + dy)
                        if self.MIN_DEPTH < d < self.MAX_DEPTH:
                            depths.append(d)
                    except Exception:
                        pass
            if len(depths) >= 3:
                return float(np.median(depths))

        return 0.0

    def get_stable_position(self, tag_id, x, y, z, u, v):
        if tag_id not in self.tag_history:
            self.tag_history[tag_id] = deque(maxlen=self.HISTORY_SIZE)

        history = self.tag_history[tag_id]

        if len(history) > 0:
            last_x, last_y, last_z, _, _ = history[-1]
            dist = np.sqrt((x - last_x) ** 2 + (y - last_y) ** 2 + (z - last_z) ** 2)
            if dist > self.MOVEMENT_THRESHOLD:
                history.clear()

        history.append((x, y, z, u, v))

        if len(history) < 3:
            return x, y, z, u, v, False

        arr = np.array(list(history))
        stable_x = float(np.median(arr[:, 0]))
        stable_y = float(np.median(arr[:, 1]))
        stable_z = float(np.median(arr[:, 2]))
        stable_u = float(np.median(arr[:, 3]))
        stable_v = float(np.median(arr[:, 4]))
        is_stable = len(history) >= 5

        return stable_x, stable_y, stable_z, stable_u, stable_v, is_stable

    def loop(self):
        if not self.running:
            return

        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=1000)
            aligned = self.align.process(frames)
            depth_frame = aligned.get_depth_frame()
            color_frame = aligned.get_color_frame()

            if not depth_frame or not color_frame:
                return

            raw_depth = depth_frame.as_depth_frame()
            depth_filtered = self.apply_filters(depth_frame)
            depth_for_query = depth_filtered.as_depth_frame()

            color_img = np.asanyarray(color_frame.get_data())
            gray_img = cv2.cvtColor(color_img, cv2.COLOR_BGR2GRAY)
            display = color_img.copy()

            detections = self.detector.detect(gray_img)

            msg = TagArray()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'camera'

            for det in detections:
                tag_id = int(det.tag_id)
                cx = int(det.center[0])
                cy = int(det.center[1])

                if not (0 <= cx < self.WIDTH and 0 <= cy < self.HEIGHT):
                    continue

                # corners float (4,2) en orden TL,TR,BR,BL
                corners = det.corners
                corners_u = [float(corners[i][0]) for i in range(4)]
                corners_v = [float(corners[i][1]) for i in range(4)]

                z = self.get_depth_at_point(depth_for_query, raw_depth, cx, cy)
                if z <= self.MIN_DEPTH or z > self.MAX_DEPTH:
                    # Dibujar sin Z
                    cv2.polylines(display, [det.corners.astype(int)], True, (128, 128, 128), 1)
                    cv2.putText(display, f'{tag_id} (sin Z)', (cx - 30, cy - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (128, 128, 128), 1)
                    continue

                pt = rs.rs2_deproject_pixel_to_point(self.intrinsics, [float(cx), float(cy)], float(z))
                x, y = float(pt[0]), float(pt[1])

                stable_x, stable_y, stable_z, stable_u, stable_v, is_stable = \
                    self.get_stable_position(tag_id, x, y, z, float(cx), float(cy))

                tag_msg = TagDetection()
                tag_msg.id = tag_id
                tag_msg.center_u = stable_u
                tag_msg.center_v = stable_v
                tag_msg.x = stable_x
                tag_msg.y = stable_y
                tag_msg.z = stable_z
                tag_msg.corners_u = corners_u
                tag_msg.corners_v = corners_v
                msg.detections.append(tag_msg)

                # Visual
                col = (255, 0, 255) if tag_id == 99 else (0, 255, 0)
                cv2.polylines(display, [det.corners.astype(int)], True, col, 2)
                cv2.circle(display, (cx, cy), 4, col, -1)
                cv2.putText(display, f'{tag_id}', (cx - 15, cy - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)

            self.tags_publisher.publish(msg)
            self.publish_camera_info()  # <-- AGREGADO: Publicar camera_info cada frame

            cv2.imshow(self.window_name, display)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                self.running = False
                self.timer.cancel()
                rclpy.shutdown()

        except Exception as e:
            self.get_logger().error(f'Error: {e}')

    def destroy_node(self):
        self.running = False
        cv2.destroyAllWindows()
        try:
            self.pipeline.stop()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VisionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
