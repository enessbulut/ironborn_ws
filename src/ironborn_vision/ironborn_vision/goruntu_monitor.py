#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
goruntu_monitor.py — İronBorn Simülasyon Görüntü İzleme Node'u

Simülasyon sırasında IDA kameralarını ayrı OpenCV pencerelerinde gösterir:
  - Pencere 1: Duba Tespiti (işlenmiş, turuncu/sarı annotated)
  - Pencere 2: İHA Kamera (plaka renk tespiti annotated)
  - Pencere 3: Ham Kamera (/ironborn/camera/image_raw)
  - Pencere 4: Hedef Angajman (Parkur-3, varsa)

Kullanım:
  ros2 run ironborn_vision goruntu_monitor
  ros2 run ironborn_vision goruntu_monitor --ros-args -p show_raw:=false
  ros2 launch ironborn_vision monitor.launch.py
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float32
from cv_bridge import CvBridge, CvBridgeError
import json
import time


# ─── Layout sabitleri ────────────────────────────────────────────────────────
_WIN_DUBA    = 'IDA Kamera — Duba Tespiti'
_WIN_IHA     = 'IHA Kamera — Renk Tespiti'
_WIN_RAW     = 'Ham Kamera (/camera/image_raw)'
_WIN_HEDEF   = 'Parkur-3 — Hedef Angajman'

_FONT  = cv2.FONT_HERSHEY_SIMPLEX
_GREEN = (0, 255, 0)
_RED   = (0, 0, 255)
_CYAN  = (255, 255, 0)
_WHITE = (255, 255, 255)
_GRAY  = (120, 120, 120)


class GorunteMonitor(Node):
    """
    Simülasyon kamera akışlarını OpenCV pencerelerinde gerçek zamanlı gösterir.
    SLAM haritası için RViz2'yi ayrıca açın (monitor.launch.py ile otomatik açılır).
    """

    def __init__(self):
        super().__init__('goruntu_monitor')

        # ── Parametreler ─────────────────────────────────────────────────────
        self.declare_parameter('show_raw',   True)   # Ham kamera penceresi
        self.declare_parameter('show_hedef', True)   # Hedef angajman penceresi
        self.declare_parameter('scale',      0.85)   # Pencere boyut oranı

        self._show_raw   = self.get_parameter('show_raw').value
        self._show_hedef = self.get_parameter('show_hedef').value
        self._scale      = float(self.get_parameter('scale').value)

        self._bridge = CvBridge()

        # ── Frame bufferları ─────────────────────────────────────────────────
        self._frame_duba:  np.ndarray | None = None
        self._frame_iha:   np.ndarray | None = None
        self._frame_raw:   np.ndarray | None = None
        self._frame_hedef: np.ndarray | None = None

        # FPS takibi
        self._fps_duba  = self._fps_iha = self._fps_raw = self._fps_hedef = 0.0
        self._t_duba    = self._t_iha   = self._t_raw   = self._t_hedef   = time.time()

        # ── QoS ─────────────────────────────────────────────────────────────
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=2,
        )

        # ── Subscriptions ────────────────────────────────────────────────────
        # Duba tespiti annotated görüntü
        self.create_subscription(
            Image, '/ironborn/duba/goruntu',
            self._cb_duba, qos
        )

        # IHA renk tespiti görüntüsü
        self.create_subscription(
            Image, '/ironborn/camera2/image_raw',
            self._cb_iha, qos
        )

        # Ham kamera
        if self._show_raw:
            self.create_subscription(
                Image, '/ironborn/camera/image_raw',
                self._cb_raw, qos
            )

        # Hedef angajman annotated görüntü
        if self._show_hedef:
            self.create_subscription(
                Image, '/ironborn/hedef/goruntu',
                self._cb_hedef, qos
            )

        # ── Pencere konumları ────────────────────────────────────────────────
        self._pencereleri_ayarla()

        # ── Güncelleme timer'ı (30 Hz) ───────────────────────────────────────
        self.create_timer(1.0 / 30.0, self._guncelle)

        self.get_logger().info(
            '🎥 Görüntü Monitor başlatıldı\n'
            f'   Duba    : /ironborn/duba/goruntu\n'
            f'   IHA     : /ironborn/camera2/image_raw\n'
            f'   Ham     : /ironborn/camera/image_raw  (show_raw={self._show_raw})\n'
            f'   Hedef   : /ironborn/hedef/goruntu     (show_hedef={self._show_hedef})\n'
            '   SLAM Haritası → RViz2 (ayrı pencere)'
        )

    # ════════════════════════════════════════════════════════════════════════
    # Pencere düzeni
    # ════════════════════════════════════════════════════════════════════════

    def _pencereleri_ayarla(self):
        """Pencereleri ekranın köşelerine yerleştir."""
        cv2.namedWindow(_WIN_DUBA,  cv2.WINDOW_NORMAL)
        cv2.namedWindow(_WIN_IHA,   cv2.WINDOW_NORMAL)
        cv2.moveWindow(_WIN_DUBA,   0,    0)    # Sol üst
        cv2.moveWindow(_WIN_IHA,    680,  0)    # Sağ üst

        if self._show_raw:
            cv2.namedWindow(_WIN_RAW, cv2.WINDOW_NORMAL)
            cv2.moveWindow(_WIN_RAW,  0,    420)  # Sol alt

        if self._show_hedef:
            cv2.namedWindow(_WIN_HEDEF, cv2.WINDOW_NORMAL)
            cv2.moveWindow(_WIN_HEDEF,  680,  420)  # Sağ alt

    # ════════════════════════════════════════════════════════════════════════
    # Callback'ler
    # ════════════════════════════════════════════════════════════════════════

    def _img_to_frame(self, msg: Image) -> np.ndarray | None:
        try:
            return self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().debug(f'CvBridge: {e}')
            return None

    def _fps_guncelle(self, attr_t: str, attr_fps: str) -> float:
        now = time.time()
        t = getattr(self, attr_t)
        dt = now - t
        fps = 1.0 / dt if dt > 0 else 0.0
        setattr(self, attr_t,   now)
        setattr(self, attr_fps, fps)
        return fps

    def _cb_duba(self, msg: Image):
        self._frame_duba = self._img_to_frame(msg)
        self._fps_guncelle('_t_duba', '_fps_duba')

    def _cb_iha(self, msg: Image):
        self._frame_iha = self._img_to_frame(msg)
        self._fps_guncelle('_t_iha', '_fps_iha')

    def _cb_raw(self, msg: Image):
        self._frame_raw = self._img_to_frame(msg)
        self._fps_guncelle('_t_raw', '_fps_raw')

    def _cb_hedef(self, msg: Image):
        self._frame_hedef = self._img_to_frame(msg)
        self._fps_guncelle('_t_hedef', '_fps_hedef')

    # ════════════════════════════════════════════════════════════════════════
    # Overlay & Göster
    # ════════════════════════════════════════════════════════════════════════

    def _overlay_ekle(self, frame: np.ndarray, baslik: str, fps: float) -> np.ndarray:
        """Başlık ve FPS overlay ekler."""
        out = frame.copy()
        # Yarı saydam banner
        overlay = out.copy()
        cv2.rectangle(overlay, (0, 0), (out.shape[1], 30), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.5, out, 0.5, 0, out)
        cv2.putText(out, baslik, (8, 20), _FONT, 0.55, _CYAN, 1, cv2.LINE_AA)
        fps_str = f'FPS: {fps:.1f}'
        tw = cv2.getTextSize(fps_str, _FONT, 0.5, 1)[0][0]
        cv2.putText(out, fps_str, (out.shape[1] - tw - 8, 20),
                    _FONT, 0.5, _GREEN, 1, cv2.LINE_AA)
        return out

    def _bekle_frame(self, baslik: str, boyut=(640, 480)) -> np.ndarray:
        """Topic henüz gelmemişse placeholder görüntü üretir."""
        ph = np.zeros((boyut[1], boyut[0], 3), dtype=np.uint8)
        ph[:] = (30, 30, 30)
        msg = 'Topic bekleniyor...'
        tw = cv2.getTextSize(msg, _FONT, 0.6, 1)[0][0]
        cv2.putText(ph, baslik, (10, 30), _FONT, 0.55, _CYAN, 1)
        cv2.putText(ph, msg, ((boyut[0] - tw) // 2, boyut[1] // 2),
                    _FONT, 0.6, _GRAY, 1)
        return ph

    def _resize(self, frame: np.ndarray) -> np.ndarray:
        if self._scale == 1.0:
            return frame
        h, w = frame.shape[:2]
        return cv2.resize(frame, (int(w * self._scale), int(h * self._scale)))

    def _guncelle(self):
        """30 Hz güncelleme döngüsü — tüm pencereleri yeniler."""

        # 1. Duba Tespiti
        if self._frame_duba is not None:
            f = self._overlay_ekle(self._frame_duba, _WIN_DUBA, self._fps_duba)
        else:
            f = self._bekle_frame(_WIN_DUBA)
        cv2.imshow(_WIN_DUBA, self._resize(f))

        # 2. İHA Kamera
        if self._frame_iha is not None:
            f2 = self._overlay_ekle(self._frame_iha, _WIN_IHA, self._fps_iha)
        else:
            f2 = self._bekle_frame(_WIN_IHA)
        cv2.imshow(_WIN_IHA, self._resize(f2))

        # 3. Ham Kamera
        if self._show_raw:
            if self._frame_raw is not None:
                f3 = self._overlay_ekle(self._frame_raw, _WIN_RAW, self._fps_raw)
            else:
                f3 = self._bekle_frame(_WIN_RAW)
            cv2.imshow(_WIN_RAW, self._resize(f3))

        # 4. Hedef Angajman
        if self._show_hedef:
            if self._frame_hedef is not None:
                f4 = self._overlay_ekle(self._frame_hedef, _WIN_HEDEF, self._fps_hedef)
            else:
                f4 = self._bekle_frame(_WIN_HEDEF)
            cv2.imshow(_WIN_HEDEF, self._resize(f4))

        # 'q' veya ESC → node'u durdur
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            self.get_logger().info("Görüntü monitor kapatılıyor (q/ESC)")
            cv2.destroyAllWindows()
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = GorunteMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
