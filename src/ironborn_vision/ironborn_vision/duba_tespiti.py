#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
duba_tespiti.py — IronBorn Duba Tespiti (Parkur-1 Turuncu, Parkur-2 Sarı RAL-1026)
TEKNOFEST 2026 İDA Yarışması — KTR §5.2 / §5.1 GİA Pipeline

Görüntü işleme pipeline:
  ADIM 1: Bilateral filtre   — gürültü bastırma, kenar koruma
  ADIM 2: CLAHE (LAB-L)      — lokal kontrast artırma
  ADIM 3: Renk sapması düzeltme — güneş/bulut koşullarına renk dengeleme
  ADIM 4: Gamma düzeltme     — dinamik parlaklık normalizasyonu
  ADIM 5: Su yansıması maskesi
  ADIM 6: Morfolojik açma-kapama + kontur analizi
  ADIM 7: /vision/debug_image — tüm tespitleri göster

Parkur-2: Sarı engel dubaları (RAL 1026 — parlak sarı)
  HSV maskeleme → morfolojik temizlik → kontur → piksel merkez + mesafe
  → /ironborn/duba/sari_engel (JSON)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge, CvBridgeError

import cv2
import numpy as np
import json
import time
import os
import yaml
import sys
from typing import List, Dict, Tuple, Any, Optional

from ironborn_vision.goruntu_utils import gamma_duzelme


class DubaTespiti(Node):
    def __init__(self):
        super().__init__('duba_tespiti_node')

        # ── Parametreler ──────────────────────────────────────────────────
        self.declare_parameter('scan_topic', '/ironborn/camera/image_raw')
        self.declare_parameter('mode', 'sim')
        self.declare_parameter('min_alan_kenar', 500)
        self.declare_parameter('min_alan_engel', 300)
        # DÜZELTME: front_camera (ironborn_usv/model.sdf) horizontal_fov=1.2 rad,
        # width=1280px — gerçek odak uzaklığı f=(1280/2)/tan(1.2/2)≈935.5px
        # (bkz. hedef_angajman.py'deki aynı düzeltme notu). Eski 500.0
        # varsayılanı mesafe tahminini sistematik olarak düşük gösteriyordu.
        self.declare_parameter('focal_length', 935.5)
        self.declare_parameter('sarsinti_esigi', 3.0)
        self.declare_parameter('display', False)
        self.declare_parameter('bilateral_d', 9)
        self.declare_parameter('bilateral_sigma', 75.0)
        # DÜZELTME (düşük Hz): kamera 1280x720 yayınlıyor; bilateral+CLAHE+
        # renk düzeltme+gamma+Farneback optik akış tam çözünürlükte 5Hz'in
        # altına düşüyor. GİA pipeline + tespit bu çalışma genişliğine
        # küçültülmüş karede yapılır (waypoint_navigasyon._GORUNTU_GEN=640
        # varsayımıyla da uyumlu hale gelir).
        self.declare_parameter('calisma_genislik', 640)

        self.scan_topic       = self.get_parameter('scan_topic').value
        self.mode             = self.get_parameter('mode').value
        self.min_alan_kenar   = self.get_parameter('min_alan_kenar').value
        self.min_alan_engel   = self.get_parameter('min_alan_engel').value
        self.focal_length     = self.get_parameter('focal_length').value
        self.sarsinti_esigi   = self.get_parameter('sarsinti_esigi').value
        self.display          = self.get_parameter('display').value
        self._bilateral_d     = self.get_parameter('bilateral_d').value
        self._bilateral_sigma = self.get_parameter('bilateral_sigma').value
        self._calisma_genislik = self.get_parameter('calisma_genislik').value

        self.calibrate_mode = '--calibrate' in sys.argv
        self.bridge = CvBridge()

        # ── Publisher'lar ─────────────────────────────────────────────────
        self.pub_turuncu_sol = self.create_publisher(String, '/ironborn/duba/turuncu_sol', 10)
        self.pub_turuncu_sag = self.create_publisher(String, '/ironborn/duba/turuncu_sag', 10)
        self.pub_sari_engel  = self.create_publisher(String, '/ironborn/duba/sari_engel',  10)
        self.pub_goruntu     = self.create_publisher(Image,  '/ironborn/duba/goruntu',     10)
        self.pub_debug       = self.create_publisher(Image,  '/vision/debug_image',        10)

        # ── Subscriber ────────────────────────────────────────────────────
        self.sub_kamera = self.create_subscription(
            Image, self.scan_topic, self.kamera_callback, 10)

        # ── Durum değişkenleri ────────────────────────────────────────────
        self.prev_gray: Optional[np.ndarray] = None
        self.prev_frame: Optional[np.ndarray] = None
        self.guvensiz = False
        self.video_writer = None
        self.kayit_klasoru = os.path.expanduser('~/ironborn_ws/recordings/')
        os.makedirs(self.kayit_klasoru, exist_ok=True)

        # ── HSV aralıkları ────────────────────────────────────────────────
        # RAL 1026: parlak sarı  H≈28–38 (geniş — işıkta kayma var)
        self.hsv_limits = {
            'sim': {
                'turuncu_lower': [10, 180, 120],
                'turuncu_upper': [18, 255, 255],
                'sari_lower':    [22, 180, 140],   # RAL 1026 parlak sarı
                'sari_upper':    [38, 255, 255],
            },
            'real': {
                'turuncu_lower': [8,  150, 100],
                'turuncu_upper': [20, 255, 255],
                'sari_lower':    [20, 130,  80],   # RAL 1026 gerçek ortam
                'sari_upper':    [40, 255, 255],
            },
        }

        self.config_yolu = os.path.expanduser('~/ironborn_ws/config/duba_config.yaml')
        self.hsv_ayarlarini_yukle()

        if self.calibrate_mode:
            self.get_logger().info('Kalibrasyon modunda başlatılıyor...')
            self.trackbar_olustur()

        self.get_logger().info(f"Duba Tespiti başlatıldı | mod={self.mode}")

    # ════════════════════════════════════════════════════════════════════════
    # GİA PIPELINE — Görüntü İyileştirme Algoritması (KTR §5.1)
    # ════════════════════════════════════════════════════════════════════════

    def gia_pipeline(self, frame: np.ndarray) -> np.ndarray:
        """
        KTR §5.1 GİA tam pipeline:
          1. Bilateral filtre   — kenar korumalı gürültü bastırma
          2. CLAHE (LAB-L)      — lokal kontrast artırma
          3. Renk sapması düzeltme
          4. Gamma düzeltme
          5. Güneş parlaması bastırma
        """
        # ADIM 1: Bilateral filtre (kenar koruyucu noise reduction)
        out = cv2.bilateralFilter(
            frame,
            self._bilateral_d,
            self._bilateral_sigma,
            self._bilateral_sigma,
        )

        # ADIM 2: CLAHE (LAB L kanalına)
        lab = cv2.cvtColor(out, cv2.COLOR_BGR2LAB)
        l_ch, a, b = cv2.split(lab)
        clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        cl = clahe.apply(l_ch)
        out = cv2.cvtColor(cv2.merge((cl, a, b)), cv2.COLOR_LAB2BGR)

        # ADIM 3: Renk sapması düzeltme (basit grey-world assumption)
        out = self._renk_sapmasi_duzelt(out)

        # ADIM 4: Gamma düzeltme
        out = gamma_duzelme(out)

        # ADIM 5: Güneş parlaması bastırma
        hsv = cv2.cvtColor(out, cv2.COLOR_BGR2HSV)
        h, s, v = cv2.split(hsv)
        parlak = v > 240
        s[parlak] = np.clip(s[parlak].astype(np.int32) - 60, 0, 255).astype(np.uint8)
        v[parlak] = np.clip(v[parlak].astype(np.int32) - 20, 0, 255).astype(np.uint8)
        out = cv2.cvtColor(cv2.merge((h, s, v)), cv2.COLOR_HSV2BGR)

        return out

    def _renk_sapmasi_duzelt(self, frame: np.ndarray) -> np.ndarray:
        """
        Basit grey-world renk dengesi: her kanalın ortalamasını global
        ortalamaya çekerek güneş ışığı/bulut renk sapmasını bastırır.
        """
        ortalama = np.mean(frame)
        b_ort, g_ort, r_ort = [np.mean(frame[:, :, i]) for i in range(3)]

        if b_ort < 1 or g_ort < 1 or r_ort < 1:
            return frame

        duzeltilmis = frame.copy().astype(np.float32)
        duzeltilmis[:, :, 0] = np.clip(duzeltilmis[:, :, 0] * (ortalama / b_ort), 0, 255)
        duzeltilmis[:, :, 1] = np.clip(duzeltilmis[:, :, 1] * (ortalama / g_ort), 0, 255)
        duzeltilmis[:, :, 2] = np.clip(duzeltilmis[:, :, 2] * (ortalama / r_ort), 0, 255)
        return duzeltilmis.astype(np.uint8)

    # ════════════════════════════════════════════════════════════════════════
    # DUBA TESPİT YÖNTEMLERİ
    # ════════════════════════════════════════════════════════════════════════

    def su_maskesi_uygula(self, frame: np.ndarray, hsv: np.ndarray) -> np.ndarray:
        """Su yüzeyi HSV maskeleme → duba tespitinden dışla."""
        lower_water = np.array([85, 40, 0])
        upper_water = np.array([130, 255, 255])
        water_mask = cv2.inRange(hsv, lower_water, upper_water)
        return cv2.bitwise_not(water_mask)

    def morfolojik_temizlik(self, mask: np.ndarray) -> np.ndarray:
        """Açma → gürültü sil, kapama → duba bütünlüğü sağla."""
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        return mask

    def duba_bul(
        self,
        mask: np.ndarray,
        min_alan: int,
        width: int,
        focal_length: Optional[float] = None,
    ) -> List[Dict[str, Any]]:
        """Kontur analizi: alan filtresi + piksel merkez + mesafe tahmini.

        focal_length: çağıran, tespiti çalışma çözünürlüğünde (küçültülmüş
        karede) yapıyorsa, mesafe hesabının doğru kalması için
        self.focal_length'i aynı ölçekle küçültüp geçirmelidir.
        """
        if focal_length is None:
            focal_length = self.focal_length
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dubalar = []
        for cnt in contours:
            alan = cv2.contourArea(cnt)
            if alan > min_alan:
                x, y, w, h = cv2.boundingRect(cnt)
                cx = x + w // 2
                cy = y + h // 2
                # Mesafe = focal_length × gerçek_çap / piksel_çap
                piksel_cap = max(w, h)
                mesafe = (focal_length * 0.30) / piksel_cap if piksel_cap > 0 else -1
                taraf = 'SOL' if cx < width // 2 else 'SAG'
                dubalar.append({
                    'cx':     int(cx),
                    'cy':     int(cy),
                    'alan':   int(alan),
                    'mesafe': float(mesafe),
                    'taraf':  taraf,
                    'bbox':   [int(x), int(y), int(w), int(h)],
                })
        return dubalar

    # ════════════════════════════════════════════════════════════════════════
    # GÖRÜNTÜ ÇİZİM VE KAYIT
    # ════════════════════════════════════════════════════════════════════════

    def goruntu_ciz(
        self,
        frame: np.ndarray,
        turuncu: List[Dict],
        sari: List[Dict],
    ) -> np.ndarray:
        annotated = frame.copy()

        for d in turuncu:
            x, y, w, h = d['bbox']
            cv2.rectangle(annotated, (x, y), (x+w, y+h), (0, 165, 255), 2)
            cv2.putText(annotated, f"KENAR {d['taraf']} {d['mesafe']:.1f}m",
                        (x, y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)
            cv2.circle(annotated, (d['cx'], d['cy']), 4, (0, 165, 255), -1)

        for d in sari:
            x, y, w, h = d['bbox']
            cv2.rectangle(annotated, (x, y), (x+w, y+h), (0, 255, 255), 2)
            cv2.putText(annotated, f"ENGEL {d['taraf']} {d['mesafe']:.1f}m",
                        (x, y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
            cv2.circle(annotated, (d['cx'], d['cy']), 4, (0, 255, 255), -1)

        durum_renk = (0, 0, 255) if self.guvensiz else (0, 255, 0)
        cv2.circle(annotated, (30, annotated.shape[0]-30), 10, durum_renk, -1)
        cv2.putText(annotated, 'KALITE',
                    (50, annotated.shape[0]-25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, durum_renk, 2)

        return annotated

    def video_kaydet(self, frame: np.ndarray, tespit_sayisi: int) -> None:
        if self.video_writer is None:
            ts  = int(time.time())
            # DÜZELTME (Şartname §4.2 Dosya 1): işlenmiş kamera verisi mp4
            # formatında teslim edilmeli — XVID/.avi şartnameye uymuyordu.
            yol = os.path.join(self.kayit_klasoru, f'duba_tespiti_{ts}.mp4')
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            self.video_writer = cv2.VideoWriter(yol, fourcc, 10.0, (640, 480))
            self.get_logger().info(f'Video kaydı başladı: {yol}')

        try:
            if self.video_writer and self.video_writer.isOpened():
                kayit = cv2.resize(frame, (640, 480))
                ts_str = f'{time.time():.2f}'
                cv2.putText(kayit, f'TS:{ts_str} TESPIT:{tespit_sayisi} MOD:{self.mode}',
                            (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
                self.video_writer.write(kayit)
        except Exception as e:
            self.get_logger().debug(f'Video yazım hatası (duba): {e}')

    def mesaj_olustur(self, dubalar: List[Dict]) -> String:
        msg = String()
        msg.data = json.dumps({
            'tespit':    len(dubalar) > 0,
            'adet':      len(dubalar),
            'dubalar':   dubalar,
            'timestamp': time.time(),
            'guvensiz':  self.guvensiz,
        })
        return msg

    # ════════════════════════════════════════════════════════════════════════
    # ANA KAMERA CALLBACK
    # ════════════════════════════════════════════════════════════════════════

    def kamera_callback(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'CvBridge Hatası: {e}')
            return

        height, width = frame.shape[:2]

        if self.calibrate_mode:
            self.trackbar_degerlerini_oku()
            key = cv2.waitKey(1) & 0xFF
            if key == ord('s'):
                self.hsv_ayarlarini_kaydet()

        # DÜZELTME (düşük Hz): ağır GİA pipeline + optik akış + morfoloji
        # kamera çözünürlüğünde (1280x720) 5Hz'in altına düşüyordu.
        # Tespit, calisma_genislik'e küçültülmüş karede yapılır; alan
        # eşiği ve odak uzaklığı aynı ölçekle küçültülerek tespit
        # hassasiyeti ve mesafe hesabı korunur.
        olcek = min(1.0, self._calisma_genislik / width) if width > 0 else 1.0
        if olcek < 1.0:
            frame_calis = cv2.resize(
                frame, (int(width * olcek), int(height * olcek)),
                interpolation=cv2.INTER_AREA,
            )
        else:
            frame_calis = frame
        work_h, work_w = frame_calis.shape[:2]

        # Titreme giderme
        frame_stab = self.titreme_giderme(frame_calis)

        # GİA pipeline (bilateral + CLAHE + renk düzeltme + gamma + parlama bastırma)
        frame_gia = self.gia_pipeline(frame_stab)

        hsv = cv2.cvtColor(frame_gia, cv2.COLOR_BGR2HSV)
        su_olmayan = self.su_maskesi_uygula(frame_gia, hsv)

        limits = self.hsv_limits[self.mode]

        # Turuncu (kenar) maskesi
        mask_tur = cv2.inRange(
            hsv,
            np.array(limits['turuncu_lower']),
            np.array(limits['turuncu_upper']),
        )
        mask_tur = cv2.bitwise_and(mask_tur, su_olmayan)
        mask_tur = self.morfolojik_temizlik(mask_tur)

        # Sarı RAL 1026 (engel) maskesi
        mask_sar = cv2.inRange(
            hsv,
            np.array(limits['sari_lower']),
            np.array(limits['sari_upper']),
        )
        mask_sar = cv2.bitwise_and(mask_sar, su_olmayan)
        mask_sar = self.morfolojik_temizlik(mask_sar)

        # Alan eşiği piksel²  → çalışma çözünürlüğünde olcek² ile küçülür
        olcek_alan = olcek * olcek
        focal_calis = self.focal_length * olcek
        turuncu_dubalar = self.duba_bul(
            mask_tur, self.min_alan_kenar * olcek_alan, work_w, focal_calis)
        sari_dubalar = self.duba_bul(
            mask_sar, self.min_alan_engel * olcek_alan, work_w, focal_calis)

        sol_list = [d for d in turuncu_dubalar if d['taraf'] == 'SOL']
        sag_list = [d for d in turuncu_dubalar if d['taraf'] == 'SAG']

        self.pub_turuncu_sol.publish(self.mesaj_olustur(sol_list))
        self.pub_turuncu_sag.publish(self.mesaj_olustur(sag_list))
        self.pub_sari_engel.publish(self.mesaj_olustur(sari_dubalar))

        annotated = self.goruntu_ciz(frame_calis, turuncu_dubalar, sari_dubalar)

        try:
            img_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
            img_msg.header = msg.header
            self.pub_goruntu.publish(img_msg)
            self.pub_debug.publish(img_msg)     # /vision/debug_image
        except CvBridgeError as e:
            self.get_logger().error(f'CvBridge Yayın Hatası: {e}')

        toplam = len(turuncu_dubalar) + len(sari_dubalar)
        self.video_kaydet(annotated, toplam)

        if self.display or self.calibrate_mode:
            cv2.imshow('Duba Tespiti - GİA', annotated)
            if self.calibrate_mode:
                cv2.imshow('Maske - Turuncu', mask_tur)
                cv2.imshow('Maske - Sari',    mask_sar)
            cv2.waitKey(1)

    # ════════════════════════════════════════════════════════════════════════
    # TITREME GİDERME
    # ════════════════════════════════════════════════════════════════════════

    def titreme_giderme(self, frame: np.ndarray) -> np.ndarray:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        islenmis = frame.copy()

        if self.prev_gray is not None and self.prev_frame is not None:
            flow = cv2.calcOpticalFlowFarneback(
                self.prev_gray, gray, None, 0.5, 3, 15, 3, 5, 1.2, 0)
            mag, _ = cv2.cartToPolar(flow[..., 0], flow[..., 1])
            if np.mean(mag) > self.sarsinti_esigi:
                self.guvensiz = True
                islenmis = cv2.addWeighted(self.prev_frame, 0.7, frame, 0.3, 0)
            else:
                self.guvensiz = False

        self.prev_gray  = gray
        self.prev_frame = islenmis
        return islenmis

    # ════════════════════════════════════════════════════════════════════════
    # KALİBRASYON
    # ════════════════════════════════════════════════════════════════════════

    def hsv_ayarlarini_yukle(self) -> None:
        if os.path.exists(self.config_yolu):
            try:
                with open(self.config_yolu, 'r') as f:
                    config = yaml.safe_load(f)
                    if config and self.mode in config:
                        self.hsv_limits[self.mode] = config[self.mode]
                self.get_logger().info("HSV ayarları YAML'dan yüklendi.")
            except Exception as e:
                self.get_logger().error(f'Config okuma hatası: {e}')

    def hsv_ayarlarini_kaydet(self) -> None:
        os.makedirs(os.path.dirname(self.config_yolu), exist_ok=True)
        config = {}
        if os.path.exists(self.config_yolu):
            with open(self.config_yolu, 'r') as f:
                config = yaml.safe_load(f) or {}
        config[self.mode] = self.hsv_limits[self.mode]
        with open(self.config_yolu, 'w') as f:
            yaml.dump(config, f)
        self.get_logger().info("HSV ayarları YAML'a kaydedildi.")

    def _bos_callback(self, val: int) -> None:
        pass

    def trackbar_olustur(self) -> None:
        cv2.namedWindow('Kalibrasyon_Turuncu', cv2.WINDOW_NORMAL)
        cv2.namedWindow('Kalibrasyon_Sari', cv2.WINDOW_NORMAL)
        limits = self.hsv_limits[self.mode]
        for win, prefix in [('Kalibrasyon_Turuncu', 'turuncu'),
                             ('Kalibrasyon_Sari',    'sari')]:
            cv2.createTrackbar('H_Min', win, limits[f'{prefix}_lower'][0], 179, self._bos_callback)
            cv2.createTrackbar('S_Min', win, limits[f'{prefix}_lower'][1], 255, self._bos_callback)
            cv2.createTrackbar('V_Min', win, limits[f'{prefix}_lower'][2], 255, self._bos_callback)
            cv2.createTrackbar('H_Max', win, limits[f'{prefix}_upper'][0], 179, self._bos_callback)
            cv2.createTrackbar('S_Max', win, limits[f'{prefix}_upper'][1], 255, self._bos_callback)
            cv2.createTrackbar('V_Max', win, limits[f'{prefix}_upper'][2], 255, self._bos_callback)

    def trackbar_degerlerini_oku(self) -> None:
        limits = self.hsv_limits[self.mode]
        for win, prefix in [('Kalibrasyon_Turuncu', 'turuncu'),
                             ('Kalibrasyon_Sari',    'sari')]:
            limits[f'{prefix}_lower'][0] = cv2.getTrackbarPos('H_Min', win)
            limits[f'{prefix}_lower'][1] = cv2.getTrackbarPos('S_Min', win)
            limits[f'{prefix}_lower'][2] = cv2.getTrackbarPos('V_Min', win)
            limits[f'{prefix}_upper'][0] = cv2.getTrackbarPos('H_Max', win)
            limits[f'{prefix}_upper'][1] = cv2.getTrackbarPos('S_Max', win)
            limits[f'{prefix}_upper'][2] = cv2.getTrackbarPos('V_Max', win)

    def destroy_node(self) -> None:
        if self.video_writer is not None:
            self.video_writer.release()
        cv2.destroyAllWindows()
        super().destroy_node()


# ─── Entry point ────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = DubaTespiti()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception) as e:
        if not isinstance(e, KeyboardInterrupt):
            import traceback; traceback.print_exc()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
