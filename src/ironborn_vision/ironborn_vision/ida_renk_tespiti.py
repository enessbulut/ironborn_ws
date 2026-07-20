#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
İHA Renk Takibi - Modüler ve Aralık (Range) Tabanlı Tespit

Bu sürümün amacı:
- Benzer renkleri aralıklara (bins) bölmek (quantize)
- Terminalde girilen `R,G,B` değerinin hangi aralığa ait olduğunu bulmak
- Eğer girilen R,G,B bir aralığa düşüyorsa, o aralıktaki renkteki nesneleri takip etmek

Kullanım:
  python ida_renk_tespiti.py 255,0,0          # tolerans=30, bins=4 (varsayılan)
  python ida_renk_tespiti.py 255,0,0 40 8     # tolerans=40, quantize bins=8

Not: Varsayılan davranış: renk aralığı (quantize bins) kullanılır.
"""

import sys
import re
import cv2
import numpy as np
from typing import Tuple, Optional, NamedTuple
from dataclasses import dataclass


@dataclass
class ColorRange:
    name: Optional[str]
    min_rgb: Tuple[int, int, int]
    max_rgb: Tuple[int, int, int]

    def contains(self, rgb: Tuple[int, int, int]) -> bool:
        r, g, b = rgb
        return (
            self.min_rgb[0] <= r <= self.max_rgb[0]
            and self.min_rgb[1] <= g <= self.max_rgb[1]
            and self.min_rgb[2] <= b <= self.max_rgb[2]
        )

    @staticmethod
    def from_center(center: Tuple[int, int, int], tol: int, name: Optional[str] = None) -> "ColorRange":
        min_rgb = tuple(max(0, c - tol) for c in center)
        max_rgb = tuple(min(255, c + tol) for c in center)
        return ColorRange(name=name, min_rgb=min_rgb, max_rgb=max_rgb)

    @staticmethod
    def from_quantized_bin(center: Tuple[int, int, int], levels: int, padding: int = 0, name: Optional[str] = None) -> "ColorRange":
        # Bölme büyüklüğü
        if levels <= 1:
            return ColorRange.from_center(center, padding, name=name)
        bin_size = 256 // levels
        r, g, b = center
        rbin = min(levels - 1, r // bin_size)
        gbin = min(levels - 1, g // bin_size)
        bbin = min(levels - 1, b // bin_size)

        min_r = max(0, rbin * bin_size - padding)
        max_r = min(255, (rbin + 1) * bin_size - 1 + padding)
        min_g = max(0, gbin * bin_size - padding)
        max_g = min(255, (gbin + 1) * bin_size - 1 + padding)
        min_b = max(0, bbin * bin_size - padding)
        max_b = min(255, (bbin + 1) * bin_size - 1 + padding)

        return ColorRange(
            name=name,
            min_rgb=(min_r, min_g, min_b),
            max_rgb=(max_r, max_g, max_b),
        )


class RangeManager:
    """Renk aralıklarını (bins) yönetir"""

    def __init__(self, levels: int = 4):
        self.levels = max(1, int(levels))

    def get_range_for_rgb(self, rgb: Tuple[int, int, int], padding: int = 0) -> ColorRange:
        return ColorRange.from_quantized_bin(rgb, self.levels, padding)


@dataclass
class Config:
    target_rgb: Tuple[int, int, int]
    tolerance: int = 30
    min_area: int = 300
    camera_id: int = 0
    quantize_bins: int = 4  # levels per channel
    use_quantized_ranges: bool = True
    always_print: bool = True
    # Detection method: 'quantized' (default), 'euclidean', or 'hsv'
    detection_method: str = "quantized"
    # Preprocessing to reduce lighting effects
    use_clahe: bool = True
    # Minimum saturation to consider (helps ignore specular highlights)
    min_saturation: int = 50
    # Dynamic tolerance/min-area adjustments for far/small objects
    dynamic_tolerance: bool = True
    max_tolerance: int = 120
    tolerance_step: int = 5
    dynamic_min_area: bool = True
    min_area_floor: int = 50
    min_area_step: int = 50
    # Optional tracker to keep following when color detection fails
    enable_tracker: bool = True
    tracker_max_missed_frames: int = 20
    camera_exposure: Optional[float] = None
    camera_brightness: Optional[float] = None
    camera_auto_exposure: Optional[bool] = None
    camera_gain: Optional[float] = None
    show_mask: bool = False

    def validate(self) -> bool:
        r, g, b = self.target_rgb
        if not all(0 <= x <= 255 for x in (r, g, b)):
            return False
        if not (0 <= self.tolerance <= 255):
            return False
        if self.min_area < 1:
            return False
        if self.quantize_bins < 1:
            return False
        if not (0 <= self.min_saturation <= 255):
            return False
        if not (0 <= self.max_tolerance <= 255):
            return False
        if self.detection_method not in ("quantized", "euclidean", "hsv"):
            return False
        return True


class ColorDetector:
    """Renk aralığı veya öklid mesafesi ile maske oluşturan sınıf"""

    def __init__(self, config: Config):
        self.config = config
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        self.range_manager = RangeManager(config.quantize_bins)
        self.active_range: Optional[ColorRange] = None
        self.target_rgb = config.target_rgb
        self.tolerance = config.tolerance

    def set_active_range_from_config(self):
        if self.config.use_quantized_ranges:
            self.active_range = self.range_manager.get_range_for_rgb(self.target_rgb, padding=self.tolerance)
        else:
            self.active_range = ColorRange.from_center(self.target_rgb, self.tolerance)

    def mask_from_range(self, frame: np.ndarray, color_range: ColorRange) -> np.ndarray:
        # BGR -> RGB (uint8)
        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        r = frame_rgb[:, :, 0]
        g = frame_rgb[:, :, 1]
        b = frame_rgb[:, :, 2]

        mask = (
            (r >= color_range.min_rgb[0]) & (r <= color_range.max_rgb[0]) &
            (g >= color_range.min_rgb[1]) & (g <= color_range.max_rgb[1]) &
            (b >= color_range.min_rgb[2]) & (b <= color_range.max_rgb[2])
        ).astype(np.uint8) * 255

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel, iterations=2)
        return mask

    def mask_from_euclidean(self, frame: np.ndarray, target_rgb: Tuple[int, int, int], tol: int) -> np.ndarray:
        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB).astype(np.float32)
        target = np.array(target_rgb, dtype=np.float32)
        diff = frame_rgb - target
        distances = np.sqrt(np.sum(diff * diff, axis=2))
        mask = (distances <= tol).astype(np.uint8) * 255
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel, iterations=2)
        return mask

    def preprocess_frame(self, frame: np.ndarray) -> np.ndarray:
        """
        KTR §6.1 Görüntü İyileştirme Pipeline'ı:
          ADIM 1: CLAHE  — LAB L kanalında lokal kontrast artırma
          ADIM 2: Gamma  — dinamik parlaklık/ton dengeleme
          ADIM 3: Bilateral filter — kenarları koruyarak gürültü azaltma
        """
        out = frame
        if self.config.use_clahe:
            try:
                # ADIM 1: CLAHE
                lab = cv2.cvtColor(out, cv2.COLOR_BGR2LAB)
                l, a, b = cv2.split(lab)
                clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
                l = clahe.apply(l)
                lab = cv2.merge((l, a, b))
                out = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)

                # ADIM 2: Gamma Düzeltmesi (KTR §6.1 — CLAHE+Gamma kombinasyonu)
                hsv_tmp = cv2.cvtColor(out, cv2.COLOR_BGR2HSV)
                mean_v = float(np.mean(hsv_tmp[:, :, 2]))
                if mean_v > 180:
                    gamma, inv_g = 1.5, 1.0 / 1.5
                elif mean_v < 60:
                    gamma, inv_g = 0.7, 1.0 / 0.7
                else:
                    gamma = 1.0
                if gamma != 1.0:
                    table = np.array(
                        [((i / 255.0) ** gamma) * 255 for i in range(256)],
                        dtype=np.uint8,
                    )
                    out = cv2.LUT(out, table)
            except Exception:
                out = frame

        # ADIM 3: Bilateral filter — kenarları koruyarak gürültü azalt
        try:
            out = cv2.bilateralFilter(out, d=5, sigmaColor=75, sigmaSpace=75)
        except Exception:
            pass
        return out

    def mask_from_hsv(self, frame: np.ndarray) -> np.ndarray:
        # Preprocessed frame expected
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Convert target RGB to BGR then to HSV (OpenCV uses BGR ordering)
        tb = np.uint8([[[self.target_rgb[2], self.target_rgb[1], self.target_rgb[0]]]])
        th, ts, tv = cv2.cvtColor(tb, cv2.COLOR_BGR2HSV)[0, 0]

        # Map tolerance roughly into hue/sat/val tolerances
        hue_tol = max(10, int(self.tolerance * 180 / 256))
        sat_tol = max(30, int(self.tolerance * 0.6))
        val_tol = max(30, int(self.tolerance * 0.5))

        lower_h = int(th) - hue_tol
        upper_h = int(th) + hue_tol

        lower = np.array([max(0, lower_h), max(0, int(ts) - sat_tol), max(0, int(tv) - val_tol)])
        upper = np.array([min(179, upper_h), min(255, int(ts) + sat_tol), min(255, int(tv) + val_tol)])

        # Handle hue wrap-around
        if lower[0] < 0:
            lower1 = np.array([0, lower[1], lower[2]])
            upper1 = np.array([upper[0], upper[1], upper[2]])
            lower2 = np.array([179 + lower[0], lower[1], lower[2]])
            upper2 = np.array([179, upper[1], upper[2]])
            mask1 = cv2.inRange(hsv, lower1, upper1)
            mask2 = cv2.inRange(hsv, lower2, upper2)
            mask = cv2.bitwise_or(mask1, mask2)
        elif upper[0] > 179:
            lower1 = np.array([lower[0], lower[1], lower[2]])
            upper1 = np.array([179, upper[1], upper[2]])
            lower2 = np.array([0, lower[1], lower[2]])
            upper2 = np.array([upper[0] - 180, upper[1], upper[2]])
            mask1 = cv2.inRange(hsv, lower1, upper1)
            mask2 = cv2.inRange(hsv, lower2, upper2)
            mask = cv2.bitwise_or(mask1, mask2)
        else:
            mask = cv2.inRange(hsv, lower, upper)

        # Remove low-saturation pixels (likely specular highlights / glare)
        s = hsv[:, :, 1]
        mask[s < self.config.min_saturation] = 0

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel, iterations=2)
        return mask

    def create_mask(self, frame: np.ndarray) -> np.ndarray:
        if self.active_range is None:
            self.set_active_range_from_config()

        proc = self.preprocess_frame(frame)

        method = getattr(self.config, 'detection_method', 'quantized')
        method = method.lower()

        if method == 'hsv':
            return self.mask_from_hsv(proc)

        if method == 'quantized' and self.config.use_quantized_ranges and self.active_range is not None:
            return self.mask_from_range(proc, self.active_range)

        # default / euclidean
        return self.mask_from_euclidean(proc, self.target_rgb, self.tolerance)

    def find_contour(self, mask: np.ndarray) -> Tuple[Optional[np.ndarray], float]:
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None, 0.0
        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if area >= self.config.min_area:
            return largest, area
        return None, 0.0


class CameraManager:
    def __init__(self, camera_id: int = 0, exposure: Optional[float] = None, brightness: Optional[float] = None, auto_exposure: Optional[bool] = None, gain: Optional[float] = None):
        self.camera_id = camera_id
        self.cap = None
        self.exposure = exposure
        self.brightness = brightness
        self.auto_exposure = auto_exposure
        self.gain = gain

    def open(self) -> bool:
        # Try DirectShow backend on Windows for better property control
        try:
            self.cap = cv2.VideoCapture(self.camera_id, cv2.CAP_DSHOW)
        except Exception:
            self.cap = cv2.VideoCapture(self.camera_id)

        if not self.cap.isOpened():
            # Fallback to default backend
            self.cap = cv2.VideoCapture(self.camera_id)

        if not self.cap.isOpened():
            return False

        # Apply camera settings if provided (may be ignored by some drivers)
        try:
            if self.auto_exposure is not None:
                # On many backends 0.25 = manual, 0.75 = auto
                ae_val = 0.75 if self.auto_exposure else 0.25
                self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, ae_val)
        except Exception:
            pass

        try:
            if self.exposure is not None:
                self.cap.set(cv2.CAP_PROP_EXPOSURE, float(self.exposure))
        except Exception:
            pass

        try:
            if self.brightness is not None:
                self.cap.set(cv2.CAP_PROP_BRIGHTNESS, float(self.brightness))
        except Exception:
            pass

        try:
            if self.gain is not None:
                self.cap.set(cv2.CAP_PROP_GAIN, float(self.gain))
        except Exception:
            pass

        # Print actual values for debugging (drivers differ)
        try:
            ae = self.cap.get(cv2.CAP_PROP_AUTO_EXPOSURE)
            exp = self.cap.get(cv2.CAP_PROP_EXPOSURE)
            bri = self.cap.get(cv2.CAP_PROP_BRIGHTNESS)
            gain = self.cap.get(cv2.CAP_PROP_GAIN)
            print(f"Kamera ayarları: auto_exposure={ae} exposure={exp} brightness={bri} gain={gain}")
        except Exception:
            pass

        return True

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        if self.cap is None:
            return False, None
        ret, frame = self.cap.read()
        return ret, frame if ret else None

    def close(self):
        if self.cap:
            self.cap.release()
        cv2.destroyAllWindows()


class Detection(NamedTuple):
    found: bool
    x: Optional[int] = None
    y: Optional[int] = None
    w: Optional[int] = None
    h: Optional[int] = None
    area: Optional[int] = None


class ColorTracker:
    def __init__(self, config: Config):
        self.config = config
        self.detector = ColorDetector(config)
        self.camera = CameraManager(
            config.camera_id,
            exposure=config.camera_exposure,
            brightness=config.camera_brightness,
            auto_exposure=config.camera_auto_exposure,
            gain=config.camera_gain,
        )
        self.last_was_found = False
        # Tracker + adaptive parameters
        self.tracker = None
        self.tracker_misses = 0
        self.misses = 0
        self.base_min_area = config.min_area
        self.base_tolerance = config.tolerance

    def _create_tracker(self):
        # Try different tracker factories for OpenCV versions
        try:
            return cv2.TrackerCSRT_create()
        except Exception:
            try:
                return cv2.legacy.TrackerCSRT_create()
            except Exception:
                return None

    def run(self) -> bool:
        if not self.camera.open():
            print("Hata: Kamera açılamadı")
            return False

        r, g, b = self.config.target_rgb
        print(f"Takip başladı: RGB({r},{g},{b}) tol={self.config.tolerance} bins={self.config.quantize_bins}")
        if self.config.use_quantized_ranges:
            ar = self.detector.range_manager.get_range_for_rgb(self.config.target_rgb, padding=self.config.tolerance)
            print(f"Aralık: R=[{ar.min_rgb[0]}-{ar.max_rgb[0]}] G=[{ar.min_rgb[1]}-{ar.max_rgb[1]}] B=[{ar.min_rgb[2]}-{ar.max_rgb[2]}]")
        else:
            ar = ColorRange.from_center(self.config.target_rgb, self.config.tolerance)
            print(f"Aralık (center+tol): R=[{ar.min_rgb[0]}-{ar.max_rgb[0]}] G=[{ar.min_rgb[1]}-{ar.max_rgb[1]}] B=[{ar.min_rgb[2]}-{ar.max_rgb[2]}]")

        print("Çıkmak için: 'q' tuşuna basın veya Ctrl+C\n")

        try:
            while True:
                ret, frame = self.camera.read()
                if not ret:
                    print("Kamera görüntüsü alınamadı")
                    break

                mask = self.detector.create_mask(frame)
                contour, area = self.detector.find_contour(mask)

                if contour is None:
                    self.misses += 1

                    # Try tracker first if available
                    if self.config.enable_tracker and self.tracker is not None:
                        try:
                            ok, bbox = self.tracker.update(frame)
                        except Exception:
                            ok = False
                            bbox = None

                        if ok and bbox is not None:
                            bx, by, bw, bh = [int(v) for v in bbox]
                            cx = bx + bw // 2
                            cy = by + bh // 2
                            area = bw * bh
                            mean_bgr = cv2.mean(frame[by:by+bh, bx:bx+bw])[:3]
                            mean_rgb = (int(round(mean_bgr[2])), int(round(mean_bgr[1])), int(round(mean_bgr[0])))
                            print(f"centroid:{cx},{cy} bbox:{bx},{by},{bw},{bh} area:{int(area)} RGB:{mean_rgb} (tracker)")
                            cv2.rectangle(frame, (bx, by), (bx + bw, by + bh), (255, 0, 0), 2)
                            self.tracker_misses = 0
                            self.last_was_found = True
                        else:
                            self.tracker_misses += 1
                            if self.tracker_misses > self.config.tracker_max_missed_frames:
                                self.tracker = None

                    else:
                        if self.last_was_found:
                            print("KAYIP")
                            self.last_was_found = False

                    # Adaptive tolerance / min_area: increase tolerance and relax area when repeatedly missing
                    if self.config.dynamic_tolerance and self.detector.tolerance < self.config.max_tolerance:
                        self.detector.tolerance = min(self.config.max_tolerance, self.detector.tolerance + self.config.tolerance_step)
                        # refresh quantized range if used
                        self.detector.set_active_range_from_config()

                    if self.config.dynamic_min_area and self.config.min_area > self.config.min_area_floor:
                        self.config.min_area = max(self.config.min_area_floor, self.config.min_area - self.config.min_area_step)

                else:
                    # Reset adaptive counters when we find the object
                    self.misses = 0
                    self.tracker_misses = 0
                    self.config.min_area = self.base_min_area
                    self.detector.tolerance = self.base_tolerance
                    self.detector.set_active_range_from_config()

                    x, y, w, h = cv2.boundingRect(contour)
                    cx = x + w // 2
                    cy = y + h // 2
                    self.last_was_found = True

                    # Create a mask for the contour to compute mean color
                    contour_mask = np.zeros(frame.shape[:2], dtype=np.uint8)
                    cv2.drawContours(contour_mask, [contour], -1, 255, -1)

                    # Compute mean color inside the contour (B,G,R) and convert to RGB ints
                    mean_bgr = cv2.mean(frame, mask=contour_mask)[:3]
                    mean_rgb = (int(round(mean_bgr[2])), int(round(mean_bgr[1])), int(round(mean_bgr[0])))

                    # Print centroid, bbox, area and RGB to terminal
                    print(f"centroid:{cx},{cy} bbox:{x},{y},{w},{h} area:{int(area)} RGB:{mean_rgb}")
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                    cv2.circle(frame, (cx, cy), 4, (0, 0, 255), -1)
                    cv2.putText(frame, f"Area:{int(area)} RGB:{mean_rgb}", (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                    # Initialize/reinit tracker when configured
                    if self.config.enable_tracker:
                        tr = self._create_tracker()
                        if tr is not None:
                            try:
                                tr.init(frame, (x, y, w, h))
                                self.tracker = tr
                                self.tracker_misses = 0
                            except Exception:
                                self.tracker = None

                cv2.imshow("Frame", frame)
                if self.config.show_mask:
                    cv2.imshow("Mask", mask)
                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    print("Çıkılıyor (q basıldı)")
                    break

        except KeyboardInterrupt:
            print("\nProgram durduruldu")
        finally:
            self.camera.close()
        return True


class CLI:
    @staticmethod
    def parse_rgb(s: str) -> Optional[Tuple[int, int, int]]:
        nums = re.findall(r"\d+", s)
        if len(nums) < 3:
            return None
        try:
            r, g, b = int(nums[0]), int(nums[1]), int(nums[2])
            if not all(0 <= x <= 255 for x in (r, g, b)):
                return None
            return (r, g, b)
        except ValueError:
            return None

    @staticmethod
    def parse_args() -> Optional[Config]:
        # Flags
        show_mask_flag = ("--show-mask" in sys.argv) or ("-m" in sys.argv)

        # If no positional args given, prompt interactively for RGB
        if len(sys.argv) < 2:
            s = input("RGB girin (örn. 255,0,0): ")
            rgb = CLI.parse_rgb(s)
            if rgb is None:
                print("Geçersiz RGB girdiniz.")
                return None
            tol = 30
            bins = 4
            exposure = None
            brightness = None
        else:
            rgb = CLI.parse_rgb(sys.argv[1])
            if rgb is None:
                print(f"Geçersiz RGB: {sys.argv[1]}")
                return None

            tol = 30
            if len(sys.argv) > 2:
                try:
                    tol = int(sys.argv[2])
                except ValueError:
                    print(f"Geçersiz tolerans: {sys.argv[2]}")
                    return None

            bins = 4
            if len(sys.argv) > 3:
                try:
                    bins = int(sys.argv[3])
                    if bins < 1:
                        raise ValueError()
                except ValueError:
                    print(f"Geçersiz quantize bins: {sys.argv[3]}")
                    return None

            exposure = None
            if len(sys.argv) > 4:
                try:
                    exposure = float(sys.argv[4])
                except ValueError:
                    print(f"Geçersiz exposure: {sys.argv[4]}")
                    return None

            brightness = None
            if len(sys.argv) > 5:
                try:
                    brightness = float(sys.argv[5])
                except ValueError:
                    print(f"Geçersiz brightness: {sys.argv[5]}")
                    return None

        auto_exposure = None
        if exposure is not None:
            auto_exposure = False

        config = Config(
            target_rgb=rgb,
            tolerance=tol,
            quantize_bins=bins,
            camera_exposure=exposure,
            camera_brightness=brightness,
            camera_auto_exposure=auto_exposure,
            show_mask=show_mask_flag,
        )
        if not config.validate():
            print("Geçersiz parametreler")
            return None
        return config


def main():
    config = CLI.parse_args()
    if config is None:
        sys.exit(1)

    tracker = ColorTracker(config)
    success = tracker.run()
    sys.exit(0 if success else 1)


if __name__ == "__main__":
    main()
