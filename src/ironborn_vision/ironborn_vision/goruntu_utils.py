import cv2
import numpy as np
import yaml
import os
import time

def clahe_uygula(frame, clip=2.5, tile=(8, 8)):
    """LAB uzayında L kanalına CLAHE uygular"""
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    clahe = cv2.createCLAHE(clipLimit=clip, tileGridSize=tile)
    cl = clahe.apply(l)
    limg = cv2.merge((cl, a, b))
    return cv2.cvtColor(limg, cv2.COLOR_LAB2BGR)

def gamma_duzelme(frame: np.ndarray, gamma: float = None) -> np.ndarray:
    """
    KTR §6.1 Görüntü İyileştirme Algoritması — Gamma Düzeltmesi.

    CLAHE sonrası uygulanır; görüntünün parlaklığını ve tonlarını
    insan gözüne daha doğal gelecek şekilde ayarlar.

    Deniz ortamına uyarlanmış dinamik gamma:
      - Çok parlak (mean_v > 180) : gamma=1.5  → parlak alanları karart
      - Normal (60–180)           : gamma=1.0  → değişiklik yok
      - Çok karanlık (mean_v < 60): gamma=0.7  → karanlık alanları aydınlat

    Args:
        frame : BGR görüntü (uint8)
        gamma : Sabit gamma değeri. None ise dinamik hesaplanır.
    Returns:
        Gamma düzeltmesi uygulanmış BGR görüntü (uint8)
    """
    if frame is None or frame.size == 0:
        return frame

    if gamma is None:
        # Ortalama parlaklığa bakarak sahneye uygun gamma seç
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mean_v = float(np.mean(hsv[:, :, 2]))
        if mean_v > 180:
            gamma = 1.5   # Güneş yansıması / aşırı parlak → karart
        elif mean_v < 60:
            gamma = 0.7   # Karanlık / gölge sahne → aydınlat
        else:
            gamma = 1.0   # Normal aydınlatma → değişiklik yok

    if gamma == 1.0:
        return frame  # LUT hesabına gerek yok

    # Marine görüntü gamma kuralı: output = (input/255)^gamma * 255
    #   gamma > 1  → koyulaştır  (parlak deniz/güneş sahneleri)
    #   gamma < 1  → aydınlat   (karanlık/gölge sahneler)
    table = np.array(
        [((i / 255.0) ** gamma) * 255 for i in range(256)],
        dtype=np.uint8,
    )
    return cv2.LUT(frame, table)

def goruntu_iyilestir(frame: np.ndarray, clahe_clip: float = 2.5) -> np.ndarray:
    """
    KTR §6.1 tam pipeline: CLAHE → Gamma Düzeltmesi.

    Duba tespiti, renk tespiti ve SLAM görsel ön işleme için
    tek çağrıyla standart iyileştirme zincirini uygular.

    Args:
        frame      : Ham BGR görüntü
        clahe_clip : CLAHE clip sınırı (varsayılan 2.5)
    Returns:
        İyileştirilmiş BGR görüntü
    """
    out = clahe_uygula(frame, clip=clahe_clip)
    out = gamma_duzelme(out)
    return out

def su_maskesi_olustur(frame):
    """HSV H=[85-130], S>30 su piksellerini maskeler"""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lower_water = np.array([85, 30, 0])
    upper_water = np.array([130, 255, 255])
    return cv2.inRange(hsv, lower_water, upper_water)

def titreme_gider(frame, onceki_frame, esik=3.0):
    """Optical Flow ile sarsıntı giderme"""
    if onceki_frame is None:
        return frame
    
    prev_gray = cv2.cvtColor(onceki_frame, cv2.COLOR_BGR2GRAY)
    curr_gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    
    p0 = cv2.goodFeaturesToTrack(prev_gray, maxCorners=100, qualityLevel=0.3, minDistance=7, blockSize=7)
    if p0 is not None:
        p1, st, err = cv2.calcOpticalFlowPyrLK(prev_gray, curr_gray, p0, None)
        good_new = p1[st == 1]
        good_old = p0[st == 1]
        
        if len(good_new) > 0:
            dx = np.mean(good_new[:, 0] - good_old[:, 0])
            dy = np.mean(good_new[:, 1] - good_old[:, 1])
            
            if abs(dx) > esik or abs(dy) > esik:
                M = np.float32([[1, 0, -dx], [0, 1, -dy]])
                rows, cols = frame.shape[:2]
                return cv2.warpAffine(frame, M, (cols, rows))
    return frame

def mesafe_hesapla(piksel_genislik, gercek_cap, focal):
    """Pinhole kamera modeli ile mesafe tahmini"""
    if piksel_genislik <= 0:
        return -1.0
    return (gercek_cap * focal) / piksel_genislik

def yaml_yukle(dosya_yolu):
    """config YAML'ı güvenli yükler, hata varsa default döner"""
    try:
        with open(dosya_yolu, 'r') as f:
            return yaml.safe_load(f) or {}
    except Exception as e:
        print(f"YAML yukleme hatasi ({dosya_yolu}): {e}")
        return {}



def video_kayit_ac(isim, fps=30, w=640, h=480):
    """Standart kayıt açıcı, klasörü otomatik oluşturur"""
    kayit_klasor = os.path.expanduser('~/ironborn_ws/recordings')
    os.makedirs(kayit_klasor, exist_ok=True)
    
    zaman = time.strftime("%Y%m%d_%H%M%S")
    dosya_yolu = os.path.join(kayit_klasor, f"{isim}_{zaman}.mp4")
    
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    return cv2.VideoWriter(dosya_yolu, fourcc, fps, (w, h))

def frame_annotate(frame, bilgiler):
    """Standart overlay: timestamp, mod, renk etiketi"""
    zaman = time.strftime("%H:%M:%S")
    mod = bilgiler.get("mod", "Bilinmiyor")
    etiket = bilgiler.get("etiket", "")
    
    yazi = f"[{zaman}] MOD: {mod} | {etiket}"
    cv2.putText(frame, yazi, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    return frame
