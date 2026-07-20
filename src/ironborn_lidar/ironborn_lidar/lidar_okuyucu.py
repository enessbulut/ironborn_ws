import math
import json
import time
import os
import collections
import threading
import rclpy
import numpy as np
import cv2
from typing import List, Dict, Tuple
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Float32MultiArray, ColorRGBA, Float32, Bool, Int32
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

class LidarOkuyucu(Node):
    def __init__(self):
        super().__init__('lidar_okuyucu')

        # --- PARAMETRELER ---
        self.declare_parameter("scan_topic", "/ironborn/lidar/scan")
        # DÜZELTME (KRİTİK eşiği hiç tetiklenemiyordu): min_mesafe=0.55 iken
        # KRİTİK eşiği (aşağıda _kacınma_hesapla: il_dar_m < 0.5) bundan DAHA
        # KÜÇÜK bir mesafe istiyor — yani 0.5m'den yakın hiçbir okuma bu
        # filtreden geçemediği için KRİTİK durumu MATEMATİKSEL OLARAK asla
        # tetiklenemiyordu. Canlı testte tekne bir dubaya bu kadar
        # yaklaştığında/değdiğinde LiDAR o engeli tamamen "göremez" hale
        # geliyor (küme listesi boşalıyor), DWA ve acil durdurma hiç tepki
        # veremiyor, tekne sürekli çarpışma halinde savruluyordu. RPLiDAR A1
        # gerçek minimum menzili ~0.15m'dir; eşik buna indirildi.
        self.declare_parameter("min_mesafe", 0.15)
        self.declare_parameter("max_mesafe", 25.0)
        self.declare_parameter("tehlike_esigi", 1.5)
        self.declare_parameter("uyari_esigi", 3.0)
        self.declare_parameter("marker_goster", True)
        self.declare_parameter("gurultu_filtresi", True)
        self.declare_parameter("min_kume_boyutu", 2)
        self.declare_parameter("kume_esigi", 0.30)
        self.declare_parameter("temporal_pencere", 3)
        self.declare_parameter("cost_map_kayit", True)
        self.declare_parameter("parkur_modu", 1)
        self.declare_parameter("iha_topic", "/ironborn/iha/kilitli")

        # Parametreleri al
        self.scan_topic = self.get_parameter("scan_topic").value
        self.min_mesafe = self.get_parameter("min_mesafe").value
        self.max_mesafe = self.get_parameter("max_mesafe").value
        self.tehlike_esigi = self.get_parameter("tehlike_esigi").value
        self.uyari_esigi = self.get_parameter("uyari_esigi").value
        self.marker_goster = self.get_parameter("marker_goster").value
        self.gurultu_filtresi = self.get_parameter("gurultu_filtresi").value
        self.min_kume_boyutu = self.get_parameter("min_kume_boyutu").value
        self.kume_esigi = self.get_parameter("kume_esigi").value
        self.temporal_pencere = self.get_parameter("temporal_pencere").value
        self.cost_map_kayit = self.get_parameter("cost_map_kayit").value
        self.parkur_modu = self.get_parameter("parkur_modu").value
        self.iha_topic = self.get_parameter("iha_topic").value

        # --- DURUM DEĞİŞKENLERİ ---
        self.iha_kilitli = False
        self.son_log_zamani = time.time()

        # Temporal filtre için frame geçmişi
        self.frame_gecmisi = collections.deque(maxlen=self.temporal_pencere)

        # Duba takibi sözlüğü: id -> özellikler dict
        self.takip_listesi = {}
        self.son_id = 0

        # DÜZELTME (Parkur-2 şiddetli salınım): _kacınma_hesapla bang-bang
        # çalışıyor — TEHLIKE eşiğinde sol/sağ ortalama mesafe karşılaştırması
        # ile anında ±1.0'a sıçrıyor, histerezis/yumuşatma yok. Dar koridorda
        # sallandıkça sol/sağ karşılaştırması her döngüde işaret değiştirip
        # pid_kontrolcu'da (×0.8 ile) neredeyse tam güçte zıt yöne komut
        # üretiyordu (heading -100°→+86° arası savruluyordu). Low-pass filtre
        # ile yumuşatılır (pid_kontrolcu'daki LP_ALPHA deseniyle tutarlı).
        self._kacinma_onceki: float = 0.0
        self._kacinma_alpha:  float = 0.25

        # --- DISK I/O: ayrı thread (blocking callback önleme) ---
        self._csv_lock = threading.Lock()
        self._csv_pending: Dict | None = None
        self._csv_thread = threading.Thread(target=self._csv_yazici_dongu, daemon=True)
        self._csv_thread.start()

        # DÜZELTME (Şartname §4.2 Dosya 1 — Diğer Otonomi Sensörleri Veri Seti):
        # Kamera dışı sensörler (LiDAR) için de kümeleme/ayırma sonuçlarını
        # gösteren, zaman etiketli, en az 1Hz, mp4 formatında bir video
        # kaydedilmesi gerekiyor. Önceden yalnızca RViz marker'ları (kalıcı
        # olmayan, dosyaya yazılmayan) vardı — hiçbir video/dosya üretilmiyordu.
        self._video_writer = None
        self._video_olcek = 15.0     # piksel / metre
        self._video_boyut = 700      # kare piksel boyutu (kare video)

        # --- ABONELİKLER ---
        self.subscription = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.lidar_callback,
            10
        )
        self.iha_sub = self.create_subscription(
            Bool,
            self.iha_topic,
            self.iha_callback,
            10
        )
        self.parkur_sub = self.create_subscription(
            Int32,
            "/ironborn/lidar/parkur_modu",
            self.parkur_callback,
            10
        )

        # --- YAYINCILAR ---
        # Namespace /ironborn/ olarak birleştirildi (önceki /ida/ karışıklığı giderildi)
        self.ozet_pub = self.create_publisher(String, '/ironborn/lidar/ozet', 10)
        self.vektor_pub = self.create_publisher(Float32MultiArray, '/ironborn/lidar/vektor', 10)
        self.marker_pub = self.create_publisher(Marker, '/ironborn/lidar/marker_v2', 10)
        self.engeller_pub = self.create_publisher(String, '/ironborn/lidar/engeller', 10)
        self.kacinma_pub = self.create_publisher(Float32, '/ironborn/lidar/kacinma_yon', 10)
        self.cost_map_pub = self.create_publisher(String, '/ironborn/lidar/cost_map', 10)
        self.durum_pub = self.create_publisher(String, '/ironborn/lidar/durum', 10)
        self.marker_kume_pub = self.create_publisher(MarkerArray, '/ironborn/lidar/marker_kume', 10)
        self.marker_koridor_pub = self.create_publisher(Marker, '/ironborn/lidar/marker_koridor', 10)
        self.koridor_merkez_pub = self.create_publisher(Float32, '/ironborn/lidar/koridor_merkez', 10)
        self.hedef_mesafe_pub = self.create_publisher(Float32, '/ironborn/lidar/hedef_mesafe', 10)
        self.temas_pub = self.create_publisher(Bool, '/ironborn/lidar/temas', 10)

        self.get_logger().info("LidarOkuyucu baslatildi.")

    def iha_callback(self, msg: Bool) -> None:
        self.iha_kilitli = msg.data

    def parkur_callback(self, msg: Int32) -> None:
        self.parkur_modu = msg.data

    def lidar_callback(self, msg: LaserScan) -> None:
        # 1. Ham veriyi numpy'a çevir
        ranges = np.array(msg.ranges)
        angles = np.arange(len(ranges)) * msg.angle_increment + msg.angle_min

        # 2. Geçerli mesafe aralığını filtrele (min - max ve inf değil)
        gecerli_mask = (ranges >= self.min_mesafe) & (ranges <= self.max_mesafe) & np.isfinite(ranges)
        ranges = ranges[gecerli_mask]
        angles = angles[gecerli_mask]

        if len(ranges) == 0:
            return

        # 3. Gürültü Filtresi
        if self.gurultu_filtresi:
            ranges, angles = self._gurultu_filtrele(ranges, angles)

        if len(ranges) == 0:
            return

        # 4. Kümeleme ve Takip
        kumeler = self._kumeleme_yap(ranges, angles)
        self.frame_gecmisi.append(kumeler)
        
        # Temporal filtre (yalnızca birden fazla frame'de görülenleri seç)
        kumeler_gecerli = self._temporal_filtre(kumeler)
        
        # Duba takibi (ID ataması ve durum koruması)
        self._takip_guncelle(kumeler_gecerli)

        # 5. Sektör Analizi
        sektor_ozet = self._analiz_et(ranges, angles)

        # 6. Kaçınma ve Durum
        kacinma_yon = self._kacınma_hesapla(sektor_ozet)
        
        # 7. Parkur Özel Mantık
        self._parkur_mantigi(kumeler_gecerli, sektor_ozet)

        # 8. Cost Map Üretimi
        cost_map_data = self._cost_map_hesapla(ranges, angles)
        
        # 9. Veri Yayınları
        self._yayin_yap(kumeler_gecerli, sektor_ozet, kacinma_yon, cost_map_data)

        # 10. RViz Görselleştirme
        if self.marker_goster:
            self._marker_yayinla_v2(ranges, angles, msg.header)
            self._marker_kume_yayinla(kumeler_gecerli, msg.header)

        # 11. Akıllı Loglama
        self._log_sonuc(sektor_ozet)

        # 12. Video Kaydı (Şartname §4.2 Dosya 1 — Diğer Otonomi Sensörleri Veri Seti)
        self._video_kaydet(ranges, angles, kumeler_gecerli)

    # ════════════════════════════════════════════════════════════════════════
    # VİDEO KAYDI — Şartname §4.2: LiDAR kümeleme/ayırma sonuçlarının
    # zaman etiketli, mp4 formatında kaydı (kamera dışı sensör veri seti)
    # ════════════════════════════════════════════════════════════════════════

    def _lidar_kare_ciz(
        self,
        ranges: np.ndarray,
        angles: np.ndarray,
        kumeler: List[Dict],
    ) -> np.ndarray:
        """Kuşbakışı LiDAR görünümü: ham noktalar + kümeleme sonuçları."""
        boyut = self._video_boyut
        olcek = self._video_olcek
        merkez = boyut // 2
        kare = np.zeros((boyut, boyut, 3), dtype=np.uint8)

        # Menzil halkaları (5m aralıklarla)
        for r_m in range(5, int(self.max_mesafe) + 1, 5):
            cv2.circle(kare, (merkez, merkez), int(r_m * olcek), (40, 40, 40), 1)

        # Ham noktalar — mesafeye göre renklendir (kırmızı/sarı/yeşil)
        for r, th in zip(ranges, angles):
            px = merkez - int(r * math.sin(th) * olcek)
            py = merkez - int(r * math.cos(th) * olcek)
            if 0 <= px < boyut and 0 <= py < boyut:
                if r < self.tehlike_esigi:
                    renk = (0, 0, 255)
                elif r < self.uyari_esigi:
                    renk = (0, 255, 255)
                else:
                    renk = (0, 200, 0)
                kare[py, px] = renk

        # Kümeleme sonuçları — tip bazlı renk ve etiket (RViz marker'larıyla tutarlı)
        tip_renk = {
            'KENAR_DUBA':   (0, 128, 255),
            'HEDEF_DUBA':   (0, 255, 0),
            'BUYUK_ENGEL':  (0, 0, 255),
            'GURULTU':      (128, 128, 128),
        }
        for k in kumeler:
            cx = merkez - int(k['y'] * olcek)
            cy = merkez - int(k['x'] * olcek)
            renk = tip_renk.get(k['tip'], (255, 255, 255))
            cv2.circle(kare, (cx, cy), 8, renk, 2)
            cv2.putText(
                kare, f"{k.get('id', '?')}:{k['tip']}", (cx + 10, cy),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, renk, 1,
            )

        # Araç konumu (merkez, ileri = yukarı)
        cv2.drawMarker(kare, (merkez, merkez), (255, 255, 255),
                        cv2.MARKER_TRIANGLE_UP, 14, 2)

        # Zaman etiketi (şartname: "her bir veri seti zaman etiketine sahip olacak")
        zaman = time.strftime('%Y-%m-%d %H:%M:%S')
        cv2.putText(kare, zaman, (10, boyut - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(kare, f'Kume: {len(kumeler)}', (10, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        return kare

    def _video_kaydet(
        self,
        ranges: np.ndarray,
        angles: np.ndarray,
        kumeler: List[Dict],
    ) -> None:
        if self._video_writer is None:
            kayit_klasoru = os.path.expanduser('~/ironborn_ws/recordings')
            os.makedirs(kayit_klasoru, exist_ok=True)
            ts = int(time.time())
            yol = os.path.join(kayit_klasoru, f'lidar_kumeleme_{ts}.mp4')
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            self._video_writer = cv2.VideoWriter(
                yol, fourcc, 10.0, (self._video_boyut, self._video_boyut))
            self.get_logger().info(f'LiDAR video kaydı başladı: {yol}')

        try:
            if self._video_writer and self._video_writer.isOpened():
                kare = self._lidar_kare_ciz(ranges, angles, kumeler)
                self._video_writer.write(kare)
        except Exception as e:
            self.get_logger().debug(f'LiDAR video yazım hatası: {e}')

    def _gurultu_filtrele(self, ranges: np.ndarray, angles: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        if len(ranges) < 3:
            return ranges, angles
            
        # Adım 1: Tek nokta gürültü filtresi (vektörize)
        r_sol = np.roll(ranges, 1)
        r_sag = np.roll(ranges, -1)
        
        # Uç noktalar için roll ile gelen yanlış değerleri düzelt
        r_sol[0] = ranges[0]
        r_sag[-1] = ranges[-1]
        
        komsu_fark_sol = np.abs(ranges - r_sol)
        komsu_fark_sag = np.abs(ranges - r_sag)
        
        min_komsu_fark = np.minimum(komsu_fark_sol, komsu_fark_sag)
        
        # Komşularına göre çok izole ise sil (> range * 0.5)
        gecerli_mask = min_komsu_fark <= (ranges * 0.5)
        
        return ranges[gecerli_mask], angles[gecerli_mask]

    def _kumeleme_yap(self, ranges: np.ndarray, angles: np.ndarray) -> List[Dict]:
        kumeler = []
        if len(ranges) == 0:
            return kumeler

        # Ardışık noktalar arası mesafe hesabı (polar koordinat)
        r1 = ranges[:-1]
        r2 = ranges[1:]
        th_fark = np.abs(angles[1:] - angles[:-1])
        mesafeler = np.sqrt(r1**2 + r2**2 - 2*r1*r2*np.cos(th_fark))

        mevcut_kume_idx = [0]
        
        for i, d in enumerate(mesafeler):
            if d < self.kume_esigi:
                mevcut_kume_idx.append(i + 1)
            else:
                if len(mevcut_kume_idx) >= self.min_kume_boyutu:
                    kumeler.append(self._kume_ozellikleri(ranges[mevcut_kume_idx], angles[mevcut_kume_idx]))
                mevcut_kume_idx = [i + 1]
                
        # Son kümeyi ekle
        if len(mevcut_kume_idx) >= self.min_kume_boyutu:
            kumeler.append(self._kume_ozellikleri(ranges[mevcut_kume_idx], angles[mevcut_kume_idx]))

        return kumeler

    def _kume_ozellikleri(self, r: np.ndarray, th: np.ndarray) -> Dict:
        merkez_mesafe = float(np.mean(r))
        merkez_aci = float(np.mean(th))

        # Gerçek genişlik tahmini
        acisal_genislik = th[-1] - th[0]
        gercek_genislik = float(merkez_mesafe * np.abs(np.sin(acisal_genislik)))

        # Engel tipi tahmini (genişlik bazlı)
        if gercek_genislik < 0.15:
            tip = "GURULTU"
        elif 0.15 <= gercek_genislik < 0.40:
            tip = "KENAR_DUBA"
        elif 0.40 <= gercek_genislik < 0.65:
            tip = "HEDEF_DUBA"
        else:
            tip = "BUYUK_ENGEL"

        aci_deg = math.degrees(merkez_aci)
        if -45 < aci_deg < 45:
            yon = "ILERI"
        elif aci_deg >= 45:
            yon = "SOL"
        else:
            yon = "SAG"

        # x/y kartezyen koordinatlar — waypoint_navigasyon uyumu için
        x = float(merkez_mesafe * math.cos(merkez_aci))
        y = float(merkez_mesafe * math.sin(merkez_aci))

        return {
            "mesafe": merkez_mesafe,
            "aci": merkez_aci,
            "x": x,
            "y": y,
            "gercek_genislik": gercek_genislik,
            "tip": tip,
            "yon": yon,
            "nokta_sayisi": len(r),
            "tehlike": merkez_mesafe < self.tehlike_esigi
        }

    def _temporal_filtre(self, kumeler: List[Dict]) -> List[Dict]:
        if len(self.frame_gecmisi) < self.temporal_pencere:
            return kumeler
            
        gecerli = []
        for k in kumeler:
            if k["tip"] == "GURULTU":
                continue
                
            gorulme_sayisi = 1
            for past_kumeler in list(self.frame_gecmisi)[:-1]:
                for pk in past_kumeler:
                    aci_fark = abs(k["aci"] - pk["aci"])
                    d = math.sqrt(k["mesafe"]**2 + pk["mesafe"]**2 - 2*k["mesafe"]*pk["mesafe"]*math.cos(aci_fark))
                    if d < 1.0:
                        gorulme_sayisi += 1
                        break
            
            if gorulme_sayisi >= 2:
                gecerli.append(k)
                
        return gecerli

    def _takip_guncelle(self, kumeler: List[Dict]) -> None:
        yeni_takip = {}
        
        # 1. Eski eşleştirmeler
        eslesmis_idler = set()
        for kume in kumeler:
            en_yakin_id = None
            min_d = float('inf')
            
            for tid, tozl in self.takip_listesi.items():
                if tid in eslesmis_idler:
                    continue
                aci_fark = abs(kume["aci"] - tozl["aci"])
                d = math.sqrt(kume["mesafe"]**2 + tozl["mesafe"]**2 - 2*kume["mesafe"]*tozl["mesafe"]*math.cos(aci_fark))
                if d < 1.0 and d < min_d:
                    en_yakin_id = tid
                    min_d = d
            
            if en_yakin_id is not None:
                tozl = self.takip_listesi[en_yakin_id]
                kume["id"] = en_yakin_id
                kume["gorulme_sayisi"] = tozl["gorulme_sayisi"] + 1
                kume["kayip_sayisi"] = 0
                yeni_takip[en_yakin_id] = kume
                eslesmis_idler.add(en_yakin_id)
            else:
                self.son_id += 1
                kume["id"] = self.son_id
                kume["gorulme_sayisi"] = 1
                kume["kayip_sayisi"] = 0
                yeni_takip[self.son_id] = kume
                self.get_logger().info(f"Yeni nesne tespit: ID={self.son_id} tip={kume['tip']} mesafe={kume['mesafe']:.1f}m aci={math.degrees(kume['aci']):.0f}°")
                
        # 2. Kayıpları güncelle
        for tid, tozl in self.takip_listesi.items():
            if tid not in eslesmis_idler:
                tozl["kayip_sayisi"] += 1
                if tozl["kayip_sayisi"] < 5:
                    yeni_takip[tid] = tozl
                else:
                    self.get_logger().debug(f"Nesne kayboldu: ID={tid}")
                    
        self.takip_listesi = yeni_takip

    def _analiz_et(self, ranges: np.ndarray, angles: np.ndarray) -> Dict:
        sektorler = {
            "ILERI": (-45, 45),
            "SOL": (45, 135),
            "SAG": (-135, -45),
            "ARKA": (135, 180),
            
            "IL_DAR": (-15, 15),
            "IL_SOL": (15, 45),
            "IL_SAG": (-45, -15),
            "GEN_SOL": (45, 90),
            "GEN_SAG": (-90, -45)
        }
        
        ozet = {}
        angles_deg = np.degrees(angles)
        
        for ad, sinir in sektorler.items():
            if ad == "ARKA":
                mask = (angles_deg >= 135) | (angles_deg <= -135)
            else:
                mask = (angles_deg >= sinir[0]) & (angles_deg <= sinir[1])
                
            s_ranges = ranges[mask]
            
            if len(s_ranges) > 0:
                en_yakin = float(np.min(s_ranges))
                ortalama = float(np.mean(s_ranges))
                tehlike = bool(en_yakin < self.tehlike_esigi)
                uyari = bool(en_yakin < self.uyari_esigi)
            else:
                en_yakin = 99.0
                ortalama = 99.0
                tehlike = False
                uyari = False
                
            ozet[ad] = {
                "en_yakin_mesafe": en_yakin,
                "ortalama_mesafe": ortalama,
                "engel_sayisi": len(s_ranges),
                "tehlike": tehlike,
                "uyari": uyari
            }
            
        return ozet

    def _kacınma_hesapla(self, sektor_ozet: Dict) -> float:
        ileri_m    = sektor_ozet["ILERI"]["en_yakin_mesafe"]
        il_dar_m   = sektor_ozet["IL_DAR"]["en_yakin_mesafe"]
        sol_m      = sektor_ozet["GEN_SOL"]["ortalama_mesafe"]
        sag_m      = sektor_ozet["GEN_SAG"]["ortalama_mesafe"]

        # KRITIK: ön 0.5m içinde engel — yine de kaçınma yönü hesapla
        if il_dar_m < 0.5:
            msg = String()
            msg.data = "KRITIK"
            self.durum_pub.publish(msg)
            # Sola mı sağa mı kaçılmalı? Boşluk karşılaştır
            # NOT: KRITIK'te filtre bilerek atlanır (gerçek acil durumda
            # gecikme istenmez); ama filtre durumu tutarlı kalsın diye güncellenir.
            if sol_m > sag_m:
                self._kacinma_onceki = float(min(1.0, (sol_m - sag_m) / 3.0))   # sola
            else:
                self._kacinma_onceki = float(-min(1.0, (sag_m - sol_m) / 3.0))  # sağa
            return self._kacinma_onceki

        # DÜZELTME (geç/ani tepki → savrulup dubaya çarpma riski): Önceden
        # yalnızca TEHLIKE (<1.5m) içindeyken sıfır olmayan bir düzeltme
        # üretiliyordu — UYARI (1.5-3.0m) bölgesinde HİÇ tepki yoktu. Araç bu
        # yüzden son ana kadar hiç dönmüyor, sonra ANİ ve GÜÇLÜ bir düzeltmeye
        # ihtiyaç duyuyordu; bu da LiDAR + kontrol katmanındaki iki ayrı
        # alçak-geçiren filtrenin (gecikme) üstüne binince ya çok geç kalıp
        # ya da savrulup dubaya çarpmaya yol açtı (canlı testte doğrulandı —
        # kazanç artırılınca sorun daha da belirginleşti). Artık UYARI
        # mesafesinden (3.0m) itibaren mesafeyle ORANTILI, KADEMELİ bir
        # düzeltme başlar — araç dubaya iyice yaklaşmadan ÖNCE yumuşakça
        # dönmeye başlar, yalnızca TEHLIKE'ye (1.5m) yaklaştıkça güçlenir.
        if ileri_m < self.uyari_esigi:
            msg = String()
            msg.data = "TEHLIKE" if ileri_m < self.tehlike_esigi else "UYARI"
            self.durum_pub.publish(msg)

            # 0.0 (uyari_esigi'nde) → 1.0 (tehlike_esigi'nde) doğrusal ölçek
            araci = max(1e-3, self.uyari_esigi - self.tehlike_esigi)
            oran = max(0.0, min(1.0, (self.uyari_esigi - ileri_m) / araci))
            siddet = min(1.0, abs(sol_m - sag_m) / 3.0) * oran
            yon = siddet if sol_m > sag_m else -siddet
        else:
            msg = String()
            msg.data = "TEMIZ"
            self.durum_pub.publish(msg)
            yon = 0.0

        # Low-pass filtre: ani işaret değişimlerini yumuşat (bkz. yukarıdaki DÜZELTME notu)
        a = self._kacinma_alpha
        yon_filtreli = a * yon + (1.0 - a) * self._kacinma_onceki
        self._kacinma_onceki = yon_filtreli
        return yon_filtreli

    def _cost_map_hesapla(self, ranges: np.ndarray, angles: np.ndarray) -> Dict:
        cm = {
            "timestamp": time.time(),
            "cozunurluk_m": 0.5,
            "cozunurluk_deg": 5,
            "yaricap_m": 10,
            "hücreler": []
        }
        
        angles_deg = np.degrees(angles)
        for d in range(-180, 180, 5):
            mask = (angles_deg >= d) & (angles_deg < d+5)
            s_ranges = ranges[mask]
            
            if len(s_ranges) > 0:
                min_r = float(np.min(s_ranges))
                if min_r <= 10.0:
                    maliyet = 0
                    if min_r < 1.5:
                        maliyet = 100
                    elif min_r < 3.0:
                        maliyet = 60
                    elif min_r < 5.0:
                        maliyet = 20
                        
                    if maliyet > 0:
                        cm["hücreler"].append({
                            "aci": d + 2.5,
                            "mesafe": min_r,
                            "maliyet": maliyet
                        })
                        
        cm["hucre_sayisi"] = len(cm["hücreler"])
        
        if self.cost_map_kayit:
            self._cost_map_kaydet(cm)
            
        return cm

    def _cost_map_kaydet(self, cost_map: Dict) -> None:
        """Disk I/O'yu doğrudan çağırmaz — arka plan thread'ine iş koyar."""
        if not self.cost_map_kayit:
            return
        with self._csv_lock:
            self._csv_pending = cost_map

    def _csv_yazici_dongu(self) -> None:
        """Arka plan daemon thread — 1 Hz'de CSV yazar, callback'i blokladığı yoktur."""
        son_yazim = 0.0
        while True:
            time.sleep(0.2)  # 5 Hz kontrol, yazma 1 Hz'de
            simdi = time.time()
            if simdi - son_yazim < 1.0:
                continue
            with self._csv_lock:
                cost_map = self._csv_pending
                self._csv_pending = None
            if cost_map is None:
                continue
            son_yazim = simdi
            try:
                hedef_dizin = os.path.expanduser('~/ironborn_ws/data')
                os.makedirs(hedef_dizin, exist_ok=True)
                dosya_adi = os.path.join(hedef_dizin, f"cost_map_{int(simdi)}.csv")
                with open(dosya_adi, "w") as f:
                    f.write("epoch,aci,mesafe,maliyet\n")
                    for h in cost_map.get("hücreler", []):
                        f.write(f"{simdi},{h['aci']},{h['mesafe']},{h['maliyet']}\n")
            except Exception as e:
                # Thread içinde logger kullanmak thread-safe değil; print kullan
                print(f"[lidar_okuyucu] Cost map kayit hatasi: {e}", flush=True)

    def _parkur_mantigi(self, kumeler: List[Dict], sektor_ozet: Dict) -> None:
        if self.parkur_modu in [1, 2]:
            sol_dubalar = [k for k in kumeler if k["tip"] == "KENAR_DUBA" and k["yon"] == "SOL"]
            sag_dubalar = [k for k in kumeler if k["tip"] == "KENAR_DUBA" and k["yon"] == "SAG"]
            
            if sol_dubalar and sag_dubalar:
                sol_duba = min(sol_dubalar, key=lambda x: x["mesafe"])
                sag_duba = min(sag_dubalar, key=lambda x: x["mesafe"])
                
                merkez_hata = (sol_duba["aci"] + sag_duba["aci"]) / 2.0
                msg = Float32()
                msg.data = merkez_hata
                self.koridor_merkez_pub.publish(msg)

        if self.parkur_modu == 3 and self.iha_kilitli:
            hedef_dubalar = [k for k in kumeler if k["tip"] == "HEDEF_DUBA"]
            for h in hedef_dubalar:
                if -15 < math.degrees(h["aci"]) < 15:
                    m = Float32()
                    m.data = h["mesafe"]
                    self.hedef_mesafe_pub.publish(m)
                    
                    if h["mesafe"] < 0.5:
                        tm = Bool()
                        tm.data = True
                        self.temas_pub.publish(tm)
                        self.get_logger().info("TEMAS TESPİT: Hedef dubaya ulaşıldı!")

    def _yayin_yap(self, kumeler: List[Dict], sektor_ozet: Dict, kacinma_yon: float, cost_map: Dict) -> None:
        # Sektör özeti
        ozet_msg = String()
        ozet_msg.data = json.dumps(sektor_ozet)
        self.ozet_pub.publish(ozet_msg)

        # Mesafe vektörü
        vektor = [sektor_ozet[ad]["en_yakin_mesafe"] for ad in ["ILERI", "SAG", "SOL", "ARKA"]]
        v_msg = Float32MultiArray()
        v_msg.data = vektor
        self.vektor_pub.publish(v_msg)

        # Engel kümeleri: DÜZ LİSTE olarak yayınla (waypoint_navigasyon uyumu)
        # Her eleman {"x": float, "y": float, "mesafe": float, "aci": float, "tip": str}
        engel_msg = String()
        engel_msg.data = json.dumps(kumeler)
        self.engeller_pub.publish(engel_msg)

        # Kaçınma yönü
        kac_msg = Float32()
        kac_msg.data = kacinma_yon
        self.kacinma_pub.publish(kac_msg)

        # Costmap
        cm_msg = String()
        cm_msg.data = json.dumps(cost_map)
        self.cost_map_pub.publish(cm_msg)

    def _marker_yayinla_v2(self, ranges: np.ndarray, angles: np.ndarray, header) -> None:
        marker = Marker()
        marker.header = header
        marker.ns = "lidar_points"
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.scale.x = 0.1
        marker.scale.y = 0.1
        
        for r, th in zip(ranges, angles):
            p = Point()
            p.x = float(r * np.cos(th))
            p.y = float(r * np.sin(th))
            p.z = 0.0
            marker.points.append(p)
            
            c = ColorRGBA()
            c.a = 1.0
            if r < self.tehlike_esigi:
                c.r = 1.0; c.g = 0.0; c.b = 0.0
            elif r < self.uyari_esigi:
                c.r = 1.0; c.g = 1.0; c.b = 0.0
            else:
                c.r = 0.0; c.g = 1.0; c.b = 0.0
            marker.colors.append(c)
            
        self.marker_pub.publish(marker)

    def _marker_kume_yayinla(self, kumeler: List[Dict], header) -> None:
        marker_array = MarkerArray()
        
        for k in kumeler:
            m = Marker()
            m.header = header
            m.ns = "duba_kume"
            m.id = k.get("id", 0)
            
            m.type = Marker.CYLINDER
            if k["tip"] == "BUYUK_ENGEL":
                m.type = Marker.CUBE
                
            m.action = Marker.ADD
            
            m.pose.position.x = float(k["mesafe"] * math.cos(k["aci"]))
            m.pose.position.y = float(k["mesafe"] * math.sin(k["aci"]))
            m.pose.position.z = 0.25
            
            if k["tip"] == "KENAR_DUBA":
                m.scale.x = 0.30
                m.scale.y = 0.30
                m.scale.z = 0.50
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.5, 0.0, 1.0
            elif k["tip"] == "HEDEF_DUBA":
                m.scale.x = 0.50
                m.scale.y = 0.50
                m.scale.z = 0.80
                m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 0.0, 1.0
            else:
                m.scale.x = 1.0
                m.scale.y = 1.0
                m.scale.z = 1.0
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.0, 0.0, 0.5
                
            marker_array.markers.append(m)
            
            tm = Marker()
            tm.header = header
            tm.ns = "duba_text"
            tm.id = k.get("id", 0) + 1000
            tm.type = Marker.TEXT_VIEW_FACING
            tm.action = Marker.ADD
            tm.pose.position.x = m.pose.position.x
            tm.pose.position.y = m.pose.position.y
            tm.pose.position.z = m.pose.position.z + 1.0
            tm.scale.z = 0.3
            tm.color.r, tm.color.g, tm.color.b, tm.color.a = 1.0, 1.0, 1.0, 1.0
            tm.text = f"ID:{k.get('id', '?')}\n{k['mesafe']:.1f}m"
            marker_array.markers.append(tm)
            
        self.marker_kume_pub.publish(marker_array)

    def _log_sonuc(self, sektor_ozet: Dict) -> None:
        simdi = time.time()
        if simdi - self.son_log_zamani > 2.0:
            self.son_log_zamani = simdi
            if sektor_ozet["ILERI"]["tehlike"] or sektor_ozet["IL_DAR"]["tehlike"]:
                self.get_logger().warning(
                    f"DIKKAT! Ileri: {sektor_ozet['ILERI']['en_yakin_mesafe']:.2f}m "
                    f"| Il_Dar: {sektor_ozet['IL_DAR']['en_yakin_mesafe']:.2f}m"
                )

    def destroy_node(self) -> None:
        if self._video_writer is not None:
            self._video_writer.release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = LidarOkuyucu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
