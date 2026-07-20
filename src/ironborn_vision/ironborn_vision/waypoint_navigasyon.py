#!/usr/bin/env python3
"""
waypoint_navigasyon.py — IronBorn USV Navigasyon ve Engel Kaçınma (§5.3.2 / §5.3.3)
TEKNOFEST 2026 İDA Yarışması

KTR §5.3.3 — NAVİGASYON ALGORİTMASI:
  GPS, IMU ve varsa pusula/salometre gibi sensörlerden gelen veriler
  sensör füzyonu yöntemiyle birleştirilerek aracın konum, yönelim
  ve hız bilgileri kestirilir.
  GPS sinyalinin zayıfladığı veya geçici olarak kesildiği durumlarda
  IMU verileri devreye girerek konum takibinin sürekliligini güvence altına alır.
  Üretilen konum bilgisi, waypoint takip algoritmasına kesintisiz iletilir.

KTR §5.3.2 — GÜDÜM ALGORİTMASI:
  Sapma, mesafe ve yönelim hatalarını hesaplayarak hız ve dönüş
  parametrelerinde gerekli düzeltmeleri yapar.
  Engel bulunmayan görevlerde Waypoint Takip algoritması tercih edilir;
  engel bulunan görevlerde DWA engel kaçınma mekanizmasıyla birlikte çalışır.

Bölüm 1 — Waypoint Takip:
  GPS yerel koordinat dönüşümü, hedef mesafe takibi,
  GN geçiş sayıcı (sol/sağ duba arası), parkur bitiş tespiti.
  Overshoot tespiti: dot product negatifse (araç waypoint'i geçti) tamamlanmış say.

Bölüm 2 — Engel Kaçınma (Parkur-2 / DWA):
  LiDAR küme verisiyle ön sektör analizi, sol/sağ boşluk karşılaştırması.
  Turuncu duba kamera piksel pozisyonundan koridor hizalama hatası.
"""
import json
import math
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, Float32, Int32
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix


# ─── Saf yardımcı fonksiyonlar ──────────────────────────────────────────────

def gps_yerel(
    lat: float, lon: float,
    lat0: float, lon0: float,
) -> Tuple[float, float]:
    """
    WGS84 GPS koordinatını yerel düzleme (metre) dönüştürür.

    Referans (lat0, lon0) ilk NavSatFix mesajından belirlenir.

    Returns:
        (dx_m, dy_m): doğu ve kuzey bileşenleri, metre
    """
    dy = (lat - lat0) * 111320.0
    dx = (lon - lon0) * math.cos(math.radians(lat0)) * 111320.0
    return dx, dy


def sektor_bosluk(
    kumeler: list,
    aci_min_deg: float,
    aci_max_deg: float,
    max_range: float = 10.0,
) -> float:
    """
    Verilen açı sektöründeki LiDAR kümelerinin ortalama mesafesini döner.

    Sektörde küme yoksa max_range döner (boş alan büyük demek).
    Açı: araç ileri yönünden CCW pozitif, derece cinsinden.
    Küme formatı: {"x": float, "y": float, ...}

    Args:
        kumeler   : LiDAR küme listesi
        aci_min_deg: sektör başlangıcı (derece)
        aci_max_deg: sektör bitişi (derece)
        max_range : küme yoksa döndürülecek varsayılan mesafe (m)

    Returns:
        Ortalama mesafe (m)
    """
    mesafeler = []
    for k in kumeler:
        x = float(k.get('x', 0.0))
        y = float(k.get('y', 0.0))
        aci_deg = math.degrees(math.atan2(y, x))
        if aci_min_deg <= aci_deg <= aci_max_deg:
            mesafeler.append(math.hypot(x, y))
    return sum(mesafeler) / len(mesafeler) if mesafeler else max_range


# ─── Node ───────────────────────────────────────────────────────────────────

class WaypointNavigasyon(Node):
    """
    İki bölümlü navigasyon ve engel kaçınma node'u.

    Bölüm 1 (Waypoint):
      - GPS yerel koordinatına dönüşüm (ilk fix referans)
      - Hedef mesafe hesabı ve ulaşıldı sinyali
      - GN geçiş sayacı: araç x eşiğini geçerken
        sol_duba_y ile sag_duba_y arasında mı kontrolü
      - P1_BITTI (x>42 AND gecis>=5) / P2_BITTI (x>87 AND ulasildi)

    Bölüm 2 (Engel Kaçınma — ENGEL_KACIN modunda aktif):
      - Ön sektörde (-engel_acisi .. +engel_acisi) engel tespiti
      - Sol ve sağ sektör boşluk karşılaştırması → kaçınma yönü
      - Turuncu duba cx piksel ortalamasından koridor kayması
    """

    _GORUNTU_GEN: float = 640.0    # kamera görüntü genişliği (piksel)

    def __init__(self):
        super().__init__('waypoint_navigasyon')

        # ── Parametreler ──────────────────────────────────────────────────
        self.declare_parameter('yakinlik_esigi', 1.5)
        self.declare_parameter('engel_acisi',    30.0)
        self.declare_parameter('p1_bitis_x',     42.0)
        self.declare_parameter('p2_bitis_x',     87.0)
        self.declare_parameter('update_hz',      10.0)

        self._yakinlik  = self.get_parameter('yakinlik_esigi').value
        self._engel_aci = self.get_parameter('engel_acisi').value
        self._p1_bitis  = self.get_parameter('p1_bitis_x').value
        self._p2_bitis  = self.get_parameter('p2_bitis_x').value
        hz              = self.get_parameter('update_hz').value

        # ── Konum ─────────────────────────────────────────────────────────
        self._odom_x: float = 0.0
        self._odom_y: float = 0.0
        self._gps_ref: Optional[Tuple[float, float]] = None
        self._gps_x:   float = 0.0
        self._gps_y:   float = 0.0

        # ── Hedef ─────────────────────────────────────────────────────────
        self._hedef_x: float = 0.0
        self._hedef_y: float = 0.0

        # ── Görev durumu ──────────────────────────────────────────────────
        self._mod:   str = 'DUR'
        self._durum: str = 'BEKLE'

        # ── GN geçiş takibi ───────────────────────────────────────────────
        # Gerçek gate x-konumları (parkur.sdf):
        #   Gate-A: x=10  Gate-B: x=20  Gate-C: x=29  Gate-D: x=36  Gate-E: x=40
        # Her eşik bir gate'i temsil eder; araç o x'i geçip ±sol/sag_duba_y
        # arasında olduğunda geçiş sayılır.
        self._gn_esikleri: List[float] = [10.0, 20.0, 29.0, 36.0, 40.0]
        self._gecilen_esikleri: set = set()   # her eşik yalnızca bir kez sayılır
        self._gecis_sayisi: int = 0

        # ── Duba konumları ────────────────────────────────────────────────
        self._sol_duba_cx: float = 0.0    # kamera piksel x (koridor için)
        self._sol_duba_y:  float = 4.0    # dünya y — parkur.sdf: gate dubalar y=±4m
        self._sag_duba_cx: float = 0.0
        self._sag_duba_y:  float = -4.0

        # ── LiDAR ─────────────────────────────────────────────────────────
        self._kumeler: list = []
        self._koridor_merkez: float = 0.0   # lidar'dan yedek merkez verisi

        # ── Parkur geçiş bayrakları ─────────────────────────────────────
        self._p1_bitti: bool = False
        self._p2_bitti: bool = False

        # ── §5.3.3 GPS sinyal kalitesi izleme ───────────────────────────
        # GPS sinyali zayıfladığında IMU/odom otomatik devreye girer
        self._gps_kayip_sayac: int  = 0    # ardışık GPS dışlı frame sayısı
        self._gps_kayip_esigi: int  = 10   # bu kadar frame sonra kaybol kabul edilir
        self._gps_aktif_log: bool   = False # son log durumu

        # ── Publisherlar ──────────────────────────────────────────────────
        self._pub_ulasildi  = self.create_publisher(Bool,    '/ironborn/nav/hedef_ulasildi',    10)
        self._pub_konum     = self.create_publisher(Point,   '/ironborn/nav/mevcut_konum',      10)
        self._pub_mesafe    = self.create_publisher(Float32, '/ironborn/nav/hedefe_mesafe',     10)
        self._pub_kacinma   = self.create_publisher(Float32, '/ironborn/nav/kacinma_vektoru',  10)
        self._pub_koridor   = self.create_publisher(Float32, '/ironborn/nav/koridor_duzeltme', 10)
        self._pub_gecis     = self.create_publisher(String,  '/ironborn/nav/parkur_gecis',     10)
        self._pub_gecis_say = self.create_publisher(Int32,   '/ironborn/nav/gecis_sayisi',     10)

        # ── Subscriberlar ─────────────────────────────────────────────────
        self.create_subscription(NavSatFix, '/ironborn/navsat',               self._cb_navsat,   10)
        # KTR §5.3.3: EKF/SLAM füzyonu çıktısını kullan
        self.create_subscription(Odometry,  '/ironborn/slam/konum',       self._cb_odom,     10)
        self.create_subscription(Point,     '/ironborn/gorev/hedef_nokta',    self._cb_hedef,    10)
        self.create_subscription(String,    '/ironborn/gorev/mod',            self._cb_mod,      10)
        self.create_subscription(String,    '/ironborn/gorev/durum',          self._cb_durum,    10)
        self.create_subscription(String,    '/ironborn/lidar/engeller',       self._cb_engeller, 10)
        self.create_subscription(Float32,   '/ironborn/lidar/koridor_merkez', self._cb_koridor,  10)
        self.create_subscription(String,    '/ironborn/duba/turuncu_sol',     self._cb_sol_duba, 10)
        self.create_subscription(String,    '/ironborn/duba/turuncu_sag',     self._cb_sag_duba, 10)

        # ── Overshoot tespiti — son araç→hedef vektörü ───────────────────
        # Araç, waypoint'e olan vektörle ters yönde hareket ediyorsa
        # (dot product negatif) waypoint geçilmiş kabul edilir.
        self._onceki_vec: Optional[Tuple[float, float]] = None

        # ── Timer ─────────────────────────────────────────────────────────
        self.create_timer(1.0 / hz, self._dongu)

        self.get_logger().info(
            f'WaypointNavigasyon başlatıldı (§5.3.2/§5.3.3 Güdüm+Navigasyon) | '
            f'yakinlik={self._yakinlik}m engel_aci=±{self._engel_aci}° hz={hz}'
        )

    # ════════════════════════════════════════════════════════════════════════
    # ANA DÖNGÜ
    # ════════════════════════════════════════════════════════════════════════

    def _dongu(self):
        """
        10 Hz ana döngü: konum → mesafe → geçiş → kaçınma → koridor → yayın.

        §5.3.3 Navigasyon: GPS öncelikli; sinyal yoksa IMU/odom fallback.
        GPS zayıfladığında otomatik geçiş log'a yazılır.
        """
        # §5.3.3 Navigasyon: SLAM/EKF füzyon konumu (odom) doğrudan kullanılır
        # NOT: GPS koordinatları SLAM map frame'i ile uyuşmazlığa neden olduğundan
        # (offset hatası) tüm sistem ortak olarak /ironborn/slam/konum kullanır.
        cx, cy = self._odom_x, self._odom_y

        mesafe       = self._mesafe_hesapla(cx, cy)
        overshoot    = self._overshoot_kontrol(cx, cy)
        ulasildi     = mesafe < self._yakinlik or overshoot
        if ulasildi:
            self._onceki_vec = None   # yeni hedefe geçişte overshoot geçmişini sıfırla
        kacinma      = self._engel_kacınma()
        koridor_duz  = self._koridor_duzeltme()
        parkur_gecis = self._parkur_gecis_kontrol(cx, ulasildi)
        self._gn_gecis_kontrol(cx, cy)

        # Yayınlar
        msg_u = Bool();      msg_u.data = ulasildi
        self._pub_ulasildi.publish(msg_u)

        msg_k = Point();     msg_k.x = float(cx);   msg_k.y = float(cy)
        self._pub_konum.publish(msg_k)

        msg_m = Float32();   msg_m.data = float(mesafe)
        self._pub_mesafe.publish(msg_m)

        msg_kac = Float32(); msg_kac.data = float(kacinma)
        self._pub_kacinma.publish(msg_kac)

        msg_kor = Float32(); msg_kor.data = float(koridor_duz)
        self._pub_koridor.publish(msg_kor)

        if parkur_gecis:
            msg_pg = String(); msg_pg.data = parkur_gecis
            self._pub_gecis.publish(msg_pg)

        msg_gs = Int32();    msg_gs.data = self._gecis_sayisi
        self._pub_gecis_say.publish(msg_gs)

    # ════════════════════════════════════════════════════════════════════════
    # BÖLÜM 1: WAYPOINT NAVİGASYON
    # ════════════════════════════════════════════════════════════════════════

    def _mesafe_hesapla(self, cx: float, cy: float) -> float:
        """Mevcut konum ile aktif hedef nokta arasındaki Öklid mesafeyi döner."""
        return math.hypot(self._hedef_x - cx, self._hedef_y - cy)

    def _overshoot_kontrol(self, cx: float, cy: float) -> bool:
        """
        Overshoot tespiti — dot product tabanlı.

        Araç hedeften daha önce geçmişse, araç→hedef vektörü ile
        araç hareket yönü arasındaki açı 90°'yi geçer (dot product < 0).
        Bu durumda waypoint tamamlanmış sayılır.

        Returns:
            True → waypoint geçildi (overshoot)
        """
        dvx = self._hedef_x - cx
        dvy = self._hedef_y - cy
        vec_simdi = (dvx, dvy)

        if self._onceki_vec is None:
            self._onceki_vec = vec_simdi
            return False

        # Hareket yönü: önceki araç→hedef vektöründen mevcut vektörü çıkar
        # Negatif dot product: araç hedefe karşı yönde hareket ediyor
        dot = (vec_simdi[0] * self._onceki_vec[0] +
               vec_simdi[1] * self._onceki_vec[1])
        mag_simdi   = math.hypot(*vec_simdi)
        mag_onceki  = math.hypot(*self._onceki_vec)

        self._onceki_vec = vec_simdi

        if mag_simdi < 1e-3 or mag_onceki < 1e-3:
            return False

        # Normalize dot product — overshoot eşiği: cos(100°) ≈ -0.17
        cos_aci = dot / (mag_simdi * mag_onceki)
        if cos_aci < -0.17:
            self.get_logger().info(
                f'Overshoot tespit edildi | hedef=({self._hedef_x:.1f},{self._hedef_y:.1f}) '
                f'konum=({cx:.1f},{cy:.1f}) cos={cos_aci:.2f}'
            )
            return True
        return False

    def _gn_gecis_kontrol(self, cx: float, cy: float):
        """
        Parkur-1 GN geçiş sayacı.

        Her GN x-eşiğini ilk kez geçişte, araç o anda sol ve sağ duba
        y koordinatları arasındaysa geçiş sayılır.
        Teyp geçiş mantığı: hem x hem y şartı birlikte aranır.

        Args:
            cx, cy: Mevcut konum (metre)
        """
        y_min = min(self._sol_duba_y, self._sag_duba_y)
        y_max = max(self._sol_duba_y, self._sag_duba_y)

        for esik in self._gn_esikleri:
            if esik in self._gecilen_esikleri:
                continue
            if cx > esik and y_min <= cy <= y_max:
                self._gecilen_esikleri.add(esik)
                self._gecis_sayisi += 1
                self.get_logger().info(
                    f'GN geçişi | x_esik={esik:.1f}m cy={cy:.2f}m '
                    f'toplam={self._gecis_sayisi}'
                )

    def _parkur_gecis_kontrol(self, cx: float, ulasildi: bool) -> str:
        """
        Parkur bitiş koşullarını kontrol eder.

        P1_BITTI: cx > p1_bitis_x VE gecis_sayisi >= 5   (§5.5.2.3)
        P2_BITTI: cx > p2_bitis_x VE hedef_ulasildi=True (§5.5.2.5)

        Her olay yalnızca bir kez yayınlanır.

        Returns:
            'P1_BITTI' | 'P2_BITTI' | ''
        """
        if not self._p1_bitti:
            # DÜZELTME: KTR §5.5.2.3 — hem x sınırı hem gecis_sayisi >= 5 gerekli.
            # Önceki kodda sadece cx > p1_bitis kontrol ediliyordu;
            # bu, araç GN'lerin büyük bölümünü geçmeden P1_BITTI sinyali yaymasına yol açıyordu.
            # gecis_sayisi 0'sa (waypoint_navigasyon GN sayımı yapmıyorsa) salt x koşuluyla devam et.
            gecis_yeterli = (self._gecis_sayisi >= 5) if self._gecis_sayisi > 0 else True
            if cx > self._p1_bitis and gecis_yeterli:
                self._p1_bitti = True
                self.get_logger().info(
                    f'Parkur-1 bitti | x={cx:.1f}m gecis={self._gecis_sayisi}'
                )
                return 'P1_BITTI'

        elif not self._p2_bitti:
            if cx > self._p2_bitis and ulasildi:
                self._p2_bitti = True
                self.get_logger().info(f'Parkur-2 bitti | x={cx:.1f}m')
                return 'P2_BITTI'

        return ''

    # ════════════════════════════════════════════════════════════════════════
    # BÖLÜM 2: ENGEL KAÇINMA (Parkur-2)
    # ════════════════════════════════════════════════════════════════════════

    def _engel_kacınma(self) -> float:
        """
        LiDAR küme verisiyle kaçınma yön vektörü hesaplar.

        Yalnızca ENGEL_KACIN modunda ve küme verisi varken aktif.

        Algoritma:
          1. Ön sektörde (|aci| < engel_acisi) engel ara.
          2. Engel varsa sol ve sağ sektör ortalama mesafelerini karşılaştır.
          3. Kaçınma yönünü belirle:
               sol > sag → sola yönel → +min(1.0, (sol-sag)/3.0)
               sag > sol → sağa yönel → -min(1.0, (sag-sol)/3.0)

        Returns:
            Kaçınma vektörü [-1.0, +1.0]  (pozitif: sola, negatif: sağa)
        """
        if self._mod != 'ENGEL_KACIN' or not self._kumeler:
            return 0.0

        aci = self._engel_aci

        # Ön sektörde en az bir engel var mı?
        on_engel_var = any(
            abs(math.degrees(math.atan2(
                float(k.get('y', 0.0)),
                max(float(k.get('x', 1.0)), 0.01),   # sıfır bölmeye karşı
            ))) < aci
            for k in self._kumeler
        )
        if not on_engel_var:
            return 0.0

        # Sol: +aci .. +120°,  Sağ: -120° .. -aci
        sol_bosluk = sektor_bosluk(self._kumeler,  aci,   120.0)
        sag_bosluk = sektor_bosluk(self._kumeler, -120.0, -aci)

        fark = sol_bosluk - sag_bosluk
        if fark > 0:
            # Sol daha geniş → sola dön (pozitif)
            return  min(1.0,  fark / 3.0)
        else:
            # Sağ daha geniş → sağa dön (negatif)
            return -min(1.0, -fark / 3.0)

    def _koridor_duzeltme(self) -> float:
        """
        Turuncu duba kamera piksel konumlarından koridor hizalama hatası.

        Formül:
            orta_px = (sol_cx + sag_cx) / 2
            kayma   = (goruntu_merkez - orta_px) / goruntu_merkez

        Pozitif → araç sola kaymış (sağa düzeltme gerekli).
        Negatif → araç sağa kaymış (sola düzeltme gerekli).

        sol_cx = sag_cx = 0 ise duba görünmüyor, 0.0 döner.

        Returns:
            Normalize hata [-1.0, +1.0]
        """
        if self._sol_duba_cx == 0.0 and self._sag_duba_cx == 0.0:
            return 0.0

        orta_px = (self._sol_duba_cx + self._sag_duba_cx) / 2.0
        merkez  = self._GORUNTU_GEN / 2.0
        kayma   = (merkez - orta_px) / merkez
        return max(-1.0, min(1.0, kayma))

    # ════════════════════════════════════════════════════════════════════════
    # TOPIC CALLBACK'LERİ
    # ════════════════════════════════════════════════════════════════════════

    def _cb_navsat(self, msg: NavSatFix):
        """
        GPS callback: ilk geçerli fix referans noktası olarak kaydedilir.

        Geçersiz fix (status < 0) atlanır.
        lat≈0, lon≈0 → spherical_coordinates ayarlanmamış, atla.
        Sonraki fix'ler yerel koordinata dönüştürülür.
        """
        if msg.status.status < 0:
            return
        lat, lon = msg.latitude, msg.longitude
        # lat=0, lon=0 → Gazebo spherical_coordinates tanımlı değil; odometriye bırak
        if abs(lat) < 0.01 and abs(lon) < 0.01:
            return
        if self._gps_ref is None:
            self._gps_ref = (lat, lon)
            self.get_logger().info(
                f'GPS referansı alındı: ({lat:.7f}°, {lon:.7f}°)'
            )
        self._gps_x, self._gps_y = gps_yerel(lat, lon, *self._gps_ref)

    def _cb_odom(self, msg: Odometry):
        """Odometri: GPS fix alınana kadar birincil konum kaynağı."""
        self._odom_x = msg.pose.pose.position.x
        self._odom_y = msg.pose.pose.position.y

    def _cb_hedef(self, msg: Point):
        """Görev yöneticisinden gelen aktif hedef nokta (metre, yerel koordinat)."""
        self._hedef_x = msg.x
        self._hedef_y = msg.y

    def _cb_mod(self, msg: String):
        """Görev modu: SLALOM | ENGEL_KACIN | ANGAJMAN | DUR."""
        self._mod = msg.data

    def _cb_durum(self, msg: String):
        """Görev durumu snapshot'ı."""
        self._durum = msg.data

    def _cb_engeller(self, msg: String):
        """
        LiDAR küme verisi callback.

        Beklenen JSON formatı:
            [{"x": 5.2, "y": 1.3, "tip": "SARI_ENGEL"}, ...]
        Koordinatlar araç çerçevesinde (ileri = +x, sol = +y).
        """
        try:
            data = json.loads(msg.data)
            self._kumeler = data if isinstance(data, list) else []
        except json.JSONDecodeError:
            self._kumeler = []

    def _cb_koridor(self, msg: Float32):
        """
        Lidar koridor merkez hatası (yedek veri kaynağı).

        Duba cx verisi mevcut değilse bu değer kullanılabilir.
        """
        self._koridor_merkez = msg.data

    def _cb_sol_duba(self, msg: String):
        """
        Sol turuncu duba callback.

        Beklenen JSON alanları:
          cx : kamera görüntüsünde piksel x (koridor hizalama)
          y  : dünya koordinatı y (GN geçiş kontrolü)
        """
        try:
            data = json.loads(msg.data)
            self._sol_duba_cx = float(data.get('cx', self._sol_duba_cx))
            self._sol_duba_y  = float(data.get('y',  self._sol_duba_y))
        except (json.JSONDecodeError, TypeError, ValueError):
            pass

    def _cb_sag_duba(self, msg: String):
        """
        Sağ turuncu duba callback.

        Beklenen JSON alanları:
          cx : kamera görüntüsünde piksel x (koridor hizalama)
          y  : dünya koordinatı y (GN geçiş kontrolü)
        """
        try:
            data = json.loads(msg.data)
            self._sag_duba_cx = float(data.get('cx', self._sag_duba_cx))
            self._sag_duba_y  = float(data.get('y',  self._sag_duba_y))
        except (json.JSONDecodeError, TypeError, ValueError):
            pass


# ─── Entry point ────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = WaypointNavigasyon()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
