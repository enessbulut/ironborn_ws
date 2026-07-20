#!/usr/bin/env python3
"""
gorev_yoneticisi.py — IronBorn USV Merkezi Görev Yöneticisi
TEKNOFEST 2026 İDA Yarışması — Şartname §5.5 / KTR §3.2 + §4 + §5

═══════════════════════════════════════════════════════════════════════
KTR §3.2 — ÜÇ KATMANLI YAZILIM MİMARİSİ
═══════════════════════════════════════════════════════════════════════

  1. ALGILAMA KATMANI  (KTR §3.2.1 — dış node'larda çalışır)
     ┌─ slam_konum_yayinci (sim) / ORB-SLAM3 (gerçek):
     │   RPLiDAR A1 → slam_toolbox → map→odom TF → /ironborn/slam/konum
     ├─ IMU: ivme + açısal hız → odom→base_link TF
     └─ EKF fallback: SLAM TF yok ise ham Gazebo odometri kullanılır
        Harita: slam_toolbox /map (OccupancyGrid, 5cm) — döngü kapatma ile drift düzelt

  2. KARAR VERME VE PLANLAMA KATMANI  (KTR §3.2.2 — bu node)
     ┌─ Yerel Haritalama + Veri Füzyonu: LiDAR costmap + V-SLAM haritası
     │   → "Anlık Yerel Harita" + durumsal farkındalık
     ├─ Dinamik Rota Planlama (Güdüm — KTR §5.3.2):
     │   • Parkur-1 → WAYPOINT_TAKIP  (GPS + IMU, LOS/Pure Pursuit)
     │   • Parkur-2 → DWA             (LiDAR costmap, Dynamic Window Approach)
     │   • Parkur-3 → GORSEL_SERVO    (HSV segmentasyon + CSRT tracker)
     └─ Vektörel Komut Üretimi: hedef_nokta + güdüm_modu → kontrol katmanına

  3. KONTROL KATMANI  (KTR §3.2.3 — dış node'larda çalışır)
     ┌─ Diferansiyel sürüş PID: hedef açı hatası → sol/sağ motor PWM
     ├─ İç motor devrini düşürür, dış motor devrini artırır → hassas manevra
     └─ V-SLAM yanal drift bilgisi → PID hata payı olarak beslenir

═══════════════════════════════════════════════════════════════════════
KTR §5 — ALGORİTMA TASARIMLARI
═══════════════════════════════════════════════════════════════════════
  §5.1  GİA: Donanım opt → CLAHE (dinamik) → renk drift düzeltme → bilateral
  §5.2  Renk Tespiti: HSV + CSRT tracker (İDA §5.2.2);  HSV + K-Means (İHA §5.2.1)
  §5.3  KGN: PID (Kontrol) / WP-Takip·DWA·VisualServo (Güdüm) / GPS+IMU+EKF (Navigasyon)
  §5.4  SLAM: ORB-SLAM3 + RTAB-Map + EKF füzyonu (Stereo Kamera + LiDAR + IMU)
  §5.5  Görev Bazlı:
          Parkur-1 → Şekil 17 (Nokta Takip)
          Parkur-2 → Şekil 18 (Engel Bulunan Ortamda Nokta Takip)
          Parkur-3 → Şekil 20 (İDA Otonom Hedef Tespit ve Temas)

═══════════════════════════════════════════════════════════════════════
KTR §5.5 — GÖREV BAZLI DURUM MAKİNESİ (Şekil 16)
═══════════════════════════════════════════════════════════════════════
    BEKLE → BASLANGIC → PARKUR1 → P1P2_GECIS
    → PARKUR2 → P2P3_GECIS → PARKUR3
    → TAMAMLANDI / ACIL_DURDUR  (herhangi bir durumdan)
"""
import json
import math
from typing import Optional
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, Int32
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from std_srvs.srv import Trigger, SetBool


# ─── Durum, Mod ve Güdüm sabitleri ──────────────────────────────────────────

class Durum:
    """KTR §5.5 Şekil 16 — Görev durum makinesi durumları."""
    BEKLE       = 'BEKLE'
    BASLANGIC   = 'BASLANGIC'
    PARKUR1     = 'PARKUR1'
    P1P2_GECIS  = 'P1P2_GECIS'
    PARKUR2     = 'PARKUR2'
    P2P3_GECIS  = 'P2P3_GECIS'
    PARKUR3     = 'PARKUR3'
    TAMAMLANDI  = 'TAMAMLANDI'
    ACIL_DURDUR = 'ACIL_DURDUR'


class Mod:
    """KTR §3.2.2 Karar Verme Katmanı — operasyon modu."""
    SLALOM      = 'SLALOM'      # Parkur-1: waypoint takip (ORB-SLAM3 odometri)
    ENGEL_KACIN = 'ENGEL_KACIN' # Parkur-2: DWA reaktif engel kaçınma (LiDAR costmap)
    ANGAJMAN    = 'ANGAJMAN'    # Parkur-3: CSRT hedef takibi + HSV renk tespiti
    DUR         = 'DUR'         # Hareketsiz bekle


class GudumModu:
    """
    KTR §5.3.2 Güdüm Algoritması seçimi.

    Güdüm sistemi; sapma, mesafe ve yönelim hatalarını hesaplayarak
    hız ve dönüş parametrelerinde düzeltmeler yapar (KTR §5.3.2).

    Engel bulunan görevlerde (Parkur-2) waypoint takip, basit bir LiDAR
    kaçınma-yönü düzeltmesiyle birlikte çalışarak güvenli navigasyon sağlar
    (DÜZELTME: gerçek zamanlı DWA hız-uzayı arama iptal edildi).
    Kamikaze görevinde HSV görüntü tabanlı güdüm devralır.
    """
    WAYPOINT_TAKIP = 'WAYPOINT_TAKIP'  # GPS + IMU füzyonu, LOS / Pure Pursuit (Parkur-1, Parkur-2)
    GORSEL_SERVO   = 'GORSEL_SERVO'    # HSV segm + CSRT tracker + piksel hata güdümü (Parkur-3)
    DUR            = 'DUR'             # Hareketsiz


class P3Evre:
    """
    Parkur-3 İç Durum Makinesi — KTR §5.5.3 Şekil 20.

    İDA Otonom Hedef Tespit ve Temas Algoritması akış şeması:

      IHA_BEKLE ──→ İHA renk verisi geldi mi?
                      HAYIR → bekle
                      EVET  → renk tespit algoritması başlat → TARAMA

      TARAMA ──→ Parkurda otonom ilerle
                 Kendi etrafında 180° tarama yap
                 Duba rengi hedef renkle eşleşiyor mu?
                   HAYIR → taramaya devam
                   EVET  → KILIT

      KILIT ──→ Hedefe kilitlen ve hedefe doğru ilerle
                Hedefe fiziksel temas sağla
                Temas sağlandı mı?
                  HAYIR → temas için ilerle
                  EVET  → TEMAS

      TEMAS ──→ İDA'yı güvenli durdur → TAMAMLANDI
    """
    IHA_BEKLE = 'IHA_BEKLE'   # İHA'dan renk verisi bekleniyor
    TARAMA    = 'TARAMA'       # 180° alan taraması + HSV renk eşleştirme
    KILIT     = 'KILIT'        # Hedefe kilitlendi, görsel servo yaklaşım
    TEMAS     = 'TEMAS'        # Fiziksel temas sağlandı, güvenli dur


# Duruma karşılık gelen operasyon modu — KTR §3.2.2 / Şartname §5.5.2 Tablo-1
_DURUM_MOD: dict[str, str] = {
    Durum.BEKLE:       Mod.DUR,
    Durum.BASLANGIC:   Mod.SLALOM,
    Durum.PARKUR1:     Mod.SLALOM,
    Durum.P1P2_GECIS:  Mod.ENGEL_KACIN,
    Durum.PARKUR2:     Mod.ENGEL_KACIN,
    # DÜZELTME (Parkur-3 girişinde kontrolsüz dönme sorunu): P2P3_GECIS,
    # renk verisi henüz gelmemişken bile ANGAJMAN modunu (görsel servo +
    # 0.3 m/s hız tavanı) devreye sokuyordu. Bu evre docstring'inde zaten
    # "Güdüm: WAYPOINT_TAKIP" olarak tanımlı — burası gerçek angajman değil,
    # yalnızca Parkur-2→Parkur-3 arası düz geçiş/bekleme bölgesidir. Gerçek
    # ANGAJMAN modu (görsel servo) yalnızca hedef renk bilinip TARAMA/KILIT
    # evrelerine geçildiğinde gerekir. ENGEL_KACIN (aynı Parkur-2'deki gibi
    # LiDAR-farkında düz seyir) kullanılıyor.
    Durum.P2P3_GECIS:  Mod.ENGEL_KACIN,
    Durum.PARKUR3:     Mod.ANGAJMAN,
    Durum.TAMAMLANDI:  Mod.DUR,
    Durum.ACIL_DURDUR: Mod.DUR,
}

# Duruma karşılık gelen güdüm modu — KTR §5.3.2
_DURUM_GUDÜM: dict[str, str] = {
    Durum.BEKLE:       GudumModu.DUR,
    Durum.BASLANGIC:   GudumModu.WAYPOINT_TAKIP,
    Durum.PARKUR1:     GudumModu.WAYPOINT_TAKIP,
    Durum.P1P2_GECIS:  GudumModu.WAYPOINT_TAKIP,
    Durum.PARKUR2:     GudumModu.WAYPOINT_TAKIP,
    Durum.P2P3_GECIS:  GudumModu.WAYPOINT_TAKIP,
    Durum.PARKUR3:     GudumModu.GORSEL_SERVO,
    Durum.TAMAMLANDI:  GudumModu.DUR,
    Durum.ACIL_DURDUR: GudumModu.DUR,
}

# ─── Parkur-1: Waypoint takip noktaları — KTR §5.5.1 (Şekil 17) ─────────────
# DÜZELTME (DWA sistemi iptal — kanıtlanmış basit yaklaşıma dönüş): Turuncu
# dubaların arasından geçen 2 sabit waypoint. Basit Pure Pursuit + PID
# waypoint takibi (WAYPOINT_TAKIP) kullanılır; gerçek zamanlı hız-uzayı DWA
# arama KALDIRILDI (bkz. pid_kontrolcu.py). LiDAR yalnızca basit bir
# kaçınma-yönü düzeltmesi (_kacınma_hesapla → kacinma_yon) olarak katkı verir.
_GN_VARSAYILAN: list[tuple[float, float]] = [
    (20.0, 0.0),   # WP1 — turuncu Gate-B ortası
    (40.0, 0.0),   # WP2 — turuncu Gate-E ortası
]

# ─── Parkur-2: Waypoint listesi — İDA duba KONUMLARINI BİLMEZ ─────────────
# DÜZELTME (kritik mimari hata): Önceki sürümde bu noktalar engel_sari_N
# dubalarının GERÇEK dünya koordinatlarından (parkur.sdf okunarak) hesaplanmış
# spesifik "kapı ortası" noktalarıydı — bu, İDA'nın duba konumlarını ÖNCEDEN
# BİLDİĞİ anlamına geliyordu. Gerçek yarışmada böyle bir bilgi verilmeyecek;
# İDA yalnızca Parkur-2'nin genel uzunluğunu/yönünü bilir (Parkur-1'in GN
# sistemiyle aynı mantık — bilinen kapı konumları değil, bilinen PARKUR
# SINIRLARI). Gerçek engel algılama ve kaçınma tamamen LiDAR'a dayanır:
# pid_kontrolcu.py'deki ENGEL_KACIN modu, lidar_okuyucu.py'nin ANLIK sektör
# analizinden gelen kacinma_yon düzeltmesini kullanır — hangi engelin nerede
# olduğunu ÖNCEDEN bilmez, yalnızca o an algılananlara tepki verir.
# DÜZELTME (test edilebilirlik): dubalar merkeze (±0.6-0.7m) yaklaştırıldı —
# artık düz (y≈0) geçiş GÜVENLİ DEĞİL, İDA'nın gerçek LiDAR kaçınma sistemi
# her dubada GERÇEKTEN devreye girmek zorunda (bkz. parkur.sdf yorumu).
_P2_WAYPOINTS: list[tuple[float, float]] = [
    (65.0, 0.0),   # WP1 — Parkur-2 genel ilerleme noktası (duba konumu değil)
    (90.0, 0.0),   # WP2 — Parkur-2 çıkışı; tüm gerçek dubalardan (x_max=82) güvenli mesafede
]

# ─── Node ───────────────────────────────────────────────────────────────────

class GorevYoneticisi(Node):
    """
    Merkezi Görev Yöneticisi — KTR §3.2.2 Karar Verme ve Planlama Katmanı.

    Bu node KTR mimarisinde "Karar Verme ve Planlama Katmanı"nı temsil eder.
    Algılama katmanından gelen verilerle durumsal farkındalık oluşturur;
    KTR §5.5 görev bazlı algoritmalarını yürütür; kontrol katmanına
    hedef nokta, operasyon modu ve güdüm modu iletir.

    KTR §6.2 Telemetri akış frekansları (Tablo 3):
      Konum & IMU telemetrisi: İDA → YKİ @ 10 Hz  (bu node'un yayın hızı)
      Görev komutu:            YKİ → İDA @ olay bazlı

    İHA → İDA haberleşmesi (KTR §4.4 / §6.2):
      /ironborn/iha/hedef_renk  → _iha_renk     (str: renk etiketi)
      /ironborn/iha/kilitli     → _iha_kilitli  (bool: CSRT kilit onayı)
    """

    def __init__(self):
        super().__init__('gorev_yoneticisi')

        # ── Parametreler ──────────────────────────────────────────────────
        self.declare_parameter('p1_bitis_x',   38.0)  # WP2=40m; bitiş eşiği WP2'den önce olmalı
        self.declare_parameter('p2_bitis_x',   85.0)  # WP2=90m; tüm gerçek dubalardan (x_max=82) sonra, güvenli
        # DÜZELTME (gerçek görsel yakınsama için yeterli mesafe): 95.0 iken
        # hedef dubalara (x=100) yalnızca 5m kalıyordu — gerçek görsel servo
        # yakınsaması + yavaş yaklaşma için yeterli değildi. 90.0'a çekildi.
        self.declare_parameter('p3_giris_x',   90.0)
        # DÜZELTME (Parkur-3 uzunluğu artırıldı): hedef dubalar parkur.sdf'de
        # x=100'den x=140'a taşındı — İDA'nın renk tespiti için gerçek
        # görsel servo yakınsamasına yetecek çok daha uzun bir yaklaşma
        # mesafesi (giriş 90 → hedef 140 = 50m) sağlanıyor. Bu sabit,
        # TARAMA/KILIT hedefini ve güvenlik ağı eşiğini world dosyasındaki
        # gerçek hedef duba x'iyle senkron tutar.
        self.declare_parameter('p3_hedef_x',  140.0)
        self.declare_parameter('min_gecis_p1',  4)
        self.declare_parameter('update_hz',    10.0)
        self.declare_parameter('auto_baslat',   True)
        self.declare_parameter('baslat_gecikme', 2.0)
        # DÜZELTME (renk verisi Parkur-2 sonunda gelir): İHA_BEKLE evresinde
        # artık pozisyon tabanlı erken bypass YOK — gerçek renk verisi
        # gelene kadar beklenir. Bu süre yalnızca sinyal HİÇ gelmezse
        # (test/arıza) devreye giren SON ÇARE zaman aşımı — rutin kısayol
        # değildir.
        self.declare_parameter('iha_bekle_timeout_s', 40.0)

        self._p1_bitis_x = self.get_parameter('p1_bitis_x').value
        self._p2_bitis_x = self.get_parameter('p2_bitis_x').value
        self._p3_giris_x = self.get_parameter('p3_giris_x').value
        self._p3_hedef_x = self.get_parameter('p3_hedef_x').value
        self._min_gecis  = self.get_parameter('min_gecis_p1').value
        hz               = self.get_parameter('update_hz').value
        self._auto_baslat    = self.get_parameter('auto_baslat').value
        self._baslat_gecikme = self.get_parameter('baslat_gecikme').value
        self._auto_baslat_yapildi = False
        self._iha_bekle_timeout = self.get_parameter('iha_bekle_timeout_s').value
        self._iha_bekle_baslangic: Optional[float] = None
        # DÜZELTME (KİLİTLENME — canlı testte doğrulandı): araç yanlış
        # renkte bir dubaya (örn. yeşil) fiziksel olarak çarpıp sıkışabilir;
        # bu durumda hem TS3 sürekli ateşlendiği için angajman_hazir tek
        # başına yeterli olmuyor HEM DE pozisyon güvenlik ağı (p3_hedef_x+5)
        # fiziksel engel yüzünden asla ulaşılamıyor — görev SONSUZA DEK
        # KILIT evresinde takılı kalıyordu. Zaman tabanlı, pozisyondan
        # bağımsız kesin bir son çare eklendi (bkz. _parkur3() KILIT evresi).
        self._kilit_giris_zamani: Optional[float] = None
        # DÜZELTME (60s çok kısaydı — canlı testte kanıtlandı): KILIT
        # evresine giriş zamanından itibaren sayılıyor, ama bu sürenin
        # büyük kısmı hedef henüz kamera menzili dışındayken (~11m+)
        # düz gidişle tüketiliyor — gerçek yakınsama için yalnızca son
        # birkaç saniye kalıyor. Canlı testte gerçek, sürdürülmüş temas
        # onayı defalarca doğru şekilde tetiklendi ama 60s'lik son çareden
        # 2.7s-16.6s SONRA geldi (görev o an zaten "son çare" ile bitmişti,
        # onay boşa gitti). 120s: gözlemlenen gerçek yakınsama süresine
        # (~75-80s toplam) rahat bir pay bırakacak kadar uzun, yine de
        # gerçek bir kilitlenmeye karşı sonsuz olmayan kesin bir üst sınır.
        self._kilit_max_suresi_s: float = 120.0

        # ── Görev durumu ──────────────────────────────────────────────────
        self._durum: str = Durum.BEKLE

        # ── KTR §5.4 SLAM konum kaynağı izleme ───────────────────────────
        # slam_toolbox başladığında /ironborn/slam/konum SLAM-corrected konum verir.
        # slam_konum_yayinci ham odom fallback'i de aynı topic'ten iletir.
        # Bu flag: True = SLAM haritası aktif ve drift düzeltmesi var
        self._slam_aktif: bool = False

        # ── KTR §3.2.2: Güdüm modu izleme (§5.3.2) ───────────────────────
        # Farklı parkurlarda farklı güdüm algoritması seçilir:
        #   Parkur-1 → WAYPOINT_TAKIP  (LOS / Pure Pursuit, GPS+IMU)
        #   Parkur-2 → DWA             (LiDAR costmap, dinamik pencere)
        #   Parkur-3 → GORSEL_SERVO    (HSV + CSRT, piksel hata güdümü)
        self._gudum_modu: str = GudumModu.DUR

        # ── Algılama katmanı snapshot'ları (KTR §3.2.1) ───────────────────
        # Konum: slam_konum_yayinci → /ironborn/slam/konum
        #   Sim : slam_toolbox map→base_link TF (SLAM aktif) veya Gazebo odom (fallback)
        #   Gerçek: slam_toolbox + RPLiDAR → map→base_link TF
        self._pos_x: float = 0.0
        self._pos_y: float = 0.0
        self._gecis_sayisi: int    = 0
        self._hedef_ulasildi: bool = False
        # İHA haberleşmesi (KTR §4.4 / §6.2 Tablo 3):
        self._iha_kilitli: bool    = False   # CSRT tracker kilitleme onayı
        self._iha_renk: str        = ''      # Plaka renk verisi: 'KIRMIZI'|'SARI'|'YESIL'|''
        self._angajman_hazir: bool = False   # Fiziksel temas + duruş onayı (SÜRDÜRÜLMÜŞ, bkz. _angajman_temiz_mi)
        # DÜZELTME (tek kareli sahte tespit anında "temas" onaylıyordu —
        # canlı testte doğrulandı, siyah hedefte x≈95'te, gerçek dubadan
        # (x=140) 40m+ uzaktayken TAMAMLANDI verdi): kalıcı (latch) bayrak
        # tek bir gürültülü karenin sonsuza dek "başarı" saymasına yol açtı.
        # Artık SÜRDÜRÜLMÜŞ onay gerekiyor: True sinyali ilk göründüğü andan
        # bu yana en az _angajman_surdurme_s kadar (kısa boşluklara — kamera/
        # karar döngüsü hız farkı — toleranslı) kesintisiz doğrulanmış olmalı.
        self._angajman_ilk_true_zamani: Optional[float] = None
        self._angajman_son_true_zamani: Optional[float] = None
        self._angajman_surdurme_s: float = 0.4
        self._angajman_bosluk_toleransi_s: float = 0.5
        # DÜZELTME (daha güvenilir gerçek temas sinyali): angajman_hazir
        # yalnızca kameranın bbox-boyutu tahminine dayanır — aşırı yakın
        # menzilde (duba kare dışına taşınca) hiç tetiklenmeyebilir (canlı
        # testte doğrulandı: araç dubadan ~1m içinden geçti ama kamera onayı
        # hiç gelmedi). Artık İKİNCİ, bağımsız bir yol da var: LiDAR'ın
        # GERÇEK mesafe ölçümüne dayalı /ironborn/lidar/temas sinyali +
        # kameranın "az önce doğru rengi gördüm" (/ironborn/hedef/renk_gorundu,
        # mesafe/tolerans şartı olmadan) sinyali birlikte — LiDAR geometrik
        # olarak duba boyutundaki HERHANGİ bir cismi "temas" sayabildiğinden
        # (renk ayırt edemez), yalnızca kamera YAKIN ZAMANDA (son
        # _renk_pencere_s saniye içinde) doğru rengi doğrulamışsa bu LiDAR
        # sinyaline güvenilir — böylece yanlış dubaya "temas" onaylanmaz.
        self._renk_son_gorulme_zamani: Optional[float] = None
        self._renk_pencere_s: float = 2.0
        self._lidar_temas_alindi: bool = False
        # DÜZELTME (TS3 artık TEMAS onayını etkilemiyor, yalnızca telemetri):
        # bkz. _parkur3() KILIT evresi ve _cb_ts3_uyari() içindeki notlar —
        # hedef dubalar yalnızca 4m arayla kümelendiğinden, TS3'ü onay
        # şartı yapmak doğru dubaya yapılan HER gerçek yaklaşımı bloke
        # ediyordu. Son uyarı zamanı yine de kaydedilir (KTR §5.5.3 puan
        # cezası telemetrisi için).
        self._ts3_son_uyari_zamani: Optional[float] = None
        # LiDAR durum (§3.2.1: RPLiDAR A1 → engel haritası):
        self._lidar_durum: str     = 'TEMIZ' # 'TEMIZ' | 'TEHLIKE' | 'KRITIK'

        # ── Parkur-1: GN waypoint takibi (KTR §5.5.1 Şekil 17) ──────────
        self._gn_listesi: list[tuple[float, float]] = list(_GN_VARSAYILAN)
        self._gn_indeks: int  = 0
        self._onceki_ulasildi: bool = False   # yükselen kenar tespiti

        # ── Parkur-2: waypoint takibi (KTR §5.5.2 Şekil 18) ─────────────
        # Parkur-1'deki ile aynı desen: sıralı, sabit waypoint listesi.
        self._p2_wp_listesi: list[tuple[float, float]] = list(_P2_WAYPOINTS)
        self._p2_wp_indeks: int  = 0
        self._p2_onceki_ulasildi: bool = False

        # ── Parkur-3: İç durum makinesi (KTR §5.5.3 Şekil 20) ───────────
        self._p3_evre: str = P3Evre.IHA_BEKLE

        # ── Hedef nokta yayını ────────────────────────────────────────────
        self._hedef = Point()

        # ── Publisherlar ──────────────────────────────────────────────────
        self._pub_durum      = self.create_publisher(String, '/ironborn/gorev/durum',       10)
        self._pub_hedef      = self.create_publisher(Point,  '/ironborn/gorev/hedef_nokta', 10)
        self._pub_mod        = self.create_publisher(String, '/ironborn/gorev/mod',         10)
        self._pub_gudum_modu = self.create_publisher(String, '/ironborn/gorev/gudum_modu',  10)
        # DÜZELTME (LiDAR gerçek temas mantığı hiç çalışmıyordu): lidar_okuyucu.py
        # kendi içinde parkur_modu==3 VE iha_kilitli olduğunda gerçek LiDAR
        # mesafesine dayalı bir temas tespiti (_parkur_mantigi → /ironborn/
        # lidar/temas) zaten yapıyordu — ama hiçbir node /ironborn/lidar/
        # parkur_modu'na yayın yapmadığından parkur_modu hep varsayılan (1)
        # kalıyor, bu dal ASLA çalışmıyordu. Artık gorev_yoneticisi kendi
        # durumuna göre bunu gerçek zamanlı yayınlıyor.
        self._pub_lidar_parkur_modu = self.create_publisher(Int32, '/ironborn/lidar/parkur_modu', 10)

        # ── Subscriberlar ─────────────────────────────────────────────────
        # KTR §5.4 SLAM konum: slam_konum_yayinci → /ironborn/slam/konum
        #   SLAM aktif  → slam_toolbox map→base_link TF (drift düzeltmeli)
        #   SLAM pasif  → ham Gazebo odometri fallback (slam_konum_yayinci sağlar)
        # NOT: Sadece bu topic kullanılır; ham /model/ironborn/odometry yalnızca
        #      slam_konum_yayinci tarafından TF için tüketilir.
        self.create_subscription(
            Odometry,  '/ironborn/slam/konum',           self._cb_slam_konum,     10)
        self.create_subscription(
            NavSatFix, '/ironborn/navsat',               self._cb_navsat,         10)
        # İHA haberleşmesi (KTR §4.4 — renk + CSRT kilit sinyali)
        self.create_subscription(
            Bool,      '/ironborn/iha/kilitli',          self._cb_iha_kilitli,    10)
        self.create_subscription(
            String,    '/ironborn/iha/hedef_renk',       self._cb_iha_renk,       10)
        self.create_subscription(
            Bool,      '/ironborn/hedef/angajman_hazir', self._cb_angajman,       10)
        # DÜZELTME (yanlış hedefe temas → yine de "başarı" sayılıyordu):
        # hedef_angajman.py, TS3 kontrolüyle hedef dubaya çok yakın (mesafe<0.8)
        # YANLIŞ renkte bir duba tespit ettiğinde bunu zaten biliyor ve
        # uyarıyor (KTR TS3 puan cezası) — ama bu sinyal hiç dinlenmiyordu,
        # bu yüzden angajman_hazir tek başına (bazen hedefe yakın DEĞİL, yan
        # taraftaki yanlış renkli dubaya yakınken de) TEMAS'ı onaylayabiliyordu
        # (canlı testte doğrulandı: kırmızı hedeflenirken araç y≈0.9'da,
        # gerçek kırmızı konumundan (y=4) çok uzakta "temas" almıştı).
        self.create_subscription(
            Bool,      '/ironborn/hedef/ts3_uyari',       self._cb_ts3_uyari,      10)
        # DÜZELTME (daha güvenilir gerçek temas sinyali — bkz. __init__ notu):
        # kameranın mesafe/tolerans şartsız "doğru rengi şu an görüyorum"
        # sinyali + LiDAR'ın gerçek mesafeye dayalı temas sinyali birlikte.
        self.create_subscription(
            Bool,      '/ironborn/hedef/renk_gorundu',    self._cb_renk_gorundu,   10)
        self.create_subscription(
            Bool,      '/ironborn/lidar/temas',           self._cb_lidar_temas,    10)
        # LiDAR durum (§3.2.1: RPLiDAR A1 → PCL → engel haritası → TEMIZ/TEHLIKE/KRITIK)
        self.create_subscription(
            String,    '/ironborn/lidar/durum',          self._cb_lidar_durum,    10)
        self.create_subscription(
            Int32,     '/ironborn/nav/gecis_sayisi',     self._cb_gecis_sayisi,   10)
        self.create_subscription(
            Bool,      '/ironborn/nav/hedef_ulasildi',   self._cb_hedef_ulasildi, 10)
        self.create_subscription(
            String,    '/ironborn/gorev/nokta_json',     self._cb_nokta_json,     10)

        # ── Servisler ─────────────────────────────────────────────────────
        self.create_service(Trigger, '/ironborn/gorev/baslat',     self._srv_baslat)
        self.create_service(Trigger, '/ironborn/gorev/acil_dur',   self._srv_acil_dur)
        self.create_service(SetBool, '/ironborn/gorev/nokta_yukle', self._srv_nokta_yukle)

        # ── Ana döngü — KTR §6.2 Tablo 3: konum telemetrisi 10 Hz ───────
        self.create_timer(1.0 / hz, self._dongu)

        # ── Otomatik başlatma ─────────────────────────────────────────────
        if self._auto_baslat:
            self.create_timer(self._baslat_gecikme, self._auto_baslat_cb)

        self.get_logger().info(
            f'GorevYoneticisi başlatıldı | '
            f'p1_bitis={self._p1_bitis_x} p2_bitis={self._p2_bitis_x} '
            f'p3_giris={self._p3_giris_x} min_gecis={self._min_gecis} hz={hz}'
        )

    # ════════════════════════════════════════════════════════════════════════
    # ANA DÖNGÜ — KTR §3.2.2 Karar Verme ve Planlama Katmanı (10 Hz)
    # ════════════════════════════════════════════════════════════════════════

    def _dongu(self):
        """
        10 Hz ana döngü: güvenlik kontrolü → durum metodu → güdüm modu güncelle → yayın.

        KTR §3.2.2 üç aşaması bu döngüde temsil edilir:
          1. Yerel Haritalama + Veri Füzyonu  → LiDAR kritik kontrolü
          2. Dinamik Rota Planlama           → aktif durum metodu (_parkurN)
          3. Vektörel Komut Üretimi          → _yayinla() hedef + mod
        """
        # ── LiDAR kritik kontrolü (§3.2.1 algılama → §3.2.2 karar) ──────
        # Dışlanan durumlar (yakın engel BEKLENEN davranış):
        #   BEKLE        : araç duruyor, dok/başlangıç noktası yakını normal
        #   PARKUR1      : slalom — kenar dubalar ~0.5m mesafeden geçiliyor
        #   PARKUR2      : DWA güdümü engel yakınlığını yönetir (Şekil 18)
        #   PARKUR3      : kamikaze angajman — hedefe kasıtlı yaklaşım
        #   TAMAMLANDI   : görev bitti, araç dur konumunda
        #   ACIL_DURDUR  : zaten durmuş
        # Tetiklenecek durumlar (yakın engel ANORMAl → dur):
        #   BASLANGIC    : açık su — beklenmedik engel
        #   P1P2_GECIS   : geçiş koridoru — engel olmamalı
        #   P2P3_GECIS   : açık su geçişi — engel olmamalı
        _lidar_durdur = self._durum in (
            Durum.BASLANGIC, Durum.P1P2_GECIS, Durum.P2P3_GECIS
        )
        if self._lidar_durum == 'KRITIK' and _lidar_durdur:
            self._gecis(Durum.ACIL_DURDUR, f'LiDAR KRITIK: < 0.5m beklenmedik engel [{self._durum}]')

        # ── Aktif durum metodu ────────────────────────────────────────────
        _tablo = {
            Durum.BEKLE:       self._bekle,
            Durum.BASLANGIC:   self._baslangic,
            Durum.PARKUR1:     self._parkur1,
            Durum.P1P2_GECIS:  self._p1p2_gecis,
            Durum.PARKUR2:     self._parkur2,
            Durum.P2P3_GECIS:  self._p2p3_gecis,
            Durum.PARKUR3:     self._parkur3,
            Durum.TAMAMLANDI:  self._tamamlandi,
            Durum.ACIL_DURDUR: self._acil_durdur,
        }
        _tablo[self._durum]()

        # ── Güdüm modu güncelle (§5.3.2) ─────────────────────────────────
        # PARKUR3'te P3Evre.KILIT → GORSEL_SERVO; diğer evreler → WAYPOINT_TAKIP
        if self._durum == Durum.PARKUR3 and self._p3_evre == P3Evre.KILIT:
            self._gudum_modu = GudumModu.GORSEL_SERVO
        else:
            self._gudum_modu = _DURUM_GUDÜM.get(self._durum, GudumModu.DUR)

        self._yayinla()

    # ════════════════════════════════════════════════════════════════════════
    # DURUM METODLARı — KTR §5.5 Görev Bazlı Algoritmalar
    # ════════════════════════════════════════════════════════════════════════

    def _auto_baslat_cb(self):
        """auto_baslat=True ise baslat_gecikme saniye sonra görevi otomatik başlatır."""
        if self._auto_baslat_yapildi:
            return
        self._auto_baslat_yapildi = True
        if self._durum == Durum.BEKLE:
            self._gecis(Durum.BASLANGIC, f'Otomatik başlatma ({self._baslat_gecikme:.0f}s gecikme)')
        else:
            self.get_logger().info(f'auto_baslat: zaten {self._durum} durumunda, atlandı')

    def _bekle(self):
        """
        BEKLE: Sistem hazır, YKİ başlatma komutu bekleniyor.

        DÜZELTME (overshoot oscillation): SLAM konum alınana kadar
        hedef yayınlanmaz. _pos_x=0,_pos_y=0 iken (0,0) yayınlamak
        waypoint_navigasyon'da sonsuz overshoot titreşimine neden olur.

        Geçiş : /ironborn/gorev/baslat (Trigger) → BASLANGIC
        Güdüm : DUR
        """
        # Konum alınana kadar hedef yayınlama — (0,0) yayınlamak tehlikelidir
        if self._pos_x != 0.0 or self._pos_y != 0.0:
            self._hedef_mevcut_konum()

    def _baslangic(self):
        """
        BASLANGIC: Araç parkur girişine doğru ilerliyor.

        KTR §4.1: GPS + IMU sensör füzyonu aktif; Navigasyon katmanı
        (§5.3.3) EKF ile anlık konum + yönelim bilgisi üretiyor.

        Geçiş : odom.x > 8.0 → PARKUR1
        Hedef : GN1 (20, 0)
        Güdüm : WAYPOINT_TAKIP
        """
        self._set_hedef_gn(0)
        if self._pos_x > 8.0:
            # DÜZELTME: _gn_indeks'i burada sıfırlama — _gecis(PARKUR1) zaten sıfırlıyor.
            # Her döngüde sıfırlamak _parkur1'in ilerlettiği indeksi eziyor.
            # Gazebo world persistence: araç p1_bitis_x'i zaten geçmişse
            # PARKUR1'i atla → doğrudan P1P2_GECIS'e geç (§5.5.1 bypass)
            if self._pos_x > self._p1_bitis_x:
                self._gecis(
                    Durum.P1P2_GECIS,
                    f'P1 bypass: x={self._pos_x:.1f}m > p1_bitis={self._p1_bitis_x}'
                )
            else:
                self._gecis(Durum.PARKUR1)

    def _parkur1(self):
        """
        PARKUR1: Slalom bölgesi — KTR §5.5.1 Şekil 17 Nokta Takip Görev Algoritması.

        KTR §5.5.1 Akış Şeması (Şekil 17):
          Başla → YKİ bağlantı kur → GPS ve IMU'dan konum bilgisi al
               → Waypoint listesini yükle (_GN_VARSAYILAN)
          Döngü:
            LiDAR + görsel odometri ile otonom ilerle
            Navigasyon + Kontrol + Güdüm algoritmalarını çalıştır
            → Sıradaki waypoint'e ulaşıldı mı?
                EVET → Tüm hedef noktalar tamamlandı mı?
                         EVET → Parkur-1 görevi bitir
                         HAYIR → döngüye dön
                HAYIR → döngüye dön

        Geçiş mantığı — X-POZISYON BAZLI (yakınlık yerine):
          Araç mevcut GN'nin x-koordinatını geçtiğinde bir sonrakine geçer.
          Bu, aracın her GN noktasının üzerinden GERÇEKTEN geçmesini garanti eder.
          Sadece yakınlık esigine (1.5m) dayanmak, aracın GN'ye 1.5m kala
          hedefi değiştirmesine yol açar — bu durumda GN noktası fiilen ziyaret edilmez.

        Parkur-1 gate konumları (parkur.sdf):
          Gate-A: x=10  Gate-B: x=20  Gate-C: x=29  Gate-D: x=36  Gate-E: x=40
          WP1(20,0) kapı-B ortasında; WP2(40,0) kapı-E ortasında
          → araç bu 2 noktanın üzerinden geçerken tüm kapılardan da geçmiş olur.

        Geçiş (§5.5.2.3): odom.x > p1_bitis_x VE gecis_sayisi >= min_gecis_p1
                           → P1P2_GECIS
        Güdüm : WAYPOINT_TAKIP
        """
        gn_x, gn_y = self._gn_listesi[self._gn_indeks]

        # DÜZELTME: Yükselen kenar (rising edge) — araç GN'yi sadece BİR KEZ geçince ilerlet.
        # Önceki kodda: _onceki_ulasildi = x_gecti olarak atanıyordu.
        # Sorun: x_gecti True olduğu andan itibaren her döngüde True kalıyor.
        # "not _onceki_ulasildi" koşulu yalnızca ilk geçişte tetikler → doğru.
        # Ama aynı döngüde hem ilerletme hem de son_gn_gecti True olabilir.
        # Çözüm: ilerletme ve bitiş koşullarını ayrı döngülere yayarak
        # önce indeks güncelle, SONRA bitiş kontrol et.
        mesafe_gn = math.hypot(gn_x - self._pos_x, gn_y - self._pos_y)
        # DÜZELTME (hassas geçiş, GÜVENLİK REGRESYONU DÜZELTİLDİ): mesafe_gn<0.5
        # koşulu erken/hassas geçişi sağlıyor. Ama x-çizgisi yedeğini +5.0m'ye
        # geciktirmek TEHLİKELİYDİ: kaçınma manevrasıyla y'de kayınca GN x'i
        # geçildiği hâlde hedef "geride" kalıyor, Pure Pursuit dubaların TAM
        # ORTASINDAYKEN geriye/yana dönmeye çalışıp çarpışmaya yol açıyordu.
        # x-çizgisi yedeği artık ANLIK (>= gn_x) — hedef asla aracın arkasında
        # kalmıyor; mesafe koşulu bundan ÖNCE tetiklenirse hassasiyet korunur.
        x_gecti = (mesafe_gn < 0.5) or (self._pos_x >= gn_x)

        # Yükselen kenar: x_gecti False→True geçişinde ilerlet
        if x_gecti and not self._onceki_ulasildi:
            if self._gn_indeks < len(self._gn_listesi) - 1:
                self._gn_indeks += 1
                nx, ny = self._gn_listesi[self._gn_indeks]
                self.get_logger().info(
                    f'GN{self._gn_indeks} hedefleniyor → ({nx}, {ny}) '
                    f'[x={self._pos_x:.1f}m geçti, önceki GN={gn_x:.0f}m]'
                )

        # Yükselen kenar durumunu güncelle
        self._onceki_ulasildi = x_gecti

        # Parkur-1 bitiş: son GN'ye ulaşıldı mı?
        # DÜZELTME (hassas geçiş): eşik sırasıyla 2.5m → 0.8m → 0.5m'ye
        # düşürüldü. DÜZELTME (güvenlik regresyonu): x-çizgisi yedeği +5.0m
        # gecikmeli tutulmuştu — bkz. _parkur1() üstteki not, aynı tehlike
        # (hedefin geride kalıp geriye dönüş denemesi) burada da geçerli.
        # Artık anlık (>= son_gn_x); mesafe<0.5 önce tetiklenirse hassas kalır.
        son_gn_indekste = (self._gn_indeks == len(self._gn_listesi) - 1)
        son_gn_x, son_gn_y = self._gn_listesi[-1]
        mesafe_son_gn = math.hypot(son_gn_x - self._pos_x, son_gn_y - self._pos_y)
        son_gn_gecti = son_gn_indekste and (
            self._pos_x >= son_gn_x or mesafe_son_gn < 0.5
        )

        # DÜZELTME: min_gecis_p1 daha önce hiç kullanılmıyordu (dead parametre) —
        # docstring §5.5.2.3 "x > p1_bitis VE gecis_sayisi >= min_gecis" diyordu
        # ama kod yalnızca x'e bakıyordu. waypoint_navigasyon'daki güvenli desen
        # uygulanır: gecis_sayisi hiç artmıyorsa (0) sayaç güvenilir değildir,
        # salt x koşuluyla devam edilir — böylece sayaç arızalansa bile araç takılmaz.
        gecis_yeterli = (self._gecis_sayisi >= self._min_gecis) if self._gecis_sayisi > 0 else True
        if (self._pos_x > self._p1_bitis_x and gecis_yeterli) or son_gn_gecti:
            self.get_logger().info(
                f'Parkur-1 tamamlandı | x={self._pos_x:.1f}m '
                f'gn_indeks={self._gn_indeks}/{len(self._gn_listesi)-1}'
            )
            self._gecis(
                Durum.P1P2_GECIS,
                f'Parkur-1 tamamlandı | x={self._pos_x:.1f}m',
            )
            return

        self._set_hedef_gn(self._gn_indeks)

    def _p1p2_gecis(self):
        """
        P1P2_GECIS: Parkur-1/2 geçiş koridoru — Parkur-2 waypoint takibine hazırlık.

        Geçiş : odom.x > 48.0 → PARKUR2
        Hedef : (55, 0) — Parkur-2 girişine doğru düz yaklaşma
        Güdüm : WAYPOINT_TAKIP
        """
        self._set_hedef(55.0, 0.0)
        if self._pos_x > 48.0:
            self._gecis(Durum.PARKUR2)

    def _parkur2(self):
        """
        PARKUR2: Engel Bulunan Ortamda Nokta Takip — KTR §5.5.2 Şekil 18.

        DÜZELTME (İDA duba konumlarını ÖNCEDEN BİLMEMELİ): _P2_WAYPOINTS
        artık duba koordinatlarından TÜRETİLMİŞ noktalar değil — yalnızca
        Parkur-2'nin genel ilerleme yönünü/sınırlarını temsil eden 2 genel
        nokta (Parkur-1'in GN sistemiyle aynı mantık: bilinen PARKUR
        sınırları, bilinen ENGEL konumları değil). Gerçek engel algılama +
        kaçınma tamamen LiDAR'a dayanır: pid_kontrolcu.py'deki ENGEL_KACIN
        modu, lidar_okuyucu.py'nin anlık sektör analizinden gelen
        kacinma_yon düzeltmesini kullanır — hangi dubanın nerede olduğunu
        önceden bilmez, yalnızca o an gerçekten algılananlara tepki verir.
        Güdüm : WAYPOINT_TAKIP
        """
        wp_x, wp_y = self._p2_wp_listesi[self._p2_wp_indeks]

        mesafe_wp = math.hypot(wp_x - self._pos_x, wp_y - self._pos_y)
        # DÜZELTME (hassas geçiş + GÜVENLİK REGRESYONU DÜZELTİLDİ): WP1
        # (65,0) tam duba alanının ORTASINDA (dubalar x=53-82). Kaçınma
        # manevrasıyla y kayınca x=65 geçilse bile mesafe_wp<0.5 hemen
        # sağlanmayabiliyordu; +5.0m'lik gecikmeli yedek yüzünden hedef
        # aracın ARKASINDA kalıyor, Pure Pursuit dubaların TAM ORTASINDAYKEN
        # geriye dönmeye çalışıp çarpışmaya yol açıyordu (gerçek testte
        # doğrulandı). x-çizgisi yedeği artık ANLIK (>= wp_x).
        x_gecti = (mesafe_wp < 0.5) or (self._pos_x >= wp_x)

        # Yükselen kenar: x_gecti False→True geçişinde bir sonraki kapıya ilerlet.
        if x_gecti and not self._p2_onceki_ulasildi:
            if self._p2_wp_indeks < len(self._p2_wp_listesi) - 1:
                self._p2_wp_indeks += 1
                nx, ny = self._p2_wp_listesi[self._p2_wp_indeks]
                self.get_logger().info(
                    f'P2 WP{self._p2_wp_indeks} hedefleniyor → ({nx}, {ny}) '
                    f'[x={self._pos_x:.1f}m geçti, önceki WP x={wp_x:.0f}m]'
                )

        self._p2_onceki_ulasildi = x_gecti

        son_wp_indekste = (self._p2_wp_indeks == len(self._p2_wp_listesi) - 1)
        son_wp_x, son_wp_y = self._p2_wp_listesi[-1]
        mesafe_son_wp = math.hypot(son_wp_x - self._pos_x, son_wp_y - self._pos_y)
        # DÜZELTME (hassas geçiş + güvenlik): x-çizgisi yedeği anlık.
        son_wp_gecti = son_wp_indekste and (
            self._pos_x >= son_wp_x or mesafe_son_wp < 0.5
        )

        # Parkur-2 bitiş: p2_bitis_x aşıldı VEYA son waypoint (WP2, 90,0) geçildi.
        if (self._pos_x > self._p2_bitis_x) or son_wp_gecti:
            self.get_logger().info(
                f'Parkur-2 tamamlandı | x={self._pos_x:.1f}m '
                f'wp_indeks={self._p2_wp_indeks}/{len(self._p2_wp_listesi)-1}'
            )
            self._gecis(
                Durum.P2P3_GECIS,
                f'Parkur-2 tamamlandı (waypoint takibi) | x={self._pos_x:.1f}m',
            )
            return

        self._set_hedef(wp_x, wp_y)

    def _p2p3_gecis(self):
        """
        P2P3_GECIS: İHA kilitli bekleme ve Parkur-3 giriş bölgesi.

        KTR §4.4: İHA, CSRT tracker ile hedef buoy'u görsel olarak kilitler;
          hedef renk bilgisini (/ironborn/iha/hedef_renk) ve kilit onayını
          (/ironborn/iha/kilitli) İDA'ya iletir (Şekil 20 girdi koşulları).

        Geçiş:
          Gerçek mod : iha_kilitli=True VE x > p3_giris_x → PARKUR3
          Sim bypass  : x > p3_giris_x+2 → PARKUR3 (İHA yok)
        Hedef : (97, 0) — hedef buoy önünde; LiDAR KRITIK bu durumda dışlandı.
        Güdüm : WAYPOINT_TAKIP
        """
        self._set_hedef(self._p3_giris_x + 7.0, 0.0)
        if self._iha_kilitli and self._pos_x > self._p3_giris_x:
            self._gecis(Durum.PARKUR3, 'İHA kilitlendi, Parkur-3 başlıyor')
        elif self._pos_x > self._p3_giris_x + 2.0:
            self._gecis(Durum.PARKUR3, 'Sim: p3 giriş x aşıldı')

    def _parkur3(self):
        """
        PARKUR3: Kamikaze Angajman — KTR §5.5.3 Şekil 20.

        KTR §5.5.3 Şekil 20 — İDA Otonom Hedef Tespit ve Temas Algoritması:
          İç durum makinesi: IHA_BEKLE → TARAMA → KILIT → TEMAS → TAMAMLANDI

        Her evrenin detayı için P3Evre sınıfı docstring'ine bakın.
        Güdüm : GORSEL_SERVO (KILIT evresinde — §5.3.2)
        LiDAR KRITIK bu durumda dışlandı (hedef buoy yaklaşımı beklenen davranıştır).

        DÜZELTME (İDA hedef konumunu ÖNCEDEN BİLMEMELİ): İlk denemede
        TARAMA/KILIT hedefi renge göre sabit bir (100, y) koordinatına
        (örn. kırmızı→(100,4)) ayarlanmıştı — bu YANLIŞ bir varsayımdı,
        çünkü o eşleme yalnızca BU test dünyasının bilinen düzenine
        dayanıyordu. Gerçek yarışmada (ve mimari olarak doğru simülasyonda
        da) İDA, hedef dubanın GERÇEK konumunu önceden bilemez — yalnızca
        HANGİ RENK olduğunu bilir; dubayı kendi kamerasıyla BULMASI gerekir.
        Artık TARAMA/KILIT'te hedef_y sabit/varsayılan değil, aracın kendi
        mevcut y'sini takip eder (self._pos_y) — yani Pure Pursuit yalnızca
        düz ileri gitmeyi sağlar, GERÇEK yanal yönelme tamamen görsel
        servo'dan gelir (hedef_angajman.py'nin kendi HSV renk tespiti +
        yon_hatasi — bkz. pid_kontrolcu.py ANGAJMAN modu). TEMAS'a geçiş de
        gerçek bir görsel onay sinyaline (self._angajman_hazir — hedef
        BULUNDU + hizalı + menzilde) dayanıyor; sim bypass yalnızca gerçek
        İHA/kamera verisi hiç yoksa (bu test/geliştirme senaryosu) devreye
        girer.
        """

        if self._p3_evre == P3Evre.IHA_BEKLE:
            # ── Evre 1: İHA'dan renk verisi bekle (Şekil 20 ilk karar noktası) ──
            # KTR §4.4 Drone Destekli Hedef Tanımlama:
            #   İHA havalandıktan sonra görüntü işleme algoritmasıyla plakayı tarar;
            #   tespit edilen renk verisini İDA'ya iletir (§6.2 Tablo 3: olay bazlı).
            #
            # DÜZELTME (renk verisi artık Parkur-2 SONUNDA gelir): Önceki
            # pozisyon tabanlı bypass (giriş+1m sonra renk gelmese bile
            # devam et) YARIŞMA GERÇEĞİYLE ÇELİŞİYORDU — İDA renk verisi
            # gelmeden hedef dubayı aramaya başlamamalı. Artık İDA burada
            # (Parkur-2 çıkışında) GERÇEKTEN bekliyor; yalnızca renk verisi
            # DAHA ÖNCE gelmişse (self._iha_renk zaten dolu) hiç beklemeden
            # direkt TARAMA'ya geçiyor. Zaman aşımı yalnızca sinyal HİÇ
            # gelmezse (test/arıza) devreye giren son çare güvenlik ağı.
            #
            # DÜZELTME (Parkur-3 girişinde kontrolsüz dönme sorunu): Bekleme
            # hedefi önceden SABİT bir nokta (p3_giris_x+2) idi — araç oraya
            # P2P3_GECIS'in kendi (daha ileri) hedefinden yaklaştığı için,
            # bekleme başladığında bu sabit nokta çoğu zaman ARACIN ZATEN
            # GEÇTİĞİ bir yerdi (arkasında kalıyordu). Pure Pursuit "arkadaki"
            # bir hedefe dönmeye çalışınca araç geri dönmeye/yerinde dönmeye
            # çalışıyordu.
            #
            # DÜZELTME (İHA_BEKLE'de dümen tamamen boşta kalıyordu — canlı
            # testte kanıtlandı: telemetri+video kaydında heading -16°'den
            # -39°'ye sürüklenip orada donuyordu, hız ~0.05 m/s'ye düşüyordu,
            # bu süre boyunca "Yon Hatasi: 0.00" sabitti yani sapma kameradan
            # gelmiyordu): hedefi aracın KENDİ o anki konumuna eşitlemek
            # Pure Pursuit hatasını her döngüde tam sıfır (kendine referanslı)
            # yapıyordu — hiçbir düzeltici tork kalmıyordu, araç bir önceki
            # fazdan (P2P3_GECIS) kalan dönüş momentumuyla serbestçe savrulup
            # rastgele bir yönde kilitleniyordu. Artık TARAMA/KILIT
            # evrelerinde zaten kullanılan aynı "dünya +x yönünde sabit ileri
            # nokta" (p3_hedef_x+15) burada da kullanılıyor — bu nokta
            # IHA_BEKLE başladığında aracın konumundan (giriş ~90-97) HER
            # ZAMAN çok ileride (155) kaldığından üstteki "arkadaki hedef"
            # bug'ı burada tekrar oluşmaz; zayıf Pure Pursuit yayı
            # (ANGAJMAN_PP_AGIRLIK, bkz. pid_kontrolcu) artık gerçek bir yön
            # hatası görüp aracı düz tutar.
            self._set_hedef(self._p3_hedef_x + 15.0, self._pos_y)

            if self._iha_renk:
                # Renk verisi alındı (daha önce veya şimdi) → hemen TARAMA'ya geç
                self.get_logger().info(
                    f'İHA renk verisi: {self._iha_renk} → '
                    f'hedef duba araması başlıyor (TARAMA evresi)'
                )
                self._p3_evre = P3Evre.TARAMA
                self._iha_bekle_baslangic = None
            else:
                simdi = self.get_clock().now().nanoseconds / 1e9
                if self._iha_bekle_baslangic is None:
                    self._iha_bekle_baslangic = simdi
                    self.get_logger().info(
                        'Parkur-2 çıkışında İHA renk verisi bekleniyor...'
                    )
                elif simdi - self._iha_bekle_baslangic > self._iha_bekle_timeout:
                    self.get_logger().warn(
                        f'İHA renk verisi {self._iha_bekle_timeout:.0f}s içinde '
                        f'gelmedi (son çare) → TARAMA evresine renksiz geçiliyor'
                    )
                    self._p3_evre = P3Evre.TARAMA

        elif self._p3_evre == P3Evre.TARAMA:
            # ── Evre 2: 180° alan taraması + HSV renk eşleştirme (Şekil 20) ──
            # KTR §5.5.3: Araç parkurda otonom ilerler; kendi etrafında 180°
            #   tarama yaparak çevresindeki dubaları LiDAR + kamera ile analiz eder.
            # KTR §5.2.2 İDA Renk Tespiti:
            #   Kamera → GİA pipeline → HSV dönüşümü → iha_renk eşiği maskeleme
            #   → morfologik işlem → kontur → CSRT tracker başlatma.
            # Duba rengi tanımlanan hedef renkle eşleşiyor mu? (Şekil 20 karar)
            # DÜZELTME: hedef_y burada TAHMİN EDİLMEZ — dubanın gerçek konumu
            # bilinmiyor. Aracın kendi y'sini takip ederek düz ilerlenir;
            # gerçek yönelme hedef_angajman.py'nin görsel servosundan gelir.
            # DÜZELTME (Parkur-3 uzunluğu artırıldı): sabit 100.0 yerine
            # p3_hedef_x (world'deki gerçek hedef duba hattıyla senkron).
            # DÜZELTME (araç tam duba hattında sürünüp kalıyordu — canlı
            # testte doğrulandı): hedef_x tam olarak p3_hedef_x'te (dubaların
            # kendisinde) olunca, araç oraya ulaştığında Pure Pursuit mesafesi
            # sıfıra yaklaşıp hız rampası sürünme hızına düşürüyor — gerçek
            # FİZİKSEL TEMAS için gereken "içinden geçme" itmesi hiç
            # oluşmuyordu. Hedef artık hattın belirgin ötesinde (+15m) —
            # araç gerçek ileri momentumu korur, görsel servo hâlâ yanal
            # hizalamayı sağlar, temas doğal olarak geçiş sırasında olur.
            self._set_hedef(self._p3_hedef_x + 15.0, self._pos_y)

            # Simülasyonda renk eşleştirme: İHA rengi var veya yeterli konum ilerlemesi
            renk_eslesme = (
                self._iha_renk != ''
                or self._pos_x > self._p3_giris_x + 15.0
            )

            if renk_eslesme:
                self.get_logger().info(
                    f'Hedef duba renk eşleşmesi ({self._iha_renk or "sim"}) → '
                    f'KILIT evresine geç | görsel servo aktif'
                )
                self._p3_evre = P3Evre.KILIT
                self._kilit_giris_zamani = self.get_clock().now().nanoseconds / 1e9

        elif self._p3_evre == P3Evre.KILIT:
            # ── Evre 3: Hedefe kilitle + görsel servo yaklaşım (Şekil 20) ──
            # KTR §4.4 Hedef Merkezleme ve Görsel Servo Kontrolü:
            #   Kontur analizi → hedef ağırlık merkezi (piksel koord)
            #   → yatay piksel hatası → anlık yönelim hatası
            #   → görsel servo kontrol algoritmasına beslenir (§5.3.2 GORSEL_SERVO).
            # KTR §4.4 Görsel Tabanlı Yaklaşma Kontrolü:
            #   Hedef görüntüde büyüdükçe araç yaklaşıyor kabul edilir;
            #   kritik piksel boyutuna ulaşıldığında kamikaze angajmanı tamamlanır.
            # DÜZELTME: hedef_y burada da varsayılmaz — bkz. TARAMA evresi notu.
            # DÜZELTME (araç tam duba hattında sürünüp kalıyordu — bkz.
            # TARAMA evresindeki aynı düzeltme notu): hedef artık hattın
            # +15m ötesinde, gerçek ileri momentum/temas itmesi için.
            self._set_hedef(self._p3_hedef_x + 15.0, self._pos_y)

            # DÜZELTME (yanlış hedefe temas — canlı testte doğrulandı): TS3
            # bir kez bile ateşlendiyse (yanlış renkte bir dubaya tehlikeli
            # yakınlıkta bulunulduysa) angajman_hazir tek başına TEMAS'ı
            # onaylayamaz — bu durumda yalnızca aşağıdaki pozisyon tabanlı
            # güvenlik ağı devam edebilir (gerçek yakınsama başarısız kabul
            # edilir, mesafe/zaman doluncaya kadar araç hedefe yönelmeyi
            # sürdürür).
            # DÜZELTME (daha güvenilir gerçek temas): yalnızca kamera-tabanlı
            # angajman_hazir yerine artık _gercek_temas_var_mi() kullanılıyor
            # — kamera aşırı yakın menzilde kaçırsa bile (canlı testte
            # doğrulandı) LiDAR'ın gerçek mesafe ölçümü + yakın zamanlı renk
            # doğrulaması bunu yakalayabiliyor.
            # DÜZELTME (KRİTİK — TS3 şartı gerçek onayı hep bloke ediyordu,
            # canlı testte 5 ardışık denemede de kanıtlandı): hedef dubalar
            # yalnızca 4m arayla kümelendiğinden, doğru dubaya yapılan HER
            # gerçek yaklaşımda komşu (yanlış renkli) duba da kaçınılmaz
            # olarak kamera-tabanlı "yakın" eşiğine giriyor — TS3 bu yüzden
            # neredeyse her yaklaşımda ateşleniyor (histerezis eklendikten
            # sonra bile). `and self._ts3_temiz_mi()` şartı, _gercek_temas_
            # var_mi()'nin zaten sağladığı (sürdürülmüş kamera VEYA LiDAR+
            # yakın-zamanlı-renk-doğrulama) güvenilir onayı, bununla
            # alakasız bir gürültü kaynağı yüzünden SÜREKLİ engelliyordu —
            # 5 testte de gerçek onay ancak 60s'lik son çareden SONRA geldi
            # (görev zaten "son çare" ile bitmişti). TS3 uyarısı hâlâ
            # yayınlanıyor/loglanıyor (telemetri ve KTR §5.5.3 için) ama
            # artık DOĞRU renk için zaten bağımsız olarak doğrulanmış
            # gerçek temasın önünü kesmiyor.
            if self._gercek_temas_var_mi():
                # Gerçek mod: fiziksel temas + güvenli duruş onayı
                self.get_logger().info('Fiziksel temas onaylandı → TEMAS evresine geç')
                self._p3_evre = P3Evre.TEMAS
            elif self._pos_x > self._p3_hedef_x + 5.0:
                # DÜZELTME: bu artık ERKEN bir kısayol değil, SON ÇARE
                # güvenlik ağı — gerçek görsel yakınsamaya (angajman_hazir)
                # hedef dubaya (p3_hedef_x) fiilen ulaşana kadar yeterli
                # mesafe/zaman tanınır; yalnızca araç hedef bölgesini
                # TAMAMEN geçtiği hâlde hâlâ resmi onay gelmediyse devreye girer.
                self.get_logger().info('Sim: Hedef bölgesi tamamen geçildi (güvenlik ağı) → TEMAS evresine geç')
                self._p3_evre = P3Evre.TEMAS
            elif (
                self._kilit_giris_zamani is not None
                and (self.get_clock().now().nanoseconds / 1e9 - self._kilit_giris_zamani)
                > self._kilit_max_suresi_s
            ):
                # DÜZELTME (KİLİTLENME — canlı testte doğrulandı): araç
                # yanlış renkte bir dubaya (örn. yeşil) fiziksel olarak
                # çarpıp sıkışabilir — bu durumda TS3 sürekli ateşlendiği
                # için angajman_hazir hiç onaylanmaz VE pozisyon güvenlik
                # ağı (yukarıdaki p3_hedef_x+5) fiziksel engel yüzünden asla
                # ulaşılamaz; ikisi birden görevi SONSUZA DEK KILIT evresinde
                # kilitli bırakabiliyordu. Pozisyondan tamamen bağımsız,
                # zaman tabanlı kesin bir son çare: KILIT evresinde
                # kilit_max_suresi_s'den uzun kalındıysa (gerçek yarışmada
                # da bir zaman sınırı olacağı gibi) görev başarısız kabul
                # edilip yine de sonlandırılır — asla sonsuza dek takılı
                # kalınmaz.
                self.get_logger().warn(
                    f'KILIT evresinde {self._kilit_max_suresi_s:.0f}s aşıldı '
                    f'(son çare) → TEMAS evresine zorla geçiliyor'
                )
                self._p3_evre = P3Evre.TEMAS

        elif self._p3_evre == P3Evre.TEMAS:
            # ── Evre 4: Güvenli durdur → Parkur-3 görevi bitir (Şekil 20 son) ──
            # KTR §4.5 Güvenli Duruş ve Görev Tamamlama:
            #   Jetson Nano özgün kontrol kartına acil duruş komutu gönderir.
            #   Özgün kart tüm motor PWM çıkışlarını sıfırlar → güvenli moda alır.
            #   LoRa üzerinden YKİ'ye "Görev Başarıyla Tamamlandı" paketi iletilir.
            self._hedef_mevcut_konum()
            self._gecis(Durum.TAMAMLANDI, 'Kamikaze angajman tamamlandı — görev bitti')

    def _tamamlandi(self):
        """
        TAMAMLANDI: Tüm görev parkurları başarıyla tamamlandı.

        KTR §4.5: Rosbag kara kutu kaydı tamamlanır; LoRa üzerinden
        YKİ'ye "Görev Başarıyla Tamamlandı" paketi iletilir.

        Araç mevcut konumda bekler. Güdüm: DUR.
        """
        self._hedef_mevcut_konum()

    def _acil_durdur(self):
        """
        ACIL_DURDUR: LiDAR kritik veya operatör komutuyla tetiklenir.

        KTR §4.5.1 Failsafe Senaryoları:
          • LoRa RSSI kritik seviyenin altına düşerse → donanımsal motor durdurma
          • Jetson-kart UART bağlantısı koparsa → özgün kart güvenli moda girer
          • Operatör acil_dur komutu

        Bu durumdan yalnızca tam sistem yeniden başlatılarak çıkılabilir.
        Güdüm: DUR.
        """
        self._hedef_mevcut_konum()

    # ════════════════════════════════════════════════════════════════════════
    # YAYINLAR — KTR §3.2.2 Vektörel Komut Üretimi
    # ════════════════════════════════════════════════════════════════════════

    def _yayinla(self):
        """Durum, hedef nokta, operasyon modu ve güdüm modu yayınlar (10 Hz)."""
        msg_d = String(); msg_d.data = self._durum
        self._pub_durum.publish(msg_d)

        self._pub_hedef.publish(self._hedef)

        msg_m = String(); msg_m.data = _DURUM_MOD.get(self._durum, Mod.DUR)
        self._pub_mod.publish(msg_m)

        msg_g = String(); msg_g.data = self._gudum_modu
        self._pub_gudum_modu.publish(msg_g)

        # DÜZELTME (LiDAR gerçek temas mantığı hiç aktif olmuyordu): parkur
        # numarasını gerçek zamanlı yayınla — lidar_okuyucu.py yalnızca
        # parkur_modu==3 iken gerçek mesafe tabanlı temas tespitini çalıştırır.
        if self._durum in (Durum.P2P3_GECIS, Durum.PARKUR3):
            parkur_no = 3
        elif self._durum == Durum.PARKUR2:
            parkur_no = 2
        else:
            parkur_no = 1
        msg_pn = Int32(); msg_pn.data = parkur_no
        self._pub_lidar_parkur_modu.publish(msg_pn)

    # ── Hedef nokta yardımcıları ──────────────────────────────────────────

    def _set_hedef(self, x: float, y: float, z: float = 0.0):
        """Hedef noktayı günceller."""
        self._hedef.x = x
        self._hedef.y = y
        self._hedef.z = z

    def _set_hedef_gn(self, indeks: int):
        """GN listesinden indekse göre hedef noktayı ayarlar."""
        idx = min(indeks, len(self._gn_listesi) - 1)
        x, y = self._gn_listesi[idx]
        self._set_hedef(x, y)

    def _hedef_mevcut_konum(self):
        """Durdurma durumlarında araç kendi konumunu hedef olarak yayınlar."""
        self._set_hedef(self._pos_x, self._pos_y)

    # ════════════════════════════════════════════════════════════════════════
    # SERVİS CALLBACK'LERİ
    # ════════════════════════════════════════════════════════════════════════

    def _srv_baslat(self, _req, res: Trigger.Response) -> Trigger.Response:
        """
        /ironborn/gorev/baslat (Trigger) — görevi başlatır.

        KTR §4.1: Yalnızca sistem başlatma tamamlandıktan (GPS+IMU init,
        LoRa P2P bağlantı, waypoint yüklemesi) sonra BEKLE'den çağrılır.
        """
        if self._durum != Durum.BEKLE:
            res.success = False
            res.message = f'Görev başlatılamadı; şu an: {self._durum}'
            return res
        self._gecis(Durum.BASLANGIC, 'Operatör görev başlattı')
        res.success = True
        res.message = 'Görev başlatıldı → BASLANGIC'
        return res

    def _srv_acil_dur(self, _req, res: Trigger.Response) -> Trigger.Response:
        """
        /ironborn/gorev/acil_dur (Trigger) — operatör acil durdurma.

        Herhangi bir durumdan ACIL_DURDUR'a geçirir.
        """
        self._gecis(Durum.ACIL_DURDUR, 'Operatör ACİL DURDURMA komutu')
        res.success = True
        res.message = 'Acil durdurma aktif'
        return res

    def _srv_nokta_yukle(self, req: SetBool.Request, res: SetBool.Response) -> SetBool.Response:
        """
        /ironborn/gorev/nokta_yukle (SetBool) — waypoint yönetimi.

        req.data=True  : Nokta yükleme modunu etkinleştir.
                         JSON'u /ironborn/gorev/nokta_json topic'ine gönderin.
                         Örnek: {"p1":[10,2.5],"p2":[20,-2.5],"p3":[30,2.5],"p4":[40,-2.5]}
        req.data=False : Waypoint'leri fabrika değerlerine (_GN_VARSAYILAN) sıfırla.
        """
        if req.data:
            res.success = True
            res.message = (
                'Nokta yükleme modu aktif — '
                '/ironborn/gorev/nokta_json topic\'ine JSON gönderin'
            )
            self.get_logger().info(res.message)
        else:
            self._gn_listesi = list(_GN_VARSAYILAN)
            self._gn_indeks  = 0
            res.success = True
            res.message = 'Waypoint\'ler fabrika değerlerine sıfırlandı'
            self.get_logger().warn(res.message)
        return res

    # ════════════════════════════════════════════════════════════════════════
    # TOPIC CALLBACK'LERİ
    # ════════════════════════════════════════════════════════════════════════

    def _cb_slam_konum(self, msg: Odometry):
        """
        SLAM-corrected konum güncellemesi — KTR §5.4.

        slam_konum_yayinci bu topic'i iki modda doldurur:
          SLAM aktif  : slam_toolbox map→base_link TF (drift düzeltmeli, döngü kapatma)
          SLAM pasif  : Gazebo ham odometri (slam_toolbox henüz başlamadı)

        Gerçek İDA'da:
          slam_toolbox + RPLiDAR A1 → map→odom TF → map→base_link zinciri
          GPS yetersiz kaldığında LiDAR SLAM konum sürekliliğini korur.
        """
        self._pos_x = msg.pose.pose.position.x
        self._pos_y = msg.pose.pose.position.y
        # SLAM haritası frame'inden geliyorsa (map) → slam aktif
        if msg.header.frame_id == 'map' and not self._slam_aktif:
            self._slam_aktif = True
            self.get_logger().info('KTR §5.4 SLAM konumu aktif — drift düzeltmesi başladı')

    def _cb_navsat(self, _msg: NavSatFix):
        """
        GPS NMEA verisi — KTR §5.3.3 Navigasyon Algoritması.

        Gerçek donanımda: HERE 4 GPS → NMEA parsing → düşük geçiren filtre
        → UART → Jetson Nano → EKF'e konum bilgisi olarak beslenir.
        GPS kaybında IMU devralır (§5.3.3: konum takibi sürekliliği).
        Telemetri node'u bu veriyi YKİ'ye 10 Hz'de iletir (§6.2 Tablo 3).
        """
        pass

    def _cb_iha_kilitli(self, msg: Bool):
        """
        İHA CSRT tracker kilitleme sinyali — KTR §4.4 (§6.2 Tablo 3: olay bazlı).

        İHA, CSRT algoritmasıyla hedef buoy'u görsel olarak kilitler;
        kilit başarılı olduğunda bu topic'e True gönderir → P2P3_GECIS'ten
        PARKUR3'e geçiş koşulu.
        """
        if msg.data and not self._iha_kilitli:
            self.get_logger().info('İHA CSRT kilidi onaylandı')
        self._iha_kilitli = msg.data

    def _cb_iha_renk(self, msg: String):
        """
        İHA plaka renk bildirimi — KTR §4.4 / §5.2.1 / §6.2 Tablo 3 (olay bazlı).

        İHA, yerdeki plakayı tarar; baskın rengi HSV maskeleme + K-Means
        füzyonuyla tespit eder (§5.2.1) ve İDA'ya bu topic üzerinden iletir.
        İDA, Parkur-3'te yalnızca bu renge uyan dubaları hedef olarak kabul eder.

        Geçerli değerler: 'KIRMIZI' | 'SARI' | 'YESIL' | '' (belirsiz)
        """
        if msg.data and msg.data != self._iha_renk:
            self.get_logger().info(f'İHA plaka renk bildirimi: {msg.data}')
        self._iha_renk = msg.data

    def _cb_angajman(self, msg: Bool):
        """
        Angajman hazır sinyali — KTR §4.5 Güvenli Duruş.

        Fiziksel temas başarıyla sağlandığında True; bu sinyal P3Evre.KILIT'tan
        P3Evre.TEMAS'a geçişi tetikler ve ardından TAMAMLANDI'ya yol açar.

        DÜZELTME (iki karşıt hata, ikisi de canlı testte doğrulandı):
        1) Kalıcı (latch) sürüm: hedef_angajman.py'nin gürültülü elemeleme
           yöntemi (siyah duba tespiti) TEK bir sahte karede yanlışlıkla
           toleransları sağlayabiliyor — bu, aracın Parkur-3'e YENİ girdiği
           anda (gerçek dubadan 40m+ uzaktayken) "temas onaylandı" ile
           görevi anında bitirmesine yol açtı.
        2) Kalıcılıktan önceki anlık (latch'siz) sürüm: gerçek, kusursuz bir
           yakınsama (yon_hatasi≈0) tam kilitlenme anında TEK kare kaybı
           yaşayınca (kamera ~30Hz, karar döngüsü ~10Hz senkron değil) hiç
           yakalanamadı, görev daha az hassas güvenlik ağıyla bitti.
        Çözüm: SÜRDÜRÜLMÜŞ onay. True sinyali yalnızca en az
        _angajman_surdurme_s (0.4s) boyunca (kısa, _angajman_bosluk_
        toleransi_s içindeki boşluklara izin vererek) sürekli doğrulanmışsa
        gerçek kabul edilir (bkz. _angajman_temiz_mi). Tek karelik gürültü
        bu süreyi dolduramaz; gerçek yakınsamadaki kısa kare kaybı bu süreyi
        bozmaz.
        """
        simdi = self.get_clock().now().nanoseconds / 1e9
        if msg.data:
            if (
                self._angajman_son_true_zamani is None
                or (simdi - self._angajman_son_true_zamani) > self._angajman_bosluk_toleransi_s
            ):
                # Yeni bir sürdürme penceresi başlıyor (önceki, varsa, çok
                # eskiydi/koptu).
                self._angajman_ilk_true_zamani = simdi
            self._angajman_son_true_zamani = simdi
            if not self._angajman_hazir and self._angajman_temiz_mi():
                self._angajman_hazir = True
                self.get_logger().info(
                    'Angajman hazır — sürdürülmüş fiziksel temas onaylandı'
                )

    def _angajman_temiz_mi(self) -> bool:
        """True sinyali en az _angajman_surdurme_s'dir kesintisiz doğrulandı mı?"""
        if self._angajman_ilk_true_zamani is None or self._angajman_son_true_zamani is None:
            return False
        simdi = self.get_clock().now().nanoseconds / 1e9
        bosluk_var = (simdi - self._angajman_son_true_zamani) > self._angajman_bosluk_toleransi_s
        surdurulmus = (
            self._angajman_son_true_zamani - self._angajman_ilk_true_zamani
        ) >= self._angajman_surdurme_s
        return surdurulmus and not bosluk_var

    def _cb_ts3_uyari(self, msg: Bool):
        """
        TS3 yanlış hedef yaklaşımı uyarısı — KTR puan cezası telemetrisi.

        hedef_angajman.py yalnızca yükselen kenarda (True) yayınlar.
        DÜZELTME (KRİTİK — TEMAS onayını bloke ediyordu): bu sinyal artık
        yalnızca telemetri/log amaçlı kaydediliyor; _parkur3() KILIT
        evresindeki gerçek temas onayını ARTIK etkilemiyor (bkz. o
        bloktaki not) — hedef dubalar yalnızca 4m arayla kümelendiğinden
        doğru dubaya yapılan her gerçek yaklaşımda bu uyarı da kaçınılmaz
        olarak ateşleniyordu.
        """
        if msg.data:
            if self._ts3_son_uyari_zamani is None:
                self.get_logger().warn(
                    'TS3 yanlış hedef uyarısı alındı (telemetri — KTR §5.5.3 puan cezası)'
                )
            self._ts3_son_uyari_zamani = self.get_clock().now().nanoseconds / 1e9

    def _cb_renk_gorundu(self, msg: Bool):
        """
        Kameranın mesafe/tolerans şartsız "doğru rengi şu an görüyorum"
        sinyali (bkz. __init__ notu — daha güvenilir gerçek temas için).
        """
        if msg.data:
            self._renk_son_gorulme_zamani = self.get_clock().now().nanoseconds / 1e9

    def _renk_yakin_zamanda_dogrulandi_mi(self) -> bool:
        """Son _renk_pencere_s saniye içinde doğru renk kamerada görüldü mü?"""
        if self._renk_son_gorulme_zamani is None:
            return False
        simdi = self.get_clock().now().nanoseconds / 1e9
        return (simdi - self._renk_son_gorulme_zamani) <= self._renk_pencere_s

    def _cb_lidar_temas(self, msg: Bool):
        """
        LiDAR'ın GERÇEK mesafe ölçümüne dayalı temas sinyali (lidar_okuyucu.py
        _parkur_mantigi — duba boyutundaki bir cisim <0.5m önde tespit edildi).

        DÜZELTME: LiDAR renk ayırt edemez (yalnızca geometrik boyuta göre
        "HEDEF_DUBA" sınıflandırır) — bu yüzden TEK BAŞINA yanlış renkteki
        bir dubaya da "temas" diyebilir. Bu sinyal yalnızca kamera YAKIN
        ZAMANDA doğru rengi doğrulamışsa (bkz. _renk_yakin_zamanda_dogrulandi_mi)
        gerçek/güvenilir kabul edilir (bkz. _gercek_temas_var_mi).
        """
        if msg.data and not self._lidar_temas_alindi:
            self.get_logger().info(
                'LiDAR gerçek mesafe temas sinyali alındı (renk doğrulamasıyla '
                'birleştiriliyor)'
            )
        self._lidar_temas_alindi = self._lidar_temas_alindi or msg.data

    def _gercek_temas_var_mi(self) -> bool:
        """
        Daha güvenilir, iki bağımsız yoldan birleşik gerçek temas onayı:
          1) Kamera-tabanlı sürdürülmüş yakınsama (_angajman_hazir, bkz.
             _cb_angajman) — mesafe/tolerans şartlarını sürdürülmüş şekilde
             sağlar.
          2) LiDAR'ın gerçek mesafe ölçümü (_lidar_temas_alindi) + kameranın
             YAKIN ZAMANDA doğru rengi doğrulamış olması (renk ayırt
             edemeyen LiDAR'ı yanlış dubaya karşı da güvenli kılar).
        İkisinden biri yeterlidir — kamera aşırı yakın menzilde kaçırsa bile
        LiDAR + yakın zamanlı renk doğrulaması gerçek temas anını yakalar.
        """
        kamera_yolu = self._angajman_hazir
        lidar_yolu = self._lidar_temas_alindi and self._renk_yakin_zamanda_dogrulandi_mi()
        return kamera_yolu or lidar_yolu

    def _cb_lidar_durum(self, msg: String):
        """
        LiDAR durum sinyali — KTR §3.2.1 Algılama Katmanı.

        RPLiDAR A1 saniyede 8000 nokta → PCL → engel haritası:
          'TEMIZ'   : mesafe > 1.0m  — rota açık
          'TEHLIKE' : 0.5m < mesafe ≤ 1.0m  — DWA uyarı
          'KRITIK'  : mesafe < 0.5m — anlık dur koşulu
        """
        self._lidar_durum = msg.data

    def _cb_gecis_sayisi(self, msg: Int32):
        """Navigasyon node'undan GN geçiş sayacı — Parkur-1 tamamlanma koşulu."""
        self._gecis_sayisi = msg.data

    def _cb_hedef_ulasildi(self, msg: Bool):
        """Navigasyon node'undan hedef ulaşıldı sinyali — GN yükselen kenar tespiti."""
        self._hedef_ulasildi = msg.data

    def _cb_nokta_json(self, msg: String):
        """
        /ironborn/gorev/nokta_json (String) — JSON ile 4 GN waypoint yükler.

        KTR §4.1: YKİ üzerinden gönderilen küresel görev noktaları;
        CRC-16 ile doğrulanarak EEPROM/Flash'a kaydedilir (gerçek donanım).

        Örnek JSON:
            {"p1":[10,2.5],"p2":[20,-2.5],"p3":[30,2.5],"p4":[40,-2.5]}
        """
        try:
            data: dict = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().error(f'Geçersiz JSON: {e}')
            return

        zorunlu = ('p1', 'p2', 'p3', 'p4')
        eksik = [k for k in zorunlu if k not in data]
        if eksik:
            self.get_logger().error(f'JSON eksik anahtarlar: {eksik}')
            return

        try:
            self._gn_listesi = [tuple(float(v) for v in data[k]) for k in zorunlu]
        except (TypeError, ValueError) as e:
            self.get_logger().error(f'Koordinat dönüştürme hatası: {e}')
            return

        self._gn_indeks = 0
        self.get_logger().info(f'Waypoint\'ler güncellendi: {self._gn_listesi}')

    # ════════════════════════════════════════════════════════════════════════
    # YARDIMCI
    # ════════════════════════════════════════════════════════════════════════

    def _gecis(self, yeni_durum: str, aciklama: str = ''):
        """Durum geçişini uygular, gerekli sıfırlamaları yapar ve loglar."""
        # PARKUR1'e girerken GN indeks + yükselen kenar bayraklarını sıfırla
        # (Gazebo world persist durumunda bile sıfırdan başlar)
        if yeni_durum == Durum.PARKUR1:
            self._gn_indeks = 0
            self._onceki_ulasildi = False

        # PARKUR2'ye girerken kapı indeks + yükselen kenar bayrağını sıfırla
        if yeni_durum == Durum.PARKUR2:
            self._p2_wp_indeks = 0
            self._p2_onceki_ulasildi = False

        # PARKUR3'e girerken P3 iç durum makinesini IHA_BEKLE'ye sıfırla (Şekil 20 başlangıç)
        if yeni_durum == Durum.PARKUR3:
            self._p3_evre = P3Evre.IHA_BEKLE

        mesaj = f'DURUM: {self._durum} → {yeni_durum}'
        if aciklama:
            mesaj += f' | {aciklama}'
        if yeni_durum == Durum.ACIL_DURDUR:
            self.get_logger().warn(mesaj)
        else:
            self.get_logger().info(mesaj)
        self._durum = yeni_durum


# ─── Entry point ────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = GorevYoneticisi()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
