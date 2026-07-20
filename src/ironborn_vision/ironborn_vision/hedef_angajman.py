#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
hedef_angajman.py — IronBorn Parkur-3 Hedef Takip ve Angajman Node'u
TEKNOFEST 2026 İDA Yarışması — KTR §5.2.2 / §5.5.3

Parkur-3 için:
  - İHA'dan gelen ham RGB hedef rengini al (/ironborn/iha/hedef_renk, "r,g,b")
  - Bu RGB için DİNAMİK bir renk dedektörü kur (bkz. ida_renk_tespiti.py
    ColorDetector) — hedef renk sabit 3 sınıfla (red/green/black) SINIRLI
    DEĞİL; yarışmada tanımsız/yeni bir renk (örn. mavi) gelirse de çalışır.
  - Yalnızca hedef renkli dubayı takip et; diğerlerine yaklaşma
  - CSRT tabanlı tracker: hedef geçici olarak görüş alanından çıksa da takip sürer
  - GİA pipeline: CLAHE + bilateral + renk sapması düzeltme
  - Yatay piksel hatası → /ironborn/hedef/yon_hatasi
  - Bounding box alanı büyüdükçe → /ironborn/hedef/temas_yakin (yaklaşma sinyali)
  - Debug görüntü → /vision/debug_image

DÜZELTME (sabit 3 renge kilitlenme): Önceki sürüm yalnızca 3 önceden
tanımlı dedektörle (det_red/det_green/det_black) çalışıyordu — İHA'dan
gelen renk etiketi bu 3'ten biri DEĞİLSE hedef asla tanınmıyordu. Artık
hedef rengi İHA'dan gelen ham RGB'den DİNAMİK olarak kuruluyor (bkz.
tespit_renk_callback / _hedef_dedektoru_kur); "diğer dubalar" (TS3 yanlış
hedef uyarısı için) de artık sabit renk isimlerine değil, su/parlama
dışındaki VE hedef renk maskesi dışındaki herhangi bir cisme bakan genel
(renk-bağımsız) bir kontur taramasına dayanıyor (bkz. _diger_nesneleri_bul).
"""

import cv2
import numpy as np
import time
import os
import json
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool, Float32
from cv_bridge import CvBridge, CvBridgeError

from ironborn_vision.ida_renk_tespiti import ColorDetector, Config, CLI
from ironborn_vision.goruntu_utils import gamma_duzelme


# ─── GİA yardımcı ───────────────────────────────────────────────────────────

def gia_on_isleme(frame: np.ndarray) -> np.ndarray:
    """
    KTR §5.1 GİA pipeline (sıra önemli):
      1. Dinamik CLAHE (parlaklık histogramına göre clip limit ayarlı)
      2. Renk sapması düzeltmesi (grey-world — gün ışığı renk tonu telafisi)
      3. Bilateral filtre (SON adım — kenar koruyarak yüksek frekans gürültü bas)

    KTR §5.1: "tile grid boyutu ve kontrast sınır değeri sabit tutulmamakta,
    anlık görüntünün parlaklık histogramına göre dinamik biçimde hesaplanmaktadır."
    """
    # Adım 1: Dinamik CLAHE — parlaklık kanalına uygula (LAB-L)
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    mean_l = float(np.mean(l))
    # Parlaklık düşükse (karanlık) daha agresif, yüksekse (parlak) daha hafif
    clip_limit = max(1.5, min(4.0, 2.5 * (128.0 / (mean_l + 1e-6))))
    cl = cv2.createCLAHE(clipLimit=clip_limit, tileGridSize=(8, 8)).apply(l)
    out = cv2.cvtColor(cv2.merge((cl, a, b)), cv2.COLOR_LAB2BGR)

    # Adım 2: Grey-world renk dengesi (renk sapması / gün ışığı tonu düzeltme)
    ortalama = np.mean(out)
    for i, ch_ort in enumerate([np.mean(out[:, :, c]) for c in range(3)]):
        if ch_ort > 1:
            out[:, :, i] = np.clip(
                out[:, :, i].astype(np.float32) * (ortalama / ch_ort), 0, 255
            ).astype(np.uint8)

    # Adım 3: Bilateral filtre — kenar detaylarını koruyarak karıncalanma/gürültü bas
    out = cv2.bilateralFilter(out, 9, 75, 75)
    return out


# ─── CSRT Tracker sarmalayıcı ────────────────────────────────────────────────

class CSRTTakipci:
    """
    OpenCV tracker sarmalayıcı.

    Hedef görüş alanından çıktığında son bilinen bbox ile tahmin üretir.
    BEKLEME_SURESI kadar kayıp toleransı tanır; sonra yeniden başlatılır.

    DÜZELTME: Bu ortamdaki OpenCV derlemesinde (4.13.0, opencv-contrib'in
    "legacy" tracking modülü yok) `cv2.TrackerCSRT_create` mevcut değil —
    her Parkur-3 çalıştırmasında (hedef ilk kilitlendiğinde) node
    AttributeError ile çöküyordu (canlı testte doğrulandı — TÜM
    çalıştırmalarda aynı çökme). `cv2.TrackerMIL_create` bu derlemede
    mevcut, aynı init(frame,bbox)/update(frame) arayüzünü kullanır (harici
    model dosyası gerektirmez, GOTURN/DaSiamRPN/Nano/Vit'in aksine) — CSRT
    yerine kullanılan doğrudan, güvenli bir alternatif.
    """

    BEKLEME_KARE = 30   # hedef kaybolunca bu kadar kare bekle
    # DÜZELTME (MIL sessizce "donuyordu" — canlı testte doğrulandı: aynı
    # mesafe değeri [ör. 0.6496527777777777] art arda onlarca kare boyunca
    # HİÇ değişmeden tekrarlandı, sonunda araç 4m ötedeki YEŞİL dubaya
    # sürüklenip ona çarptı, siyah hedefe değil): düz/dokusuz mat siyah bir
    # hedefte MIL'in iç örnekleyicisi (posSamples) güncel görsel özellik
    # bulamayınca update() yine de ok=True dönüp bbox'ı neredeyse HİÇ
    # değiştirmeden geri veriyor — "kilitli" görünüyor ama gerçekte artık
    # hedefi takip etmiyor. Bu durgun bbox, gerçek taze bir tespit gelene
    # kadar yon_hatasi'nı SESSİZCE bayat/yanlış bir değerde dondurup araca
    # yanlış yön komutu vermeye devam ediyordu — nadir taze tespitler
    # geldiğinde de sert bir "sıçrama" oluşturuyordu (donuk konumdan gerçek
    # konuma ani geçiş, kare-kare cx 621→439→248→426→220→380→62 gibi). Artık
    # bbox merkezi DURGUN_ESIK_KARE kare boyunca DURGUN_PIKSEL'den az
    # hareket ederse tracker gerçekten kayıp sayılıp sıfırlanıyor — CSRT'nin
    # sahte "kilitli" güveni artık uzun süre sürmüyor.
    DURGUN_ESIK_KARE = 15
    DURGUN_PIKSEL = 3.0

    def __init__(self):
        self._tracker = None
        self._bbox: tuple | None = None
        self._kayip_kare = 0
        self._durgun_kare = 0
        self._kilit = False

    def baslat(self, frame: np.ndarray, bbox: tuple) -> bool:
        """Tracker'ı verilen bbox ile başlat. Başarılıysa True döner.

        DÜZELTME (node çökmesi — canlı testte TEKRAR doğrulandı): dışarıdaki
        boyut/sınır kontrolü (bw>4, bh>4, kare içinde) her zaman yeterli
        değil — MIL, bbox nominal olarak geçerli olsa bile (kenara çok
        yakın örnekleme, dokusuz/düz bölge gibi nedenlerle) "posSamples.
        empty()" ile çökebiliyor. Artık init() çağrısı try/except ile
        sarmalanıyor — bu karede sessizce başarısız sayılır, node asla
        çökmez, bir sonraki tespitte tekrar denenir.
        """
        try:
            tracker = cv2.TrackerMIL_create()
            tracker.init(frame, bbox)
        except cv2.error:
            return False
        self._tracker    = tracker
        self._bbox       = bbox
        self._kayip_kare = 0
        self._durgun_kare = 0
        self._kilit      = True
        return True

    def guncelle(self, frame: np.ndarray) -> tuple | None:
        """
        Tracker'ı güncelle.

        Returns:
            Güncel bbox (x,y,w,h) veya None (tracker yok)
        """
        if self._tracker is None or not self._kilit:
            return None

        ok, bbox = self._tracker.update(frame)

        if ok:
            yeni_bbox = tuple(int(v) for v in bbox)
            if self._bbox is not None:
                eski_cx = self._bbox[0] + self._bbox[2] / 2.0
                eski_cy = self._bbox[1] + self._bbox[3] / 2.0
                yeni_cx = yeni_bbox[0] + yeni_bbox[2] / 2.0
                yeni_cy = yeni_bbox[1] + yeni_bbox[3] / 2.0
                if abs(yeni_cx - eski_cx) < self.DURGUN_PIKSEL and abs(yeni_cy - eski_cy) < self.DURGUN_PIKSEL:
                    self._durgun_kare += 1
                else:
                    self._durgun_kare = 0
            self._bbox       = yeni_bbox
            self._kayip_kare = 0
            if self._durgun_kare > self.DURGUN_ESIK_KARE:
                self.sifirla()
                return None
        else:
            self._kayip_kare += 1
            if self._kayip_kare > self.BEKLEME_KARE:
                # Çok uzun süredir kayıp → tracker'ı sıfırla
                self.sifirla()
                return None

        return self._bbox

    def sifirla(self):
        self._tracker    = None
        self._bbox       = None
        self._kayip_kare = 0
        self._durgun_kare = 0
        self._kilit      = False

    @property
    def kilitli(self) -> bool:
        return self._kilit


# ─── Ana Node ────────────────────────────────────────────────────────────────

class HedefAngajman(Node):

    # Temas yakın eşiği: bbox alanı görüntü alanının bu oranını geçince "yakın"
    TEMAS_ALAN_ORANI = 0.08

    def __init__(self):
        super().__init__('hedef_angajman_node')

        # ── Parametreler ──────────────────────────────────────────────────
        # 'hedef_renk' parametresi manuel test için "r,g,b" biçiminde ham
        # RGB kabul eder (örn. '20,20,20') — boşsa hedef İHA'dan gelene
        # kadar bekler (bkz. tespit_renk_callback).
        self.declare_parameter('hedef_renk',      '')
        # DÜZELTME (mesafe tahmini gerçek kameradan ~1.87x sapıyordu):
        # front_camera (ironborn_usv/model.sdf) horizontal_fov=1.2 rad,
        # width=1280px — pinhole modeliyle gerçek odak uzaklığı
        # f=(1280/2)/tan(1.2/2)≈935.5px'tir. Eski varsayılan (500.0) bu
        # değerin ~%53'ü kadardı; mesafe = focal*gercek_cap/piksel_gen
        # formülü gereği bu, GERÇEK mesafeyi sistematik olarak ~%47 DÜŞÜK
        # gösteriyordu — araç fiziksel olarak hâlâ ~1.1m uzaktayken
        # mesafe_angajman(0.6m) eşiğinin altına düşmüş SANIYORDU (ve aynı
        # yanlış mesafe pid_kontrolcu'daki hız rampasını da erken
        # düşürüyordu). Gerçek değere düzeltildi.
        self.declare_parameter('focal_length',    935.5)
        # DÜZELTME (gerçek fiziksel temas olmadan "başarı" onaylanıyordu —
        # canlı testte doğrulandı): 5.0m'lik eski değer, dubadan hâlâ 5m
        # uzaktayken bile (kamera bbox-boyutu tahminine göre) angajman_hazir'ı
        # tetikliyordu — araç "temas" ile görevi bitiriyordu ama gerçekte
        # dubaya hiç değmemiş oluyordu (canlı testte konum: duba (140,-4)
        # iken araç (140.1,-1.3)'te durup "tamamlandı" verdi). Katamaranın
        # gövde yarı genişliği (~0.40m) + duba çarpışma yarıçapı (0.15-0.25m)
        # gerçek minimum temas mesafesi ~0.55-0.65m'dir.
        #
        # DÜZELTME (KRİTİK — angajman_hazir bu sefer HİÇ tetiklenmiyordu,
        # canlı testte doğrulandı: araç gerçekten dubaya ~1.3m'ye kadar
        # yaklaştı ama "temas" hiç onaylanmadı, görev 120s son çare zaman
        # aşımıyla bitti): mesafe = focal_length*gerçek_çap/piksel_gen
        # formülü, kontür kare YÜKSEKLİĞİNİ (360px @ calisma_genislik=640,
        # 1280x720'den ölçeklenmiş) aşamaz — hedef kareyi tam doldurunca
        # piksel_gen artık büyüyemez, mesafe bu noktada bir TABANA
        # (floor'a) saturasyona uğrar: focal_length(935.5)*0.5(ölçek)*0.50m
        # / 360px ≈ 0.6497m. Yani kamera fiziksel olarak 0.6497m'nin
        # ALTINDA bir mesafe HİÇBİR ZAMAN raporlayamıyor — eski eşik (0.6)
        # bu tabanın altında olduğundan matematiksel olarak ULAŞILAMAZDI.
        # Eşik, bu doygunluk tabanının güvenli biraz üzerine (0.75m)
        # çekildi — hâlâ gerçek temas mesafesi aralığında (kare tamamen
        # dolduğunda araç zaten dubaya bitişik), ama artık kameranın
        # gerçekten ölçebileceği bir değer.
        self.declare_parameter('mesafe_angajman', 0.75)
        self.declare_parameter('yon_tolerans',    0.15)
        self.declare_parameter('display',         False)
        self.declare_parameter('mode',            'sim')
        self.declare_parameter('temas_alan_oran', self.TEMAS_ALAN_ORANI)
        # DÜZELTME (sistem CPU tıkanıklığı): kamera 1280x720 @ 30Hz; GİA +
        # CSRT tracker + Canny tabanlı siyah duba tespiti tam çözünürlükte
        # tek başına ~4.7 çekirdek tüketip diğer node'ların (özellikle
        # pid_kontrolcu'nun 20Hz zamanlayıcısının) zamanlamasını bozuyordu.
        # Tüm GİA/tespit/CSRT işlemi küçültülmüş çalışma genişliğinde yapılır.
        self.declare_parameter('calisma_genislik', 640)

        self._focal_length_taban = self.get_parameter('focal_length').value
        self.focal_length     = self._focal_length_taban
        self.mesafe_angajman  = self.get_parameter('mesafe_angajman').value
        self.yon_tolerans     = self.get_parameter('yon_tolerans').value
        self.display          = self.get_parameter('display').value
        self.mode             = self.get_parameter('mode').value
        self._temas_oran      = self.get_parameter('temas_alan_oran').value
        self._calisma_genislik = self.get_parameter('calisma_genislik').value

        self.bridge = CvBridge()

        # ── Renk tespiti yapılandırması ───────────────────────────────────
        # DÜZELTME (KRİTİK — siyah duba tespiti kırmızıyı siyah sanıyordu,
        # canlı testte kanıtlandı): eski _siyah_duba_bul() "kırmızı/yeşil
        # OLMAYAN en büyük kontur" mantığıyla (eleme yöntemi) çalışıyordu.
        # Kırmızı/yeşil maskeleri bir karede (aydınlatma/açı nedeniyle)
        # hedefi TAM kapsayamazsa, elenmeyen kalıntı KIRMIZI/YEŞİL
        # DUBANIN KENDİSİ "siyah" olarak seçilebiliyordu — canlı testte
        # doğrulandı: siyah istenince araç ısrarla +y yönüne (kırmızı
        # dubanın gerçek konumu) sürüklendi, y=9.6'ya kadar savruldu.
        # Doğrudan renk eşleştirme (öklid/quantize) eleme yönteminin yerini
        # tamamen aldı — artık TEK bir dinamik dedektör var (bkz.
        # _hedef_dedektoru_kur), hedef HANGİ renkte olursa olsun (sabit 3
        # sınıfla sınırlı değil) aynı doğrudan yöntemle kuruluyor.
        self.hedef_rgb: tuple[int, int, int] | None = None
        self.det_hedef: ColorDetector | None = None
        self._hedef_dusuk_doygunluk: bool = False
        self._diger_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))

        # ── CSRT Tracker ──────────────────────────────────────────────────
        self._csrt = CSRTTakipci()

        # ── Durum ─────────────────────────────────────────────────────────
        self.iha_kilitli     = False
        self.ts3_sayac       = 0
        # DÜZELTME (TS3 log spam'i): TS3 yakın-yanlış-hedef durumu artık
        # yükselen kenarda (bir kez) sayılıyor — bkz. image_callback.
        self._ts3_yakinlik_aktif: bool = False
        self._gorev_durum:   str  = 'BEKLE'   # TS3 yalnızca PARKUR3'te anlamlı
        self._goruntu_alani  = 1.0   # kamera çözünürlüğünün piksel alanı
        self._son_hedef: dict | None = None
        # DÜZELTME (CSRT yanlış-kilit hatası): Canlı testte CSRT/MIL tracker
        # bir kez (tek bir hatalı HSV eşleşmesiyle) YANLIŞ bir cisme (örn.
        # siyah duba) kilitlenip bunu SONSUZA DEK doğru kabul ediyordu —
        # kod, takip edilen bölgenin hâlâ gerçekten hedef renkte olduğunu
        # bir daha asla kontrol etmiyordu. Sonuç: araç dakikalarca yanlış
        # yöne (yon_hatasi hep aynı, mesafe hiç değişmeden) sürüklendi.
        # Artık CSRT'ye SADECE taze bir HSV eşleşmesi (hedef_duba) olmadan
        # art arda çok fazla kare boyunca güvenilmiyor; bu süre aşılırsa
        # tracker sıfırlanıp yeniden gerçek tespit bekleniyor.
        # DÜZELTME (yanlış dubaya kayma): 45 kare (~1.5s), tracker'ın taze
        # tespit olmadan kendi başına sürüklenmesi için fazla zaman
        # tanıyordu — hedef dubalar yalnızca 4m arayla kümelenmişken bu
        # süre içinde komşu dubaya kayıp bir daha düzeltilmiyordu (artık
        # taze tespit geldiğinde HER KARE yeniden senkronize ediliyor —
        # bkz. image_callback — ama tespit TAMAMEN kaybolduğunda tracker'ın
        # yine de çok uzun süre "kör" güvenilmemesi için bu süre de kısaltıldı).
        self._csrt_dogrulanmadan_kare: int = 0
        # DÜZELTME (kilit tamamen kayboluyor, canlı testte kanıtlandı):
        # 10 kare (~0.3s), uzak mesafede küçük/seyrek tespitler arasında
        # CSRT'nin köprü kurmasına yetmiyordu — birkaç kare boyunca tespit
        # gelmeyince tracker sıfırlanıyor, _son_hedef kayboluyor,
        # yon_hatasi kalıcı olarak 0.0'a düşüyor ve araç o andaki (yanlış)
        # yönde sonsuza dek dümdüz gidiyordu. 30 kareye (~1s) çıkarıldı —
        # image_callback zaten HER taze/doğru tespitte tracker'ı yeniden
        # senkronize ettiğinden (yanlış dubaya kalıcı kayma riski o fixle
        # giderildi), daha uzun bir tolerans artık güvenli.
        self._csrt_max_dogrulanmadan_kare: int = 30   # ~1s @ 30fps

        # Manuel test/gerçek mod için başlangıç RGB'si ("r,g,b" parametre)
        baslangic_rgb = CLI.parse_rgb(self.get_parameter('hedef_renk').value)
        if baslangic_rgb is not None:
            self._hedef_dedektoru_kur(baslangic_rgb)

        # ── Subscriber ────────────────────────────────────────────────────
        # DÜZELTME (topic isim uyuşmazlığı): Burası önceden /ironborn/iha/
        # tespit_renk'i dinliyordu ama gorev_yoneticisi + iha_udp_koprusu
        # ikisi de /ironborn/iha/hedef_renk kullanıyor — bu node hiçbir zaman
        # gerçek/sahte İHA renk sinyalini ALMIYORDU, self.hedef_renk hep ''
        # kalıyordu, bu yüzden kendi kamera/HSV tabanlı hedef tespiti asla
        # eşleşmiyordu (gerçek görsel kilitlenme hiç çalışmıyordu).
        self.create_subscription(Image,  '/ironborn/camera/image_raw',  self.image_callback,        10)
        self.create_subscription(String, '/ironborn/iha/hedef_renk',    self.tespit_renk_callback,  10)
        self.create_subscription(Bool,   '/ironborn/iha/kilitli',       self.kilitli_callback,      10)
        self.create_subscription(String, '/ironborn/gorev/durum',      self._cb_gorev_durum,       10)

        # ── Publisher ─────────────────────────────────────────────────────
        self.pub_tespit        = self.create_publisher(String,  '/ironborn/hedef/tespit',        10)
        self.pub_yon_hatasi    = self.create_publisher(Float32, '/ironborn/hedef/yon_hatasi',    10)
        self.pub_mesafe        = self.create_publisher(Float32, '/ironborn/hedef/mesafe',        10)
        self.pub_goruntu       = self.create_publisher(Image,   '/ironborn/hedef/goruntu',       10)
        self.pub_angajman_hazir= self.create_publisher(Bool,    '/ironborn/hedef/angajman_hazir',10)
        # DÜZELTME (daha güvenilir gerçek temas sinyali): angajman_hazir
        # mesafe/tolerans şartı gerektirir — aşırı yakın menzilde (duba
        # kare dışına taşınca) bu şart hiç sağlanmayabilir, gerçek temas
        # kaçırılabilir (canlı testte doğrulandı: araç dubadan 1m içinden
        # geçti ama kamera onayı hiç gelmedi, görev pozisyon güvenlik
        # ağıyla bitti). Bu yeni sinyal MESAFE/TOLERANS ARANMADAN, yalnızca
        # "bu karede DOĞRU renkte bir duba görülüyor mu" sorusuna cevap
        # verir — gorev_yoneticisi bunu LiDAR'ın gerçek mesafe ölçümüyle
        # (/ironborn/lidar/temas) birleştirerek renk + gerçek yakınlığı
        # birlikte doğrulayan daha sağlam bir temas onayı kurar.
        self.pub_renk_gorundu  = self.create_publisher(Bool,    '/ironborn/hedef/renk_gorundu',  10)
        self.pub_ts3_uyari     = self.create_publisher(Bool,    '/ironborn/hedef/ts3_uyari',     10)
        self.pub_temas_yakin   = self.create_publisher(Bool,    '/ironborn/hedef/temas_yakin',   10)
        self.pub_debug         = self.create_publisher(Image,   '/vision/debug_image',           10)

        # ── Video kaydı ───────────────────────────────────────────────────
        self.video_writer = None
        record_dir = os.path.expanduser('~/ironborn_ws/recordings')
        os.makedirs(record_dir, exist_ok=True)
        ts = int(time.time())
        # DÜZELTME (Şartname §4.2 Dosya 1): işlenmiş kamera verisi mp4
        # formatında teslim edilmeli — XVID/.avi şartnameye uymuyordu.
        self.video_path = os.path.join(record_dir, f'hedef_angajman_{ts}.mp4')

        self.get_logger().info(
            f'HedefAngajman başlatıldı | mod={self.mode} '
            f'temas_oran={self._temas_oran}'
        )

    # ════════════════════════════════════════════════════════════════════════
    # CALLBACK'LER
    # ════════════════════════════════════════════════════════════════════════

    def _hedef_dedektoru_kur(self, rgb: tuple[int, int, int]):
        """Verilen ham RGB için dinamik ColorDetector kurar/günceller.

        DÜZELTME (sabit 3 renge kilitlenme): eskiden yalnızca
        red/green/black için önceden hazırlanmış 3 dedektörden biri
        seçiliyordu. Artık İHA'dan HANGİ RGB gelirse gelsin (ida_renk_
        tespiti.py'deki quantize/tolerans mantığıyla) o renge özgü TEK bir
        dedektör anlık olarak kuruluyor — yarışmada tanımsız bir hedef
        renk (örn. mavi) geldiğinde de çalışır.
        """
        self.hedef_rgb = rgb
        conf = Config(target_rgb=rgb, tolerance=40, min_area=500,
                      use_clahe=True, quantize_bins=4)
        self.det_hedef = ColorDetector(conf)
        # DÜZELTME (siyah hedef, komşu renkli dubaların gölgeli yüzüyle
        # karışıyordu — bkz. _golge_mi): yalnızca hedef rengin KENDİSİ
        # neredeyse renksizse (siyah/gri gibi düşük doygunluk) bu kontrol
        # anlamlı; parlak renkli bir hedef için gereksiz/yanlış pozitif
        # riskine girmemek için yalnızca bu durumda etkinleştirilir.
        r, g, b = rgb
        hedef_hsv = cv2.cvtColor(np.uint8([[[b, g, r]]]), cv2.COLOR_BGR2HSV)[0, 0]
        self._hedef_dusuk_doygunluk = bool(hedef_hsv[1] < 60)

    def tespit_renk_callback(self, msg: String):
        if self.iha_kilitli:
            return
        rgb = CLI.parse_rgb(msg.data)
        if rgb is None:
            self.get_logger().warn(f'Geçersiz hedef RGB verisi göz ardı edildi: {msg.data!r}')
            return
        if rgb != self.hedef_rgb:
            self._hedef_dedektoru_kur(rgb)
            self._csrt.sifirla()   # renk değişince tracker'ı sıfırla
            # DÜZELTME: _son_hedef önceki renge ait olabilir — o da
            # sıfırlanmazsa yeni renk için yanlış bir "son bilinen konum"
            # olarak sızabilir.
            self._son_hedef = None
            self._csrt_dogrulanmadan_kare = 0
            self.get_logger().info(f'Hedef renk güncellendi: RGB{rgb}')

    def kilitli_callback(self, msg: Bool):
        self.iha_kilitli = msg.data
        if self.iha_kilitli:
            self.get_logger().info(
                f'HEDEF KİLİTLENDİ: RGB{self.hedef_rgb}. Angajmana hazırlanılıyor.')

    def _cb_gorev_durum(self, msg: String):
        """gorev_yoneticisi'nden görev durumu — TS3 yalnızca PARKUR3'te değerlendirilir."""
        self._gorev_durum = msg.data

    # ════════════════════════════════════════════════════════════════════════
    # SU YANSIMASI FILTRELEME
    # ════════════════════════════════════════════════════════════════════════

    def _su_yansimasi_kaldir(self, hsv: np.ndarray, mask: np.ndarray,
                              hedef_rgb: tuple | None = None) -> np.ndarray:
        lower_water = np.array([85, 30, 0])
        upper_water = np.array([130, 255, 255])

        # DÜZELTME (mavi/camgöbeği hedef tamamen siliniyordu — sentetik
        # testte doğrulandı: mavi hedef alanı 2488px'den 0'a düştü): su
        # yansıması bandı (H 85-130) mavi/camgöbeği tonlarını da kapsıyor.
        # Hedefin KENDİ rengi de bu banda düşüyorsa (örn. yarışmada mavi
        # bir duba — sim'de tanımlı olmayan bir renk), bu hue tabanlı
        # maskeleme gerçek hedefi su sanıp TAMAMEN siliyordu. Hedefin rengi
        # biliniyorsa ve bu bandın içindeyse, hue tabanlı su bastırması bu
        # çağrı için atlanır — yalnızca parlama/yansıma (aşağıdaki
        # reflection bileşeni, hue'dan bağımsız) uygulanmaya devam eder.
        hue_ile_su_bastir = True
        if hedef_rgb is not None:
            r, g, b = hedef_rgb
            hedef_hue = int(cv2.cvtColor(np.uint8([[[b, g, r]]]), cv2.COLOR_BGR2HSV)[0, 0, 0])
            if lower_water[0] <= hedef_hue <= upper_water[0]:
                hue_ile_su_bastir = False

        if hue_ile_su_bastir:
            water_mask = cv2.inRange(hsv, lower_water, upper_water)
            mask = cv2.bitwise_and(mask, cv2.bitwise_not(water_mask))

        h, w = hsv.shape[:2]
        v = hsv[:, :, 2]
        bright_mask = (v > 200).astype(np.uint8) * 255
        bottom_30   = int(h * 0.7)
        reflection  = np.zeros_like(mask)
        reflection[bottom_30:, :] = bright_mask[bottom_30:, :]
        mask = cv2.bitwise_and(mask, cv2.bitwise_not(reflection))
        return mask

    # ════════════════════════════════════════════════════════════════════════
    # RENK-BAĞIMSIZ "DİĞER NESNE" TARAMASI (TS3 yanlış hedef uyarısı için)
    # ════════════════════════════════════════════════════════════════════════

    def _diger_nesneleri_bul(self, frame_gia: np.ndarray, hsv: np.ndarray,
                              hedef_mask: np.ndarray | None) -> list[dict]:
        """Su/parlama VE hedef renk maskesi DIŞINDA kalan cisimleri bulur.

        DÜZELTME (sabit 3 renge kilitlenme): TS3 "yanlış hedefe yaklaşma"
        uyarısı eskiden yalnızca sabit red/green/black dedektörlerinin
        eşleşmediği konturlara bakıyordu — hedef rengi artık sabit
        olmadığından "diğer dubalar" da artık belirli bir renk ismine
        değil, genel olarak su/parlama olmayan VE hedef renkte olmayan
        her büyük kontura bakılarak bulunuyor (renk-bağımsız).
        """
        h, w = hsv.shape[:2]
        tum_beyaz = np.full((h, w), 255, dtype=np.uint8)
        nesne_mask = self._su_yansimasi_kaldir(hsv, tum_beyaz)
        if hedef_mask is not None:
            nesne_mask = cv2.bitwise_and(nesne_mask, cv2.bitwise_not(hedef_mask))

        # DÜZELTME (gökyüzü/ufuk pusu "duba" sanılıyordu — canlı testte
        # doğrulandı: RGB(236,206,188) soluk bir bölge, kare merkezinde,
        # "mesafe"=0.2m ile YANLIŞ HEDEF uyarısını anında tetikledi):
        # su-hue + parlama DIŞINDAKİ her piksel gerçek bir cisim değil —
        # açık gökyüzü/pus genelde düşük doygunluk + yüksek parlaklıkla
        # (soluk/beyazımsı) görünür ve su hue bandına (mavi/camgöbeği)
        # girmeyebilir. Gerçek dubalar (kırmızı/yeşil/mat siyah) ya
        # yüksek doygunluklu ya da koyu/düşük parlaklıklıdır — soluk
        # (düşük doygunluk + yüksek parlaklık) bölgeler de elenir.
        s = hsv[:, :, 1]
        v = hsv[:, :, 2]
        soluk_mask = ((s < 60) & (v > 150)).astype(np.uint8) * 255
        nesne_mask = cv2.bitwise_and(nesne_mask, cv2.bitwise_not(soluk_mask))

        nesne_mask = cv2.morphologyEx(nesne_mask, cv2.MORPH_OPEN, self._diger_kernel, iterations=1)
        nesne_mask = cv2.morphologyEx(nesne_mask, cv2.MORPH_CLOSE, self._diger_kernel, iterations=2)

        contours, _ = cv2.findContours(nesne_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        sonuc = []
        for cnt in contours:
            alan = cv2.contourArea(cnt)
            if alan < 500:
                continue
            x, y, bw, bh = cv2.boundingRect(cnt)
            cx, cy = x + bw // 2, y + bh // 2
            cnt_mask = np.zeros((h, w), dtype=np.uint8)
            cv2.drawContours(cnt_mask, [cnt], -1, 255, -1)
            mean_bgr = cv2.mean(frame_gia, mask=cnt_mask)[:3]
            mean_rgb = (int(round(mean_bgr[2])), int(round(mean_bgr[1])), int(round(mean_bgr[0])))
            piksel_gen = max(bw, bh)
            mesafe = (self.focal_length * 0.50) / piksel_gen if piksel_gen > 0 else -1
            sonuc.append({
                'rgb':    mean_rgb,
                'cx':     int(cx),
                'cy':     int(cy),
                'mesafe': float(mesafe),
                'bbox':   [int(x), int(y), int(bw), int(bh)],
                'alan':   int(bw * bh),
            })
        return sonuc

    # ════════════════════════════════════════════════════════════════════════
    # SİYAH HEDEF / GÖLGE AYRIMI
    # ════════════════════════════════════════════════════════════════════════

    def _golge_mi(self, hsv: np.ndarray, cnt: np.ndarray, w: int, h: int) -> bool:
        """Kontürün gerçek mat-siyah bir cisim mi, yoksa renkli bir dubanın
        gölgeli/karanlık yüzü mü olduğunu ayırt eder.

        DÜZELTME (siyah hedef komşu renkli dubaların gölgesiyle karışıyordu
        — canlı testte doğrulandı: tespit cx'i art arda çerçevenin bir
        ucundan öbür ucuna sıçradı [621→439→248→426→220→380→62], mesafe
        hiç monoton azalmadı, araç gerçek hedefe hiç yönelmedi/temas
        etmedi): hedef dubalar yalnızca 4m arayla kümelenmiş; yönlü
        aydınlatma altında kırmızı/yeşil dubanın gölgeli tarafı da düşük
        RGB değerlerine düşüp "siyah" kontürüyle eşleşebiliyor. Gerçek mat
        siyah bir cismin çevresi (gölge haricinde) böyle güçlü doygunluklu
        bir renk GEÇİŞİ göstermez; renkli bir dubanın gölgeli tarafı ise
        hemen yanında kendi parlak/doygun renginin devamını taşır. Kontürü
        saran halkada baskın olarak yüksek doygunluklu piksel varsa, bu
        kontür reddedilir (gerçek hedef sayılmaz).
        """
        x, y, bw, bh = cv2.boundingRect(cnt)
        pad = max(4, int(0.3 * max(bw, bh)))
        x0, y0 = max(0, x - pad), max(0, y - pad)
        x1, y1 = min(w, x + bw + pad), min(h, y + bh + pad)

        ring_mask = np.zeros((h, w), dtype=np.uint8)
        cv2.rectangle(ring_mask, (x0, y0), (x1, y1), 255, -1)
        inner_mask = np.zeros((h, w), dtype=np.uint8)
        cv2.drawContours(inner_mask, [cnt], -1, 255, -1)
        ring_only = cv2.bitwise_and(ring_mask, cv2.bitwise_not(inner_mask))

        # DÜZELTME (mavi su yanlışlıkla "gölge kanıtı" sayılıyordu — sentetik
        # testte doğrulandı: gerçek siyah duba, çevresindeki mavi suyun
        # KENDİSİ yüksek doygunluklu olduğu için hatalı biçimde reddedildi):
        # su kendi başına doygunluklu bir renktir ama "komşu renkli duba"
        # kanıtı DEĞİLDİR — halka değerlendirmesinden önce su hue bandı
        # (bkz. _su_yansimasi_kaldir) çıkarılır.
        lower_water = np.array([85, 30, 0])
        upper_water = np.array([130, 255, 255])
        water_mask = cv2.inRange(hsv, lower_water, upper_water)
        ring_only = cv2.bitwise_and(ring_only, cv2.bitwise_not(water_mask))

        ring_s = hsv[:, :, 1][ring_only > 0]
        if ring_s.size == 0:
            return False
        return float(np.mean(ring_s > 100)) > 0.35

    # ════════════════════════════════════════════════════════════════════════
    # ANA GÖRÜNTÜ CALLBACK
    # ════════════════════════════════════════════════════════════════════════

    def image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(str(e))
            return

        orig_h, orig_w = frame.shape[:2]

        # DÜZELTME (sistem CPU tıkanıklığı): ağır GİA/CSRT/Canny işlemi
        # küçültülmüş çalışma çözünürlüğünde yapılır. yon_hatasi zaten w/2'ye
        # normalize edildiği için (oran) çözünürlükten bağımsızdır; mesafe
        # hesabı focal_length'i aynı oranla küçülterek tutarlı kalır.
        olcek = min(1.0, self._calisma_genislik / orig_w) if orig_w > 0 else 1.0
        if olcek < 1.0:
            frame = cv2.resize(
                frame, (int(orig_w * olcek), int(orig_h * olcek)),
                interpolation=cv2.INTER_AREA,
            )
        self.focal_length = self._focal_length_taban * olcek

        h, w = frame.shape[:2]
        self._goruntu_alani = float(h * w)

        # GİA ön işleme
        frame_gia = gia_on_isleme(frame)
        hsv = cv2.cvtColor(frame_gia, cv2.COLOR_BGR2HSV)

        # ── Hedef renk maskesi — İHA'dan gelen ham RGB'ye göre DİNAMİK ────
        # (bkz. _hedef_dedektoru_kur; sabit red/green/black yerine tek dedektör)
        if self.det_hedef is not None:
            mask_hedef = self.det_hedef.create_mask(frame_gia)
            mask_hedef = self._su_yansimasi_kaldir(hsv, mask_hedef, hedef_rgb=self.hedef_rgb)
            hedef_cnt, hedef_alan = self.det_hedef.find_contour(mask_hedef)
            # DÜZELTME (bkz. _golge_mi): siyah/gri gibi düşük doygunluklu
            # hedeflerde, komşu renkli bir dubanın gölgeli yüzü de bu
            # maskeye düşebiliyordu — çevresi güçlü doygunluklu bir renkle
            # sarılıysa bu kontür reddedilir (gerçek hedef sayılmaz).
            if (
                hedef_cnt is not None
                and self._hedef_dusuk_doygunluk
                and self._golge_mi(hsv, hedef_cnt, mask_hedef.shape[1], mask_hedef.shape[0])
            ):
                hedef_cnt, hedef_alan = None, 0.0
        else:
            mask_hedef = None
            hedef_cnt, hedef_alan = None, 0.0

        hedef_duba = None
        if hedef_cnt is not None:
            x, y, bw, bh = cv2.boundingRect(hedef_cnt)
            cx = x + bw // 2
            cy = y + bh // 2
            piksel_gen = max(bw, bh)
            mesafe = (self.focal_length * 0.50) / piksel_gen if piksel_gen > 0 else -1
            hedef_duba = {
                'cx':     int(cx),
                'cy':     int(cy),
                'mesafe': float(mesafe),
                'bbox':   [int(x), int(y), int(bw), int(bh)],
                'cnt':    hedef_cnt,
                'alan':   int(bw * bh),
            }

        # Hedef renkte OLMAYAN diğer cisimler — renk-bağımsız genel tarama,
        # TS3 "yanlış hedefe yaklaşma" uyarısı için (bkz. _diger_nesneleri_bul)
        diger_objeler = self._diger_nesneleri_bul(frame_gia, hsv, mask_hedef)

        # ── CSRT Tracker güncelleme / başlatma ────────────────────────────

        # DÜZELTME (nokta-boş menzilde renk maskesi sıçraması — canlı testte
        # kanıtlandı): çok yakın mesafede (birden fazla büyük renkli cisim
        # kareyi doldururken) taze HSV eşleşmesi bazen GERÇEK hedeften çok
        # uzak, sahte bir konuma sıçrıyordu (ör. yon_hatasi arka arkaya
        # +0.94 → -0.90 → +0.60 → -0.93 gibi kare kare sert işaret
        # değiştiriyordu — su yansıması/parıltı gibi ikincil bir renkli
        # bölge en büyük kontur olarak seçilmiş olmalı). Bu, sürdürülmüş
        # yakınsamanın hiç oluşmamasına, aracın hedefin tam üzerinde
        # titreşerek asılı kalmasına yol açtı (canlı testte doğrulandı:
        # ~0.7m'de defalarca gerçek onaya çok yaklaşıp hiç tetiklenmedi).
        # CSRT zaten kilitliyken, taze eşleşme CSRT'nin şu anki
        # konumundan çok uzaksa (kare genişliğinin %30'undan fazla) sahte
        # kabul edilip bu karede YOK SAYILIYOR — CSRT kendi (daha kararlı)
        # izlemesiyle köprü kurmaya devam ediyor.
        if hedef_duba and self._csrt.kilitli and self._csrt._bbox is not None:
            csrt_cx = self._csrt._bbox[0] + self._csrt._bbox[2] / 2.0
            if abs(hedef_duba['cx'] - csrt_cx) > 0.30 * w:
                hedef_duba = None

        if hedef_duba:
            self._csrt_dogrulanmadan_kare = 0
            # DÜZELTME (yanlış dubaya kayma — canlı testte doğrulandı): eskiden
            # CSRT yalnızca "hiç kilitli değilse" (self._csrt.kilitli==False)
            # başlatılıyordu — bir kez kilitlendikten sonra, o karede TAZE ve
            # DOĞRU bir hedef_duba mevcut olsa BİLE tracker o gerçek konuma
            # ASLA yeniden senkronize edilmiyordu; yalnızca kendi iç görsel
            # takibine güveniliyordu. MIL renk değil genel görsel özelliklere
            # göre takip ettiğinden, hedef dubalar birbirine yakınken (x=140'ta
            # yalnızca 4m arayla, aynı silindirik şekil) tracker sessizce
            # KOMŞU (yanlış renkte) dubaya kayabiliyor ve bu kayma bir daha asla
            # düzeltilmiyordu (araç dakikalarca yanlış yöne sürüklendi — canlı
            # testte doğrulandı). Artık taze/doğru bir tespit HER KAREDE
            # tracker'ı o gerçek konuma yeniden senkronize ediyor — CSRT
            # yalnızca tespitin GEÇİCİ olarak kaybolduğu birkaç kare arasında
            # köprü görevi görüyor, asla uzun süre kendi başına sürüklenmiyor.
            x, y, bw, bh = hedef_duba['bbox']
            # DÜZELTME (node çökmesi — canlı testte doğrulandı): dejenere
            # bir bbox (sıfır/negatif genişlik-yükseklik veya kare sınırları
            # dışına taşan) cv2.TrackerMIL.init()'i "posSamples.empty()"
            # assertion hatasıyla çökertip TÜM hedef_angajman node'unu
            # (dolayısıyla Parkur-3'ün tüm görsel servosunu) öldürüyordu.
            # Artık başlatmadan önce bbox geçerliliği kontrol ediliyor;
            # geçersizse bu karede sessizce atlanır, bir sonraki tespitte
            # tekrar denenir.
            gecerli_bbox = (
                bw > 4 and bh > 4
                and x >= 0 and y >= 0
                and x + bw <= w and y + bh <= h
            )
            if gecerli_bbox:
                self._csrt.baslat(frame_gia, (x, y, bw, bh))
        elif self._csrt.kilitli:
            # DÜZELTME (yanlış kilit): taze bir HSV eşleşmesi olmadan CSRT'ye
            # sınırsız güvenilmez — çok uzun sürerse (muhtemelen yanlış bir
            # cismi takip ediyor) sıfırlanıp yeniden tespit beklenir.
            self._csrt_dogrulanmadan_kare += 1
            if self._csrt_dogrulanmadan_kare > self._csrt_max_dogrulanmadan_kare:
                self.get_logger().warn(
                    f'CSRT {self._csrt_dogrulanmadan_kare} kare boyunca taze renk '
                    f'eşleşmesi olmadan takip etti — yanlış kilit riski, sıfırlanıyor.'
                )
                self._csrt.sifirla()
                self._son_hedef = None
                self._csrt_dogrulanmadan_kare = 0

        csrt_bbox = self._csrt.guncelle(frame_gia)

        # ── Yön hatası ve mesafe ─────────────────────────────────────────
        yon_hatasi    = 0.0
        hedef_mesafe  = -1.0
        hedef_bulundu = False

        if hedef_duba:
            hedef_bulundu = True
            self._son_hedef = hedef_duba
            hedef_mesafe = hedef_duba['mesafe']
            yon_hatasi   = (hedef_duba['cx'] - w / 2) / (w / 2)
        elif csrt_bbox is not None:
            # CSRT son bilinen konumu kullan
            x, y, bw, bh = csrt_bbox
            cx = x + bw // 2
            yon_hatasi   = (cx - w / 2) / (w / 2)
            hedef_mesafe = (self.focal_length * 0.50) / max(bw, bh) if max(bw, bh) > 0 else -1
        elif self._son_hedef:
            self.get_logger().debug('Hedef kayıp — son bilinen konum kullanılıyor')
            yon_hatasi   = (self._son_hedef['cx'] - w / 2) / (w / 2)
            hedef_mesafe = self._son_hedef['mesafe']

        # ── TS3 yanlış hedef uyarısı ─────────────────────────────────────
        # DÜZELTME (log spam — canlı testte 1262 kez art arda aynı ERROR):
        # İki ayrı sorun vardı:
        #  1) Bu kontrol görev durumundan habersizdi; PARKUR1/PARKUR2
        #     sırasında bile (iha_kilitli erken True olduğunda) her kamera
        #     karesinde çalışıyordu. TS3 kavramsal olarak yalnızca Parkur-3
        #     kamikaze angajmanı sırasında anlamlı (KTR §5.5.3) — artık
        #     yalnızca gorev_yoneticisi PARKUR3 durumundayken değerlendirilir.
        #  2) Koşul sağlandığı SÜRECE her karede sayaç artıp yeniden ERROR
        #     basıyordu (aynı yaklaşım olayı yüzlerce kez sayılıyordu).
        #     Artık yalnızca yükselen kenarda (yeni bir yaklaşım başladığında)
        #     bir kez sayılır/loglanır.
        if self._gorev_durum == 'PARKUR3' and self.hedef_rgb is not None and self.iha_kilitli:
            # DÜZELTME (TS3 histerezis sıçraması — canlı testte kanıtlandı):
            # tek bir eşik (0.8m) kullanmak, diğer dubanın kamera bbox
            # tabanlı gürültülü mesafe tahmini eşiğin etrafında salınırken
            # her karede yeni bir "yükselen kenar" (dolayısıyla yeni bir
            # uyarı yayını) tetikliyordu. Bu, gorev_yoneticisi'ndeki 3.0s
            # soğuma penceresinin (son uyarıdan bu yana geçen süre) gerçek
            # yaklaşımın SONUNA kadar hiç temizlenmemesine yol açtı — canlı
            # testte >20 ardışık TS3 ERROR'u ve gerçek temas onayı 60s'lik
            # son çareden ancak 2.7s SONRA geldi (görev zaten bitmişti).
            # Artık giriş/çıkış eşiği ayrı: içerideyken çıkmak için mesafe
            # 1.2m'yi aşmalı — küçük gürültü artık yeni tetikleme yaratmıyor.
            esik = 1.2 if self._ts3_yakinlik_aktif else 0.8
            # diger_objeler zaten hedef renk maskesi hariç tutularak
            # kuruldu (bkz. _diger_nesneleri_bul) — ayrıca renk karşılaştırması
            # gerekmez.
            yakin_yanlis = any(0 < d['mesafe'] < esik for d in diger_objeler)
            if yakin_yanlis and not self._ts3_yakinlik_aktif:
                self.get_logger().warn('!! YANLIŞ HEDEF YAKLAŞIMI !!')
                self.pub_ts3_uyari.publish(Bool(data=True))
                self.ts3_sayac += 1
                if self.ts3_sayac == 1:
                    self.get_logger().warn('TS3=1: Puan 100→50 düştü')
                elif self.ts3_sayac >= 2:
                    self.get_logger().error('TS3=2: Puan 50→5 düştü')
            self._ts3_yakinlik_aktif = yakin_yanlis

        # ── Temas yakın sinyali — bbox alanı büyüdükçe ───────────────────
        temas_yakin = False
        if hedef_duba and hedef_duba['alan'] > 0:
            alan_orani = hedef_duba['alan'] / self._goruntu_alani
            temas_yakin = alan_orani > self._temas_oran
            if temas_yakin:
                self.get_logger().info(
                    f'TEMAS YAKIN — bbox_alan={hedef_duba["alan"]} '
                    f'oran={alan_orani:.3f}'
                )

        # ── Angajman hazır kontrolü ───────────────────────────────────────
        angajman_hazir = (
            self.iha_kilitli
            and hedef_bulundu
            and abs(yon_hatasi) < self.yon_tolerans
            and 0 < hedef_mesafe < self.mesafe_angajman
        )

        # ── Yayınlar ──────────────────────────────────────────────────────
        diger = [{'rgb': d['rgb'], 'cx': d['cx'], 'mesafe': d['mesafe']}
                 for d in diger_objeler]

        msg_json = {
            'hedef_rgb':     list(self.hedef_rgb) if self.hedef_rgb else None,
            'tespit':        hedef_bulundu,
            'cx':            hedef_duba['cx'] if hedef_duba else -1,
            'cy':            hedef_duba['cy'] if hedef_duba else -1,
            'mesafe':        float(hedef_mesafe),
            'yon_hatasi':    float(yon_hatasi),
            'temas_yakin':   temas_yakin,
            'diger_dubalar': diger,
            'ts3_sayac':     self.ts3_sayac,
            'csrt_kilitli':  self._csrt.kilitli,
            'timestamp':     time.time(),
        }
        msg_str = String(); msg_str.data = json.dumps(msg_json)
        self.pub_tespit.publish(msg_str)

        self.pub_yon_hatasi.publish(Float32(data=float(yon_hatasi)))
        self.pub_mesafe.publish(Float32(data=float(hedef_mesafe)))
        self.pub_angajman_hazir.publish(Bool(data=angajman_hazir))
        self.pub_temas_yakin.publish(Bool(data=temas_yakin))
        # Mesafe/tolerans şartı olmadan salt "doğru renk şu an görülüyor mu"
        renk_gorundu = bool(hedef_bulundu and self.iha_kilitli)
        self.pub_renk_gorundu.publish(Bool(data=renk_gorundu))

        # ── Debug görüntü çiz ─────────────────────────────────────────────
        annotated = self._debug_goruntu_ciz(
            frame, diger_objeler, hedef_duba, csrt_bbox, yon_hatasi, w, h)

        try:
            img_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
            img_msg.header = msg.header
            self.pub_goruntu.publish(img_msg)
            self.pub_debug.publish(img_msg)
        except CvBridgeError:
            pass

        # Video kayıt
        if self.video_writer is None:
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            self.video_writer = cv2.VideoWriter(self.video_path, fourcc, 10.0, (640, 480))
            
        try:
            if self.video_writer and self.video_writer.isOpened():
                self.video_writer.write(cv2.resize(annotated, (640, 480)))
        except Exception as e:
            self.get_logger().debug(f'Video kayıt hatası: {str(e)}')

        if self.display:
            cv2.imshow('Hedef Angajman', annotated)
            cv2.waitKey(1)

    # ════════════════════════════════════════════════════════════════════════
    # DEBUG GÖRÜNTÜ
    # ════════════════════════════════════════════════════════════════════════

    def _debug_goruntu_ciz(
        self,
        frame: np.ndarray,
        diger_objeler: list,
        hedef_duba: dict | None,
        csrt_bbox: tuple | None,
        yon_hatasi: float,
        w: int,
        h: int,
    ) -> np.ndarray:
        annotated = frame.copy()

        # Hedef renkte olmayan diğer cisimler — kendi ölçülen (ham) rengiyle çizilir
        for d in diger_objeler:
            x, y, bw, bh = d['bbox']
            r, g, b = d['rgb']
            color = (b, g, r)   # RGB → BGR
            cv2.rectangle(annotated, (x, y), (x+bw, y+bh), color, 2)
            cv2.circle(annotated, (d['cx'], d['cy']), 5, color, -1)
            cv2.putText(annotated, f"RGB{d['rgb']} {d['mesafe']:.1f}m",
                        (x, y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        # Hedef duba — sabit vurgu rengiyle (kalın çerçeve) çizilir
        if hedef_duba is not None:
            x, y, bw, bh = hedef_duba['bbox']
            cv2.rectangle(annotated, (x, y), (x+bw, y+bh), (0, 255, 255), 4)
            cv2.circle(annotated, (hedef_duba['cx'], hedef_duba['cy']), 5, (0, 255, 255), -1)
            cv2.putText(annotated, f"HEDEF {hedef_duba['mesafe']:.1f}m",
                        (x, y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

        # CSRT tracker bbox (mavi noktalı çerçeve)
        if csrt_bbox is not None and hedef_duba is None:
            x, y, bw, bh = csrt_bbox
            cv2.rectangle(annotated, (x, y), (x+bw, y+bh), (255, 128, 0), 2)
            cv2.putText(annotated, 'CSRT', (x, y-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 128, 0), 1)

        # Merkez çizgisi
        cv2.line(annotated, (w//2, 0), (w//2, h), (255, 255, 255), 1)

        # Bilgi metni
        kilit_yazi  = f'HEDEF RGB: {self.hedef_rgb}' if self.hedef_rgb else 'HEDEF: BEKLENIYOR'
        kalinlik    = 3 if self.iha_kilitli else 1
        cv2.putText(annotated, kilit_yazi,
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), kalinlik)
        cv2.putText(annotated, f'TS3 Sayac: {self.ts3_sayac}',
                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.putText(annotated, f'Yon Hatasi: {yon_hatasi:.2f}',
                    (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        cv2.putText(annotated, f'CSRT: {"KILITLI" if self._csrt.kilitli else "SERBEST"}',
                    (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 0), 2)

        # DÜZELTME (Şartname §4.2 Dosya 1): her kare zaman etiketine sahip olmalı
        cv2.putText(annotated, f'TS:{time.time():.2f}',
                    (10, h - 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        # Yön çubuğu
        bar_cx = w // 2
        bar_x  = int(bar_cx + yon_hatasi * (w / 2))
        cv2.rectangle(annotated, (10, h-30), (w-10, h-10), (100, 100, 100), -1)
        cv2.circle(annotated, (bar_cx, h-20), 5, (255, 255, 255), -1)
        cv2.circle(annotated, (bar_x,  h-20), 8, (0, 0, 255), -1)

        return annotated

    # ════════════════════════════════════════════════════════════════════════
    # KAPATMA
    # ════════════════════════════════════════════════════════════════════════

    def destroy_node(self):
        if self.video_writer is not None:
            self.video_writer.release()
        cv2.destroyAllWindows()
        super().destroy_node()


# ─── Entry point ────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = HedefAngajman()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Hedef angajman durduruluyor...')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
