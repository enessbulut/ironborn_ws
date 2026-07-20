#!/usr/bin/env python3
"""
guvenli_durdurma.py — IronBorn USV Güvenli Durdurma ve Uzak Güç Kesme
Şartname Madde 4.2 zorunluluğu / KTR §3 Güvenlik Mimarisi

Beş bağımsız tetikleyici, her biri ayrı metod:
  1. Lidar KRITIK sinyali (< 0.5m engel — KTR §4.3 DWA güvenlik eşiği)
  2. Görev yöneticisi ACIL_DURDUR durumu (KTR §5.5 durum makinesi)
  3. Harici donanım acil_dur sinyali (Bool=True — Şartname Madde 4.2)
  4. İletişim timeout (iletisim_timeout sn cmd_vel gelmezse)
  5. Aşırı hız (linear.x > max_hiz)

Güç kesme dizisi (Madde 4.2):
  Adım 1 — /cmd_vel anlık sıfır
  Adım 2 — /ironborn/guvenlik/motor_kes = True
  Adım 3 — override_hz hızında sıfır yayınına devam
  Adım 4 — LOG ERROR
"""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger


class GuvenliDurdurma(Node):
    """
    Şartname Madde 4.2 uyumlu uzak güç kesme ve acil durdurma node'u.

    Her tetikleyici bağımsız metodla yönetilir; hepsi ortak
    _guc_kes() metodunu çağırır. Durdurma aktifken override_hz
    hızında sıfır cmd_vel ve motor_kes=True yayınlanır.

    Sıfırlama yalnızca lidar KRITIK değilse ve harici
    acil_dur sinyali False iken kabul edilir.
    """

    _NORMAL     = 'NORMAL'
    _DURDURULDU = 'DURDURULDU'

    def __init__(self):
        super().__init__('guvenli_durdurma')

        # ── Parametreler ──────────────────────────────────────────────────
        self.declare_parameter('iletisim_timeout', 3.0)
        self.declare_parameter('max_hiz',          3.0)
        self.declare_parameter('override_hz',      5.0)

        self._timeout  = self.get_parameter('iletisim_timeout').value
        self._max_hiz  = self.get_parameter('max_hiz').value
        hz             = self.get_parameter('override_hz').value

        # ── Sistem durumu ─────────────────────────────────────────────────
        self._durum:  str  = self._NORMAL
        self._sebep:  str  = ''
        self._aktif:  bool = False

        # ── Sensör snapshot'ları ──────────────────────────────────────────
        self._lidar_durum: str  = 'TEMIZ'
        self._gorev_durum: str  = 'BEKLE'
        self._acil_dur_hw: bool = False    # harici donanım sinyali

        # ── İletişim takibi — wall-clock (time.monotonic) kullan ─────────
        # use_sim_time=True ile sim saati yavaş/dursun diye yanlış timeout önler
        self._son_cmd_vel_t        = time.monotonic()
        self._ilk_cmd_vel_alindi   = False

        # ── Startup koruması ──────────────────────────────────────────────
        # Önceki çalıştırmadan kalan eski ROS2 mesajları (ACIL_DURDUR, KRITIK vb.)
        # yeni node başladıktan hemen sonra alınabilir. 3s süre boyunca
        # gorev_acil_dur ve lidar_kritik tetikleyicileri devre dışı bırakılır.
        # NOT: use_sim_time=True ile self.get_clock().now() sim zamanını okur;
        # node başlangıcında sim saati 0'dan büyük bir değere atlayabilir.
        # Bu nedenle sistem monotonic saati kullanılır (sim zamanından bağımsız).
        self._baslangic_t         = self.get_clock().now()
        self._baslangic_koruma_s  = 4.0   # saniye (sim/ROS time)

        # ── Publisherlar ──────────────────────────────────────────────────
        self._pub_cmd       = self.create_publisher(Twist,  '/cmd_vel',                     10)
        self._pub_motor_kes = self.create_publisher(Bool,   '/ironborn/guvenlik/motor_kes', 10)
        self._pub_durum     = self.create_publisher(String, '/ironborn/guvenlik/durum',     10)
        self._pub_sebep     = self.create_publisher(String, '/ironborn/guvenlik/sebep',     10)

        # ── Subscriberlar ─────────────────────────────────────────────────
        self.create_subscription(String, '/ironborn/lidar/durum',       self._cb_lidar_durum, 10)
        self.create_subscription(String, '/ironborn/gorev/durum',       self._cb_gorev_durum, 10)
        self.create_subscription(Bool,   '/ironborn/guvenlik/acil_dur', self._cb_acil_dur_hw, 10)
        self.create_subscription(Twist,  '/cmd_vel',                    self._cb_cmd_vel,     10)

        # ── Servisler ─────────────────────────────────────────────────────
        self.create_service(Trigger, '/ironborn/guvenlik/acil_dur', self._srv_acil_dur)
        self.create_service(Trigger, '/ironborn/guvenlik/sifirla',  self._srv_sifirla)

        # ── Timer'lar ─────────────────────────────────────────────────────
        self.create_timer(0.1,      self._guvenlik_kontrol)   # 10 Hz — tetikleyici tarama
        self.create_timer(1.0 / hz, self._override_dongu)     # 5 Hz — sıfır cmd_vel basımı

        self.get_logger().info(
            f'GuvenliDurdurma başlatıldı | '
            f'timeout={self._timeout}s max_hiz={self._max_hiz}m/s override={hz}Hz'
        )

    # ════════════════════════════════════════════════════════════════════════
    # GÜVENLIK KONTROL DÖNGÜSÜ (10 Hz)
    # ════════════════════════════════════════════════════════════════════════

    def _guvenlik_kontrol(self):
        """
        10 Hz periyodik kontrol döngüsü.

        Sistem durdurulmuşsa yalnızca durum yayını yapar.
        Aksi hâlde beş tetikleyiciyi sırayla kontrol eder.
        """
        if self._aktif:
            self._yayinla()
            return

        self._lidar_kritik_kontrol()
        self._gorev_acil_dur_kontrol()
        self._hw_acil_dur_kontrol()
        self._iletisim_kontrol()
        # Tetikleyici 5 (_asiri_hiz_kontrol) cmd_vel callback'inden anlık çağrılır

        self._yayinla()

    # ════════════════════════════════════════════════════════════════════════
    # TETİKLEYİCİ METODLARı
    # ════════════════════════════════════════════════════════════════════════

    def _startup_korumasi_aktif(self) -> bool:
        """
        Başlangıç koruma penceresi aktifse True döner.

        Önceki çalıştırmadan kalan stale mesajların (ACIL_DURDUR, KRITIK vb.)
        yeni node'u hemen kapatmasını önler.
        ROS simülasyon saati kullanılır (use_sim_time ile ölçeklenir).
        """
        try:
            diff = (self.get_clock().now() - self._baslangic_t).nanoseconds / 1e9
            return diff < self._baslangic_koruma_s
        except Exception:
            return True

    def _lidar_kritik_kontrol(self):
        """
        Tetikleyici 1 — Lidar KRITIK sinyali (KTR §4.3 DWA güvenlik eşiği).

        lidar_durum = "KRITIK" ise < 0.5m mesafede engel var;
        anında güç kesme tetiklenir.

        Dışlanan durumlar (yakın engel BEKLENEN davranış):
          • BEKLE        : araç henüz hareket etmedi, dok yakını normal
          • PARKUR1      : slalom — kenar dubalar ~0.5m mesafeden geçiliyor
          • PARKUR2      : DWA slalom — sarı zig-zag dubaları ~0.5m mesafeden
                           geçiliyor (Parkur-1 ile aynı gerekçe). DÜZELTME:
                           önceden bu durum dışlanmamıştı; gorev_yoneticisi
                           kendi tetikleyici listesinde PARKUR2'yi zaten
                           DIŞLIYORDU (DWA'nın yönettiği kabul edilir) ama bu
                           node bağımsız çalıştığı için PARKUR2'de normal,
                           beklenen bir dubaya yakın geçişte bile motor_kes=True
                           kalıcı kesme uyguluyordu — pid_kontrolcu.py zaten
                           KRİTİK'te anlık linear_x=0 güvenlik freni uyguluyor
                           (bkz. _dongu), bu kalıcı/elle sıfırlama gerektiren
                           tam güç kesme gereksiz ve görevi kalıcı olarak
                           kilitliyordu (canlı testte doğrulandı: PID gerçek
                           komut üretmeye devam ederken ölçülen hız kalıcı
                           olarak sıfırda kaldı).
          • PARKUR3      : kamikaze angajman — hedefe kasıtlı yaklaşım
          • TAMAMLANDI   : görev bitti, araç dur konumunda

        Tetiklenecek durumlar (yakın engel ANORMAl):
          • BASLANGIC    : açık su — beklenmedik engel → dur
          • P1P2_GECIS   : geçiş koridoru — engel olmamalı
          • P2P3_GECIS   : açık su — beklenmedik engel → dur
          • ACIL_DURDUR  : zaten durmuş, tekrar tetiklemez (üst kısımda aktif kontrolü var)
        """
        if self._startup_korumasi_aktif():
            return
        # Sadece kenar dubalar / hedef angajman beklenen yakın geçiş durumları dışlanır
        if self._gorev_durum in ('BEKLE', 'PARKUR1', 'PARKUR2', 'PARKUR3', 'TAMAMLANDI'):
            return
        if self._lidar_durum == 'KRITIK':
            self._guc_kes('Lidar KRITIK: < 0.5m mesafede beklenmedik engel')

    def _gorev_acil_dur_kontrol(self):
        """
        Tetikleyici 2 — Görev yöneticisi ACIL_DURDUR durumu (KTR §5.5).

        gorev_yoneticisi KTR durum makinesinde ACIL_DURDUR'a geçtiğinde
        güvenlik node'u da güç kesme zincirine girer (çift güvence).
        Startup koruması aktifken stale mesajları yok sayılır.
        """
        if self._startup_korumasi_aktif():
            return
        if self._gorev_durum == 'ACIL_DURDUR':
            self._guc_kes('Görev yöneticisi: ACIL_DURDUR durumu')

    def _hw_acil_dur_kontrol(self):
        """
        Tetikleyici 3 — Harici donanım acil durdurma.

        /ironborn/guvenlik/acil_dur topic'inden Bool=True mesajı
        alındığında tetiklenir. Şartname Madde 4.2 birincil donanım yolu.
        """
        if self._acil_dur_hw:
            self._guc_kes('Harici donanım: uzak güç kesme sinyali aktif')

    def _iletisim_kontrol(self):
        """
        Tetikleyici 4 — İletişim zaman aşımı (wall-clock).

        İlk cmd_vel alındıktan sonra iletisim_timeout (3s) süre
        boyunca yeni mesaj gelmezse kontrol bağlantısı kopmuş kabul edilir.
        Wall-clock kullanılır; sim yavaş/dursun diye yanlış tetiklenmez.
        """
        if not self._ilk_cmd_vel_alindi:
            return
        gecen = time.monotonic() - self._son_cmd_vel_t
        if gecen > self._timeout:
            self._guc_kes(
                f'İletişim zaman aşımı: {gecen:.1f}s boyunca cmd_vel alınamadı'
                f' (sınır: {self._timeout:.0f}s)'
            )

    def _asiri_hiz_kontrol(self, hiz: float):
        """
        Tetikleyici 5 — Beklenmedik aşırı hız.

        Dış kaynaktan gelen cmd_vel.linear.x > max_hiz ise
        kontrol sisteminde beklenmedik sapma kabul edilerek güç kesilir.
        Kendi sıfır override yayınlarımızda çağrılmaz.

        Args:
            hiz: cmd_vel.linear.x değeri (m/s)
        """
        if abs(hiz) > self._max_hiz:
            self._guc_kes(
                f'Aşırı hız: {hiz:.2f} m/s > sınır {self._max_hiz:.1f} m/s'
            )

    # ════════════════════════════════════════════════════════════════════════
    # ORTAK GÜÇ KESME İŞLEMİ (Şartname Madde 4.2)
    # ════════════════════════════════════════════════════════════════════════

    def _guc_kes(self, sebep: str):
        """
        Şartname Madde 4.2 güç kesme dizisini uygular.

        Adım 1: /cmd_vel → anlık sıfır Twist (motor sinyali kesilir)
        Adım 2: /ironborn/guvenlik/motor_kes = True (donanım kesme)
        Adım 3: _override_dongu periyodik sıfır yayınını üstlenir
        Adım 4: LOG ERROR ("ACİL DURDURMA: {sebep}")

        İkinci çağrı yok sayılır; durum zaten DURDURULDU.

        Args:
            sebep: Tetikleyici açıklaması (log ve /guvenlik/sebep için)
        """
        if self._aktif:
            return

        self._aktif = True
        self._durum = self._DURDURULDU
        self._sebep = sebep

        # Adım 4 — Şartname: tüm loglar ERROR seviyesinde
        self.get_logger().error(f'ACİL DURDURMA: {sebep}')

        # Adım 1 — anlık sıfır cmd_vel
        self._pub_cmd.publish(Twist())

        # Adım 2 — motor donanım güç kesme
        msg_mk = Bool()
        msg_mk.data = True
        self._pub_motor_kes.publish(msg_mk)

        self._yayinla()

    # ════════════════════════════════════════════════════════════════════════
    # OVERRIDE DÖNGÜSÜ (5 Hz — Adım 3)
    # ════════════════════════════════════════════════════════════════════════

    def _override_dongu(self):
        """
        Şartname Madde 4.2 Adım 3: Durdurma aktifken 5 Hz hızında
        sıfır cmd_vel ve motor_kes=True periyodik hatırlatması.

        Donanımın kendi reset durumuna karşı sürekli baskı gereklidir;
        tek seferlik sinyal yeterli değildir.
        """
        if not self._aktif:
            return

        self._pub_cmd.publish(Twist())

        msg_mk = Bool()
        msg_mk.data = True
        self._pub_motor_kes.publish(msg_mk)

    # ════════════════════════════════════════════════════════════════════════
    # SERVİS CALLBACK'LERİ
    # ════════════════════════════════════════════════════════════════════════

    def _srv_acil_dur(self, _, res: Trigger.Response) -> Trigger.Response:
        """
        /ironborn/guvenlik/acil_dur (Trigger) — operatör tarafından
        servis çağrısıyla güç kesme tetikler.

        Herhangi bir durumdan çağrılabilir; zaten durdurulmuşsa
        başarılı sayılır.
        """
        self._guc_kes('Operatör servisi: /guvenlik/acil_dur çağrıldı')
        res.success = True
        res.message = f'Acil durdurma aktif — sebep: {self._sebep}'
        return res

    def _srv_sifirla(self, _, res: Trigger.Response) -> Trigger.Response:
        """
        /ironborn/guvenlik/sifirla (Trigger) — sistemi NORMAL'e döndürür.

        Sıfırlama koşulları (ikisi de sağlanmalı):
          - lidar_durum != "KRITIK"
          - harici acil_dur sinyali = False

        Başarılı sıfırlamada:
          - motor_kes = False yayınlanır
          - İletişim saati yenilenir (eski timeout'ın yeniden tetiklememesi için)
          - LOG ERROR ile sıfırlama kayıt altına alınır
        """
        if self._lidar_durum == 'KRITIK':
            res.success = False
            res.message = 'Sıfırlama reddedildi: Lidar hâlâ KRITIK durumda'
            self.get_logger().error(res.message)
            return res

        if self._acil_dur_hw:
            res.success = False
            res.message = 'Sıfırlama reddedildi: Harici acil_dur sinyali hâlâ aktif'
            self.get_logger().error(res.message)
            return res

        # Sıfırlama
        self._aktif = False
        self._durum = self._NORMAL
        self._sebep = ''
        # Eski timeout'ın hemen yeniden tetiklememesi için saati yenile
        self._son_cmd_vel_t = time.monotonic()

        # Motor gücü geri ver
        msg_mk = Bool()
        msg_mk.data = False
        self._pub_motor_kes.publish(msg_mk)

        self._yayinla()

        self.get_logger().error('Güvenlik sistemi SIFIRLANDI — motorlar aktif')
        res.success = True
        res.message = 'Sistem normale döndü — motorlar aktif'
        return res

    # ════════════════════════════════════════════════════════════════════════
    # TOPIC CALLBACK'LERİ
    # ════════════════════════════════════════════════════════════════════════

    def _cb_lidar_durum(self, msg: String):
        """
        Lidar durum sinyali.

        "KRITIK": < 0.5m mesafede engel — anlık tetikleyici ve
        sıfırlama engeli olarak kullanılır.
        """
        self._lidar_durum = msg.data

    def _cb_gorev_durum(self, msg: String):
        """Görev yöneticisi durum sinyali — ACIL_DURDUR kontrolü için."""
        self._gorev_durum = msg.data

    def _cb_acil_dur_hw(self, msg: Bool):
        """
        Harici donanım acil durdurma sinyali (Bool).

        True geldiğinde anlık tetikleyici çağrılır;
        kontrol döngüsü beklenmez (anlık tepki).
        """
        onceki = self._acil_dur_hw
        self._acil_dur_hw = msg.data

        if msg.data and not onceki:
            self.get_logger().error('Harici acil_dur sinyali alındı (Bool=True)')
            if not self._aktif:
                self._hw_acil_dur_kontrol()

    def _cb_cmd_vel(self, msg: Twist):
        """
        cmd_vel izleme callback.

        İki işlev:
          a) Kendi sıfır override yayınlarımız dışındaki mesajları
             iletişim saati olarak kaydeder.
          b) Dışarıdan gelen aşırı hız komutunu (Tetikleyici 5) anlık kontrol eder.

        Kendi sıfır yayınımızı tespit: sistem aktifken gelen tüm sıfır
        Twist mesajları bizden kabul edilir ve iletişim saatini güncellemez.
        """
        kendi_sifir = (
            self._aktif
            and msg.linear.x  == 0.0
            and msg.linear.y  == 0.0
            and msg.linear.z  == 0.0
            and msg.angular.x == 0.0
            and msg.angular.y == 0.0
            and msg.angular.z == 0.0
        )

        if not kendi_sifir:
            self._son_cmd_vel_t      = time.monotonic()
            self._ilk_cmd_vel_alindi = True

        # Tetikleyici 5: kendi yayınımız değilse aşırı hız kontrolü
        if not self._aktif and not kendi_sifir:
            self._asiri_hiz_kontrol(msg.linear.x)

    # ════════════════════════════════════════════════════════════════════════
    # YAYINLAR
    # ════════════════════════════════════════════════════════════════════════

    def _yayinla(self):
        """Güvenlik durumu ve sebep mesajlarını yayınlar."""
        msg_d = String()
        msg_d.data = self._durum
        self._pub_durum.publish(msg_d)

        msg_s = String()
        msg_s.data = self._sebep
        self._pub_sebep.publish(msg_s)


# ─── Entry point ────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = GuvenliDurdurma()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
