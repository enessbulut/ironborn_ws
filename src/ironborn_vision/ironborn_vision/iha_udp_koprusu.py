

#!/usr/bin/env python3
"""
iha_udp_koprusu.py — İHA UDP Köprüsü (İDA tarafı)
TEKNOFEST 2026 İDA Yarışması — Şartname Madde 5.5.2.5 / Madde 4.1

Mimari (KTR §4.4): Görüntü işleme (renk tespiti, plaka tanıma, CSRT/MIL
takip) İHA'nın KENDİ companion computer'ında çalışır — İDA'ya ham görüntü
aktarımı şartname gereği yasaktır. İHA, Parkur-3 için İDA'ya YALNIZCA bir
RGB renk kodu gönderir — başka hiçbir bilgi paylaşılmaz (konum, mesafe,
piksel koordinatı vb. YOK). İDA bu RGB kodunu alır ve o renkteki dubayı
KENDİ kamerasıyla bulup temas etmekle yükümlüdür (konumunu önceden bilmez
— bkz. gorev_yoneticisi.py _parkur3() ve hedef_angajman.py).

Bu node İDA tarafında UDP JSON paketini dinler; paket yalnızca bir RGB
üçlüsü (payload["rgb"] = [r,g,b]) taşır. RGB DEĞERİ SABİT 3 SINIFLA
(red/green/black) SINIRLANDIRILMAZ — hedef duba yarışmada HANGİ renkte
olursa olsun (örn. mavi), İHA o rengin ham RGB'sini gönderir ve İDA bu
RGB'yi OLDUĞU GİBİ hedef_angajman.py'ye iletir; orada bu RGB etrafında
dinamik bir tolerans/quantize aralığı kurulup kamerada taranır (bkz.
ida_renk_tespiti.py ColorDetector). İHA'nın kendi ürettiği hazır bir
etiket (varsa "detected_color") GÜVENİLMEZ/KULLANILMAZ — sözleşme
yalnızca ham RGB'dir.

Çıktı topic'leri (gorev_yoneticisi.py + hedef_angajman.py bunlara abone):
  /ironborn/iha/hedef_renk  (String) ← "r,g,b" biçiminde ham RGB (0-255)
  /ironborn/iha/kilitli     (Bool)   ← payload["locked"]
  /ironborn/iha/guven       (Float32) ← payload["confidence"]  (bilgi amaçlı)

DÜZELTME (topic isim uyuşmazlığı): Eski düzende iha_renk_tespiti.py bu
ROS2 topic'lerini DOĞRUDAN kendi yayınlıyordu ama yanlış isimle
(/ironborn/iha/tespit_renk) — gorev_yoneticisi.py ise /ironborn/iha/hedef_renk
dinliyordu. Bu köprü doğru isimlerle yayınlar; ayrıca artık İHA/İDA fiziksel
olarak ayrı bilgisayarlar olsa bile (aynı ROS2 domain'i paylaşmasalar dahi)
çalışır — yalnızca UDP bağlantısı yeterlidir.

DÜZELTME (sabit 3 renge kilitlenme — sadece sim'deki 3 hedef için çalışıyordu):
Önceki sürüm gelen RGB'yi öklid mesafesiyle sabit 3 referans renkten
(red/green/black) en yakınına SINIFLANDIRIYORDU. Bu, yarışma dünyasında
tanımlı olmayan bir hedef renk (örn. mavi bir duba) geldiğinde İDA'nın
onu asla tanıyamaması anlamına geliyordu — sadece bu 3 sim rengiyle
sınırlıydı. Artık ham RGB olduğu gibi iletiliyor; hedef_angajman.py hangi
renk gelirse gelsin o renge özgü bir dedektör kuruyor.
"""
import json
import socket
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, Float32


def _rgb_gecerli_mi(rgb) -> bool:
    """payload["rgb"]'nin 0-255 aralığında 3 tam sayı olup olmadığını doğrular."""
    try:
        if len(rgb) != 3:
            return False
        r, g, b = int(rgb[0]), int(rgb[1]), int(rgb[2])
    except (TypeError, ValueError, IndexError):
        return False
    return all(0 <= x <= 255 for x in (r, g, b))


class IhaUdpKoprusu(Node):
    """UDP JSON (yalnızca RGB) → ROS2 topic köprüsü."""

    def __init__(self):
        super().__init__('iha_udp_koprusu')

        self.declare_parameter('udp_ip', '0.0.0.0')
        self.declare_parameter('udp_port', 5005)

        ip   = self.get_parameter('udp_ip').value
        port = int(self.get_parameter('udp_port').value)

        self._pub_renk    = self.create_publisher(String,  '/ironborn/iha/hedef_renk', 10)
        self._pub_kilitli = self.create_publisher(Bool,    '/ironborn/iha/kilitli',    10)
        self._pub_guven   = self.create_publisher(Float32, '/ironborn/iha/guven',      10)

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((ip, port))
        self._sock.settimeout(0.5)   # rclpy.ok() döngüsünü periyodik kontrol için

        self._durdur = threading.Event()
        self._thread = threading.Thread(target=self._dinleme_dongusu, daemon=True)
        self._thread.start()

        self.get_logger().info(f'IhaUdpKoprusu başlatıldı | dinleniyor {ip}:{port}')

    def _dinleme_dongusu(self):
        """Ayrı thread'de bloklayan UDP dinleme — rclpy executor'ı kilitlemez."""
        while not self._durdur.is_set():
            try:
                data, _addr = self._sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break

            try:
                payload = json.loads(data.decode('utf-8'))
            except (json.JSONDecodeError, UnicodeDecodeError) as e:
                self.get_logger().warn(f'Geçersiz UDP paketi göz ardı edildi: {e}')
                continue

            # DÜZELTME: sözleşme yalnızca RGB — İHA'nın kendi ürettiği hazır
            # "detected_color" etiketi (varsa) kasıtlı olarak yok sayılır.
            rgb     = payload.get('rgb')
            kilitli = bool(payload.get('locked', False))
            guven   = float(payload.get('confidence', 0.0))

            if not _rgb_gecerli_mi(rgb):
                self.get_logger().warn(
                    f'Geçersiz/eksik RGB verisi göz ardı edildi: {rgb}'
                )
                continue

            r, g, b = int(rgb[0]), int(rgb[1]), int(rgb[2])
            msg_r = String(); msg_r.data = f'{r},{g},{b}'
            self._pub_renk.publish(msg_r)

            msg_k = Bool(); msg_k.data = kilitli
            self._pub_kilitli.publish(msg_k)

            msg_g = Float32(); msg_g.data = guven
            self._pub_guven.publish(msg_g)

    def destroy_node(self):
        self._durdur.set()
        try:
            self._sock.close()
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = IhaUdpKoprusu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
