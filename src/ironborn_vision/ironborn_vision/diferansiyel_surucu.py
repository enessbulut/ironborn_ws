#!/usr/bin/env python3
"""
diferansiyel_surucu.py — cmd_vel → Thruster angular-velocity dönüştürücü
IronBorn katamaran USV (port + starboard thruster)

SDF model:
  <topic>port_thrust</topic>   max=350 rad/s  (sol thruster)
  <topic>stbd_thrust</topic>   max=350 rad/s  (sağ thruster)
  araç kütlesi: 20 kg, iz genişliği: 0.62 m

Gazebo Thruster plugin (velocity_control=false) angular velocity (rad/s) bekler.
İç hesap:
  F_port  = kL × linear_x + kA × angular_z   (N — istenilen kuvvet)
  F_stbd  = kL × linear_x - kA × angular_z   (N)
  ω = sign(F) × √(|F| / (c_T × ρ × D⁴))     (rad/s — Gazebo'ya gönderilen)
"""
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Bool
from geometry_msgs.msg import Twist

# Thruster model constants (model.sdf ile eşleşmeli)
_THRUST_COEFF  = 0.004    # c_T
_FLUID_DENSITY = 1025.0   # ρ [kg/m³]
_PROP_DIAMETER = 0.10     # D [m]
_THRUST_SCALE  = _THRUST_COEFF * _FLUID_DENSITY * (_PROP_DIAMETER ** 4)  # ≈ 4.1e-4


class DiferAnsiyelSurucu(Node):
    """
    /cmd_vel mesajını Gazebo thruster komutlarına çevirir.

    Port (sol) ve starboard (sağ) thruster'a bağımsız Newton kuvveti gönderir.
    motor_kes=True sinyali geldiğinde her iki thruster anlık sıfırlanır.
    Kuvvetler SDF max_thrust_cmd (35 N) ile sınırlandırılır.
    """

    def __init__(self):
        super().__init__('diferansiyel_surucu')

        # ── Parametreler ──────────────────────────────────────────────────
        # linear_gain: 20 kg araç, hedef 1.5 m/s → her thrustera ~14N
        self.declare_parameter('linear_gain',  12.0)   # N / (m/s)
        # angular_gain: ±1.5 rad/s komut → ±6N fark → yeterli dönüş momenti
        # DÜZELTME: 8.0→4.0 (launch zaten 4.0 yolluyordu, default'u hizala)
        self.declare_parameter('angular_gain',  4.0)   # N / (rad/s)
        self.declare_parameter('max_thrust',   35.0)   # N (SDF limiti)

        self._kL    = self.get_parameter('linear_gain').value
        self._kA    = self.get_parameter('angular_gain').value
        self._limit = self.get_parameter('max_thrust').value

        # ── Durum ─────────────────────────────────────────────────────────
        self._motor_kes: bool = False
        self._son_log_t: float = 0.0   # teşhis log için

        # ── Publisherlar ──────────────────────────────────────────────────
        self._pub_port = self.create_publisher(Float64, '/ironborn/port_thrust', 10)
        self._pub_stbd = self.create_publisher(Float64, '/ironborn/stbd_thrust', 10)

        # ── Subscriberlar ─────────────────────────────────────────────────
        self.create_subscription(Twist, '/cmd_vel',
                                 self._cb_cmd_vel,   10)
        self.create_subscription(Bool,  '/ironborn/guvenlik/motor_kes',
                                 self._cb_motor_kes, 10)

        self.get_logger().info(
            f'DiferAnsiyelSurucu başlatıldı | '
            f'kL={self._kL} N/(m/s)  kA={self._kA} N/(rad/s)  limit=±{self._limit} N  '
            f'(Thruster scale={_THRUST_SCALE:.2e} → max ω≈{self._force_to_omega(self._limit):.0f} rad/s)'
        )

    # ════════════════════════════════════════════════════════════════════════
    # CALLBACK'LER
    # ════════════════════════════════════════════════════════════════════════

    def _cb_cmd_vel(self, msg: Twist):
        """
        cmd_vel → diferansiyel thruster angular velocity.

        Formül:
          F_port = kL × linear_x + kA × angular_z   (N)
          F_stbd = kL × linear_x - kA × angular_z   (N)
          ω = sign(F) × √(|F| / _THRUST_SCALE)      (rad/s — Gazebo'ya gönderilen)
        """
        if self._motor_kes:
            self._yayinla(0.0, 0.0)
            return

        # Diferansiyel sürüş yön kuralı (ROS2 REP-103 uyumlu)
        # angular.z > 0 → sola dön (CCW)
        # Sola dön: starboard (sağ) thruster HIZLANIR, port (sol) YAVAŞLAR
        # port_n  = kL*lx - kA*az  (az>0 → port azalır → sola dönüş ✓)
        # stbd_n  = kL*lx + kA*az  (az>0 → stbd artar → sola dönüş ✓)
        port_n = self._kL * msg.linear.x - self._kA * msg.angular.z
        stbd_n = self._kL * msg.linear.x + self._kA * msg.angular.z

        port_n = max(min(port_n, self._limit), -self._limit)
        stbd_n = max(min(stbd_n, self._limit), -self._limit)

        port_w = self._force_to_omega(port_n)
        stbd_w = self._force_to_omega(stbd_n)

        # Teşhis logu — her 3 saniyede bir
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self._son_log_t >= 3.0:
            self._son_log_t = now
            self.get_logger().info(
                f'[SÜRÜCÜ] lx={msg.linear.x:.2f} az={msg.angular.z:.3f} | '
                f'port_n={port_n:.1f}N stbd_n={stbd_n:.1f}N | '
                f'port_ω={port_w:.0f} stbd_ω={stbd_w:.0f} rad/s'
            )

        self._yayinla(port_w, stbd_w)

    def _cb_motor_kes(self, msg: Bool):
        """
        Güvenlik sistemi motor kesme sinyali.

        True → her iki thruster anlık sıfır; False → normal çalışma.
        """
        if msg.data and not self._motor_kes:
            self.get_logger().warn('motor_kes=True — thrusterlar sıfırlandı')
            self._yayinla(0.0, 0.0)
        self._motor_kes = msg.data

    # ════════════════════════════════════════════════════════════════════════
    # YARDIMCI
    # ════════════════════════════════════════════════════════════════════════

    @staticmethod
    def _force_to_omega(force_n: float) -> float:
        """İstenen kuvveti (N) → pervanelin açısal hızına (rad/s) çevirir."""
        if abs(force_n) < 1e-3:
            return 0.0
        return math.copysign(math.sqrt(abs(force_n) / _THRUST_SCALE), force_n)

    def _yayinla(self, port: float, stbd: float):
        """İki thruster angular velocity komutunu (rad/s) yayınlar."""
        msg_p = Float64(); msg_p.data = float(port)
        msg_s = Float64(); msg_s.data = float(stbd)
        self._pub_port.publish(msg_p)
        self._pub_stbd.publish(msg_s)


# ─── Entry point ────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = DiferAnsiyelSurucu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
