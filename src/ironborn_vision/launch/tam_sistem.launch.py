"""
tam_sistem.launch.py — ROS2 Humble Full System Launch
Gazebo (ros_gz_sim) + Bridge + SLAM + İronborn Node'ları

KTR §5.4 SLAM Entegrasyonu:
  t=0s  : Gazebo başlar
  t=3s  : ROS-Gazebo Bridge (sensör/actuator)
  t=6s  : slam_konum_yayinci → TF ağacı kurulumu (odom→base_link, statik lidar_link)
  t=7s  : slam_toolbox (online_async) → map oluşturma başlar
  t=9s  : İronborn mission node'ları → gorev_yoneticisi /ironborn/slam/konum'u okur

Kullanım:
  ros2 launch ironborn_vision tam_sistem.launch.py
  ros2 launch ironborn_vision tam_sistem.launch.py parkur:=2
  ros2 launch ironborn_vision tam_sistem.launch.py slam:=false  (SLAM devre dışı)
  ros2 launch ironborn_vision tam_sistem.launch.py mode:=real display:=true
"""
import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    ExecuteProcess,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


# DÜZELTME (rviz2 exit code 127 — "symbol lookup error"): Bu geliştirme
# ortamı VSCode Snap içindeki bir terminalden çalıştırılıyor; Snap, kendi
# GTK/GDK/locale/Snap değişkenlerini (SNAP_*, GTK_*, GDK_*, GIO_*, LOCPATH,
# XDG_DATA_DIRS vb.) ortam değişkenlerine sızdırıyor. rviz2 (Qt tabanlı)
# bu değişkenlerden biri yüzünden yanlış bir libpthread.so.0 (Snap'in
# core20 çalışma zamanından) yükleyip "undefined symbol: __libc_pthread_init"
# hatasıyla anında çöküyor — ROS/Gazebo koduyla hiçbir ilgisi yok, yalnızca
# bu geliştirme ortamının Snap kirliliği. rviz2 için bu değişkenler ayıklanmış
# temiz bir ortam kullanılır; diğer node'lar etkilenmez (hepsi zaten
# çalışıyordu — yalnızca rviz2/Qt bu değişkenlere duyarlı).
_RVIZ_JUNK_PREFIXES = ('SNAP', 'GTK_', 'GDK_', 'GIO_', 'MXC_', 'VSCODE', 'GSETTINGS_')
_RVIZ_JUNK_EXACT = ('LOCPATH', 'XDG_DATA_DIRS', 'XDG_CONFIG_DIRS', 'XDG_DATA_HOME')
_RVIZ_CLEAN_ENV = {
    k: v for k, v in os.environ.items()
    if not k.startswith(_RVIZ_JUNK_PREFIXES) and k not in _RVIZ_JUNK_EXACT
}


def generate_launch_description():

    # ─── Launch Argümanları ─────────────────────────────────────────────────

    default_world = os.path.join(
        os.path.expanduser('~'), 'ida_sim', 'worlds', 'parkur.sdf'
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Gazebo world SDF dosyasının tam yolu',
    )

    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='sim',
        description='Çalışma modu: sim | real',
    )

    display_arg = DeclareLaunchArgument(
        'display',
        default_value='false',
        description='Görüntü pencereleri: true | false',
    )

    parkur_arg = DeclareLaunchArgument(
        'parkur',
        default_value='1',
        description='Aktif parkur numarası: 1 | 2 | 3',
    )

    slam_arg = DeclareLaunchArgument(
        'slam',
        default_value='true',
        description='KTR §5.4 SLAM aktif: true | false',
    )

    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='RViz2 başlatılsın mı?: true | false',
    )

    mode    = LaunchConfiguration('mode')
    display = LaunchConfiguration('display')
    parkur  = LaunchConfiguration('parkur')
    slam    = LaunchConfiguration('slam')
    rviz    = LaunchConfiguration('rviz')

    # ─── Gazebo Simülasyon — t=0s ────────────────────────────────────────────

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch', 'gz_sim.launch.py',
            )
        ),
        launch_arguments={
            'gz_args': [LaunchConfiguration('world'), ' -r -v 4'],
        }.items(),
    )

    rviz_config = os.path.join(
        get_package_share_directory('ironborn_vision'),
        'config', 'slam_izle.rviz'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='slam_izleyici',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
        env=_RVIZ_CLEAN_ENV,  # DÜZELTME: Snap ortam kirliliğinden ayıklanmış env
    )

    # ─── ROS↔Gazebo Bridge — t=+3s ──────────────────────────────────────────

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        arguments=[
            # Thruster komutları: ROS → GZ  (Float64, Newton)
            '/ironborn/port_thrust@std_msgs/msg/Float64]gz.msgs.Double',
            '/ironborn/stbd_thrust@std_msgs/msg/Float64]gz.msgs.Double',
            # Odometri: GZ → ROS
            '/model/ironborn/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            # DÜZELTME (TF kritik): Gazebo odom→base_link TF'ini ROS2'ye köprüle
            # Bu olmadan slam_toolbox ve EKF TF zincirini bulamaz
            '/model/ironborn/odometry/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            # Sensörler: GZ → ROS
            '/ironborn/navsat@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
            '/ironborn/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/ironborn/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # Saat
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        parameters=[{'use_sim_time': True}],
    )

    # Kameralar için ros_gz_image (parameter_bridge yerine — daha verimli)
    image_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        name='ros_gz_image_bridge',
        output='screen',
        arguments=[
            '/ironborn/camera/image_raw',
            '/ironborn/camera2/image_raw',
        ],
        parameters=[{'use_sim_time': True}],
    )

    bridge_group = TimerAction(
        period=3.0,
        actions=[bridge, image_bridge],
    )

    # ─── KTR §5.4 SLAM Stack — t=+5s, 6s, 8s ────────────────────────────────
    
    # Adim 1 (t+5s): EKF — sensor fuzione (önce kur, TF'i sağlayan bu)
    ekf_params = os.path.join(
        get_package_share_directory('ironborn_vision'),
        'config', 'ekf.yaml'
    )
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params, {'use_sim_time': True}],
    )
    ekf_group = TimerAction(
        period=5.0,
        actions=[ekf_node],
    )

    # Adım 2 (t+6s): slam_konum_yayinci — statik TF'ler + odom köprü
    slam_konum_node = Node(
        package='ironborn_vision',
        executable='slam_konum_yayinci',
        name='slam_konum_yayinci',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'odom_frame':   'odom',
            'base_frame':   'base_link',
            'map_frame':    'map',
            'lidar_frame':  'ironborn/base_link/lidar_sensor',
            'lidar_x':       0.35,   # model.sdf: <pose>0.35 0 0.22 0 0 0</pose>
            'lidar_y':       0.0,
            'lidar_z':       0.22,
            'tf_yayin_hz':  30.0,
        }],
    )

    slam_group = TimerAction(
        period=6.0,
        actions=[slam_konum_node],   # her zaman çalışır — gorev_yoneticisi odom köprüsüne ihtiyaç duyar
    )

    # Adım 3: slam_toolbox online_async — harita oluşturma ve drift düzeltme
    slam_toolbox_params = os.path.join(
        get_package_share_directory('ironborn_vision'),
        'config', 'slam_toolbox_params.yaml'
    )

    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_toolbox_params,
            {'use_sim_time': True},
        ],
        condition=IfCondition(slam),
    )

    slam_toolbox_group = TimerAction(
        period=8.0,   # EKF(t=5s) + slam_konum(t=6s) TF ağacını kurduktan 2s sonra
        actions=[slam_toolbox_node],
    )

    # ─── İronborn Node'ları — t=+9s ─────────────────────────────────────────
    # SLAM haritası oluşmaya başladıktan 3s sonra görev node'ları başlar

    lidar_node = Node(
        package='ironborn_lidar',
        executable='lidar_okuyucu',
        name='lidar_okuyucu',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'scan_topic': '/ironborn/lidar/scan',
            'parkur_modu': parkur,
        }],
    )

    duba_node = Node(
        package='ironborn_vision',
        executable='duba_tespiti',
        name='duba_tespiti',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'mode': mode,
            'display': PythonExpression(["'", display, "' == 'true'"]),
        }],
    )

    # DÜZELTME (mimari ayrım): Renk tespiti/CSRT-MIL takip artık İHA'nın
    # kendi companion computer'ında (masaüstü/gerçek İHA donanımı) çalışıyor
    # — İDA'ya ham görüntü aktarımı şartname gereği yasak. Bu node yalnızca
    # İHA'dan UDP ile gelen küçük JSON sonucunu (renk+kilit) dinleyip doğru
    # ROS2 topic'lerine çevirir (bkz. iha_udp_koprusu.py).
    iha_node = Node(
        package='ironborn_vision',
        executable='iha_udp_koprusu',
        name='iha_udp_koprusu',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'udp_ip': '0.0.0.0',
            'udp_port': 5005,
        }],
    )

    hedef_node = Node(
        package='ironborn_vision',
        executable='hedef_angajman',
        name='hedef_angajman',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'mode': mode,
            'display': PythonExpression(["'", display, "' == 'true'"]),
        }],
    )

    gorev_node = Node(
        package='ironborn_vision',
        executable='gorev_yoneticisi',
        name='gorev_yoneticisi',
        output='screen',
        parameters=[{
            'use_sim_time':    True,
            'p1_bitis_x':      43.0,   # GN4=44m; bitiş eşiği GN'den önce olmalı
            'p2_bitis_x':      87.0,
            'p3_giris_x':      95.0,
            'min_gecis_p1':     4,
            'auto_baslat':     True,
            'baslat_gecikme':   2.0,
        }],
    )

    pid_node = Node(
        package='ironborn_vision',
        executable='pid_kontrolcu',
        name='pid_kontrolcu',
        output='screen',
        parameters=[{
            'use_sim_time':  True,
            'kp_heading':    0.6,   # 0.8 → 0.6 (daha az agresif düzeltme)
            'ki_heading':    0.002, # 0.003 → 0.002 (integral birikimini azalt)
            'kd_heading':    0.6,   # 0.4 → 0.6 (daha fazla sönümleme)
            'kp_hiz':        1.2,
            'max_hiz':       1.5,
            'max_angular':   0.6,   # 0.7 → 0.6 (dönüş limitini azalt)
            'lookahead_m':   6.0,
            'lp_alpha':      0.35,  # 0.20 → 0.35 (daha hızlı tepki, integral patlama önlemi)
            'deadband_deg':  3.0,   # 5.0 → 3.0 (daha hassas heading)
        }],
    )

    waypoint_node = Node(
        package='ironborn_vision',
        executable='waypoint_navigasyon',
        name='waypoint_navigasyon',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'yakinlik_esigi': 1.5,
        }],
    )

    guvenlik_node = Node(
        package='ironborn_vision',
        executable='guvenli_durdurma',
        name='guvenli_durdurma',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            # DÜZELTME: Simülasyonda node'lar 9s gecikmeli başlıyor.
            # 3s timeout çok kısa — node başlar başlamaz DURDURULDU'ya düşüyor.
            # 30s ile ilk cmd_vel gelene kadar yeterli süre tanınır.
            'iletisim_timeout': 30.0,
        }],
    )

    telemetri_node = Node(
        package='ironborn_vision',
        executable='telemetri_kaydedici',
        name='telemetri_kaydedici',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'kayit_hz': 1.0,
        }],
    )

    saglik_node = Node(
        package='ironborn_vision',
        executable='sistem_saglik_kontrolu',
        name='sistem_saglik_kontrolu',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # cmd_vel → port_thrust / stbd_thrust dönüştürücü
    # (Gazebo'nun Thruster plugin'i Float64 Newton bekler, Twist değil)
    surucu_node = Node(
        package='ironborn_vision',
        executable='diferansiyel_surucu',
        name='diferansiyel_surucu',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'linear_gain':  12.0,
            'angular_gain':  4.0,   # 8.0 → 4.0 (itme farkı yarıya indi)
            'max_thrust':   35.0,
        }],
    )


    # NOT: ekf_node artık t=5s'de (ekf_group) başlıyor. Buraya eklemeyin.

    # KTR §4.5: Rosbag / Kara Kutu Kaydı
    # NOT: Kamera topic'leri (-x) hariç tutuldu — aksi halde dakikada 5–10 GB disk dolar.
    # Yalnızca görev-kritik topic'ler kaydedilir.
    # DÜZELTME (kara kutu hiç doğru yere kaydedilmiyordu): ExecuteProcess bir
    # shell üzerinden çalışmaz, bu yüzden '~' hiçbir zaman genişletilmiyordu —
    # ros2 bag record onu OLDUĞU GİBİ, harfi harfine bir "~" klasör adı olarak
    # kullanıyordu. Sonuç: her çalıştırmada launch'ın çalıştırıldığı dizine
    # göre "~/ironborn_ws/data/..." adında sahte bir iç içe klasör oluşuyordu
    # (örn. ~/ironborn_ws/~/ironborn_ws/data/kara_kutu_...) — gerçek
    # ~/ironborn_ws/data/ hiç kullanılmadı. os.path.expanduser ile gerçek
    # home dizini launch-description üretim anında (≈başlangıç anı) çözülür.
    _kara_kutu_dizin = os.path.join(
        os.path.expanduser('~'), 'ironborn_ws', 'data',
        'kara_kutu_' + __import__('datetime').datetime.now().strftime('%Y%m%d_%H%M%S'),
    )
    rosbag_node = ExecuteProcess(
        cmd=['ros2', 'bag', 'record',
             '--output', _kara_kutu_dizin,
             '--max-bag-size', '524288000',   # 500 MB limit — disk taşmasını önle
             # NOT: --exclude, açık topic listesiyle birlikte kullanılamıyor (ros2bag hatası).
             # Kamera görüntüleri zaten aşağıdaki listede YOK — ayrıca recordings/ klasöründe saklanıyor.
             # Görev-kritik topic'ler
             '/ironborn/gorev/durum',
             '/ironborn/gorev/hedef_nokta',
             '/ironborn/gorev/mod',
             '/ironborn/gorev/gudum_modu',
             '/ironborn/slam/konum',
             '/ironborn/lidar/durum',
             '/ironborn/navsat',
             '/ironborn/imu',
             '/cmd_vel',
             '/ironborn/pid/durum',
             '/ironborn/iha/hedef_renk',
             '/ironborn/iha/kilitli',
             '/tf',
             '/tf_static',
             ],
        output='screen',
    )

    node_group = TimerAction(
        period=9.0,
        actions=[
            surucu_node,
            lidar_node,
            duba_node,
            iha_node,
            hedef_node,
            gorev_node,
            pid_node,
            waypoint_node,
            guvenlik_node,
            telemetri_node,
            saglik_node,      # sistem sağlık kontrolü — tüm node'lar hazır olduktan sonra
            rosbag_node,      # tüm datayı kaydet
        ],
    )

    # ─── Launch Description ─────────────────────────────────────────────────

    return LaunchDescription([
        # Argümanlar
        world_arg,
        mode_arg,
        display_arg,
        parkur_arg,
        slam_arg,
        rviz_arg,
        # t=0s  : Gazebo ve RViz2
        gz_sim,
        rviz_node,
        # t=3s  : Bridge (sensörler + aktüatörler)
        bridge_group,
        # t=5s  : EKF — sensör füzyonu, TF'yi sağlayan (odom→base_link)
        ekf_group,
        # t=6s  : slam_konum_yayinci (her zaman), slam_toolbox (slam:=true ise)
        slam_group,
        slam_toolbox_group,
        # t=9s  : İronborn görev node'ları
        node_group,
    ])
