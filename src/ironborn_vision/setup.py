from setuptools import setup
import os
from glob import glob

package_name = 'ironborn_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),  glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),  glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config'),  glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bulut',
    maintainer_email='bulut@todo.todo',
    description='IronBorn Vision Package for TEKNOFEST 2026',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'duba_tespiti = ironborn_vision.duba_tespiti:main',
            'iha_udp_koprusu = ironborn_vision.iha_udp_koprusu:main',
            'hedef_angajman = ironborn_vision.hedef_angajman:main',
            'gorev_yoneticisi = ironborn_vision.gorev_yoneticisi:main',
            'pid_kontrolcu = ironborn_vision.pid_kontrolcu:main',
            'waypoint_navigasyon = ironborn_vision.waypoint_navigasyon:main',
            'guvenli_durdurma = ironborn_vision.guvenli_durdurma:main',
            'telemetri_kaydedici = ironborn_vision.telemetri_kaydedici:main',
            'diferansiyel_surucu = ironborn_vision.diferansiyel_surucu:main',
            'slam_konum_yayinci = ironborn_vision.slam_konum_yayinci:main',
            'goruntu_monitor    = ironborn_vision.goruntu_monitor:main',
            'sistem_saglik_kontrolu = ironborn_vision.sistem_saglik_kontrolu:main',
        ],
    },
)
