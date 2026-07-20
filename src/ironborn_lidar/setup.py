from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ironborn_lidar'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='IronBorn_DGM',
    maintainer_email='info@ironborn.com',
    description='TEKNOFEST 2026 IDA Lidar Package',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_okuyucu = ironborn_lidar.lidar_okuyucu:main'
        ],
    },
)
