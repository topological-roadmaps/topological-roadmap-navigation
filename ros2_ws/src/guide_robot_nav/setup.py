import os
from glob import glob
from setuptools import setup

package_name = 'guide_robot_nav'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name, package_name + '.ui'],
    package_data={
        package_name + '.ui': ['assets/*'],
    },
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'models', 'pejalan_kaki'), glob('models/pejalan_kaki/*')),
        (os.path.join('share', package_name, 'models', 'apriltag_demo'), glob('models/apriltag_demo/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fajar Hidayatullah',
    maintainer_email='fhidayat@student.telkomuniversity.ac.id',
    description='Robot pemandu cerdas: navigasi ke lokasi bernama (antar tamu)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'human_detector = guide_robot_nav.human_detector:main',
            'proxemics_marker = guide_robot_nav.proxemics_marker:main',
            'arduino_bridge = guide_robot_nav.arduino_bridge:main',
            'scan_body_filter = guide_robot_nav.scan_body_filter:main',
        ],
    },
)
