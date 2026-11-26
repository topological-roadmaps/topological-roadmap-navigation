import os
from glob import glob
from setuptools import setup

package_name = 'dbl_gng_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fajar Hidayatullah',
    maintainer_email='fhidayat@student.telkomuniversity.ac.id',
    description='Global planner DBL-GNG + A* untuk Nav2 (roadmap adaptif terhadap costmap dan manusia)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gng_planner_node = dbl_gng_planner.gng_planner_node:main',
            'bangun_roadmap = dbl_gng_planner.bangun_roadmap:main',
        ],
    },
)
