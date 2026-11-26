import os
from glob import glob
from setuptools import setup

package_name = 'gng_graph_exp'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fajar Hidayatullah',
    maintainer_email='fhidayat@student.telkomuniversity.ac.id',
    description='Eksperimen global planner Graf GNG + A* untuk Nav2 (ROS 2 Humble) di simulasi rumah',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gng_planner_node = gng_graph_exp.gng_planner_node:main',
            'offline_demo = gng_graph_exp.offline_demo:main',
            'run_experiment = gng_graph_exp.run_experiment:main',
            'ringkas = gng_graph_exp.ringkas:main',
            'orang_node = gng_graph_exp.orang_node:main',
        ],
    },
)
