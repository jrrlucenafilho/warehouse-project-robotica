from setuptools import setup
from glob import glob
import os

package_name = 'warehouse_task_challenge'
setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Equipe de Robotica',
    maintainer_email='robotica@example.com',
    description='Prova 04 - planejamento e execucao de tarefas em armazem',
    license='MIT',
    entry_points={'console_scripts': [
        'evaluator = warehouse_task_challenge.evaluator:main',
        'marker_spawner = warehouse_task_challenge.marker_spawner:main',
        'dynamic_obstacle_manager = warehouse_task_challenge.dynamic_obstacle_manager:main',
    ]},
)
