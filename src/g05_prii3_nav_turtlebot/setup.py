from glob import glob
import os
from setuptools import setup

package_name = 'g05_prii3_nav_turtlebot'


def ficheros_recursivos(carpeta):
    """Instala una carpeta completa conservando su estructura."""
    resultado = []
    for ruta, _, ficheros in os.walk(carpeta):
        if ficheros:
            resultado.append((
                os.path.join('share', package_name, ruta),
                [os.path.join(ruta, f) for f in ficheros],
            ))
    return resultado


setup(
    name=package_name,
    version='0.3.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.world')),
        (os.path.join('share', package_name, 'maps'),
            glob('maps/*')),
    ] + ficheros_recursivos('models'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ivan',
    maintainer_email='ivan@todo.todo',
    description='Sprint 3 G05: navegación del TurtleBot3 en el F1L3 (simulación)',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'initial_pose = g05_prii3_nav_turtlebot.initial_pose:main',
            'predefined_navigation = '
            'g05_prii3_nav_turtlebot.predefined_navigation:main',
            'autonomous_navigation = '
            'g05_prii3_nav_turtlebot.autonomous_navigation:main',
        ],
    },
)
