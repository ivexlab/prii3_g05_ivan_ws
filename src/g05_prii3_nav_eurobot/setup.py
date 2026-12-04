from setuptools import find_packages, setup

package_name = 'g05_prii3_nav_eurobot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ivanubnt',
    maintainer_email='184417251+ivexlab@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'navegar_arucos = g05_prii3_nav_eurobot.navegar_arucos:main',
        ],
    },
)
