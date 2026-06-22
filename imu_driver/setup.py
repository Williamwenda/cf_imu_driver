from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'imu_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Wenda Zhao',
    maintainer_email='wenda.zhao@robotics.utias.utoronto.ca',
    description='ROS 2 driver that reads Crazyflie IMU data over the cflib appchannel.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_appchannel_driver = imu_driver.imu_appchannel_driver:main',
        ],
    },
)
