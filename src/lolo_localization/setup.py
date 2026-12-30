import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'lolo_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LOLO AMR Forklift',
    maintainer_email='yinchheanyun21@gmail.com',
    description='Local odometry fusion (EKF) for LOLO',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'imu_covariance_relay = lolo_localization.imu_covariance_relay:main',
        ],
    },
)
