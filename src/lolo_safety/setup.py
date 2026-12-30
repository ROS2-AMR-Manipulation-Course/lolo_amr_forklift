import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'lolo_safety'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LOLO AMR Forklift',
    maintainer_email='yinchheanyun21@gmail.com',
    description='Application-level motion safety (not a certified safety function)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'motion_gate = lolo_safety.motion_gate:main',
            'sim_estop = lolo_safety.sim_estop:main',
        ],
    },
)
