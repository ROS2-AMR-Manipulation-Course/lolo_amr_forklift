from glob import glob

from setuptools import find_packages, setup

package_name = 'lolo_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LOLO',
    maintainer_email='yinchheanyun21@gmail.com',
    description='ArUco pallet marker detection for the LOLO AMR forklift',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'aruco_node = lolo_perception.aruco_node:main',
        'generate_marker_image = lolo_perception.generate_marker_image:main',
    ]},
)
