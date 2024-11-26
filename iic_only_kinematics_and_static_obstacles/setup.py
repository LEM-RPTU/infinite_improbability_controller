import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'iic_only_kinematics_and_static_obstacles'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rcj',
    maintainer_email='lul42xex@rptu.de',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mpc_calculation_node = iic_only_kinematics_and_static_obstacles.mpc_calculation_node:main'
        ],
    },
)
