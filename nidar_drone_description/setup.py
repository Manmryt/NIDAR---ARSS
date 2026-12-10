import os
from glob import glob
from setuptools import find_packages, setup

pkg = 'nidar_drone_description'
setup(
    name=pkg, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        (os.path.join('share', pkg, 'launch'), glob('launch/*.py')),
        (os.path.join('share', pkg, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', pkg, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', pkg, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'], zip_safe=True,
)
