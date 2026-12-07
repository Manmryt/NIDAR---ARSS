from setuptools import setup
import os
from glob import glob
pkg = 'nidar_auto'
setup(
    name=pkg, version='0.1.0', packages=[pkg],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        (os.path.join('share', pkg, 'launch'), glob('launch/*.py')),
        (os.path.join('share', pkg, 'config'), glob('config/*')),
        (os.path.join('share', pkg, 'sdf'), glob('sdf/*')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'pose_tf = nidar_auto.pose_tf:main',
        'thermal_detector = nidar_auto.thermal_detector:main',
        'detection_localizer = nidar_auto.detection_localizer:main',
        'frontier_explorer = nidar_auto.frontier_explorer:main',
        'mission_manager = nidar_auto.mission_manager:main',
    ]},
)
