from setuptools import find_packages, setup

pkg = 'nidar_mapping'
setup(
    name=pkg, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'dual_mode_lidar_node = nidar_mapping.dual_mode_lidar_node:main',
    ]},
)
