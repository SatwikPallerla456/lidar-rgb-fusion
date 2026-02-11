from setuptools import setup
import os
from glob import glob

package_name = 'adapters_pkg'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Adapters for cone fusion pipeline',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cones_to_posearray        = adapters_pkg.cones_to_posearray:main',
            'colorize_cones            = adapters_pkg.colorize_cones:main',
            'camera_info_fix           = adapters_pkg.camera_info_fix:main',
            'det2d_to_coloured_cones   = adapters_pkg.det2d_to_coloured_cones:main',
            'cones_markers             = adapters_pkg.cones_markers:main',
        ],
    },
)
