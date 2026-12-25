from setuptools import find_packages
from setuptools import setup

from glob import glob
import os


package_name = 'dynamic_move'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='marks',
    maintainer_email='153632015+marks-jhojan@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'orbit_weaver = dynamic_move.orbit_weaver:main',
            'torque_forge = dynamic_move.torque_forge:main',
            'motion_foundry = dynamic_move.motion_foundry:main',
            'state_cartographer = dynamic_move.state_cartographer:main',
            'spatial_tracer = dynamic_move.spatial_tracer:main',
            'response_observer = dynamic_move.response_observer:main',
            ],
    },
)
