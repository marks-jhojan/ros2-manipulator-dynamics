from setuptools import setup
import os
from glob import glob

package_name = 'inspection_system'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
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
            'camera_publisher = inspection_system.camera_publisher:main',
            'inspector_subscriber = inspection_system.inspector_subscriber:main',
        ],
    },
)
