from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'kinematic_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')
        ),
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
            'ur10_fk_publisher = kinematic_robot.ur10_fk_publisher:main',
            'ur10_fk_calculator = kinematic_robot.ur10_fk_calculator:main',
            'ur10_fk_plotter = kinematic_robot.ur10_fk_plotter:main',

            'ur10_ik_publisher = kinematic_robot.ur10_ik_publisher:main',
            'ur10_ik_calculator = kinematic_robot.ur10_ik_calculator:main',
            'ur10_ik_plotter = kinematic_robot.ur10_ik_plotter:main',
        ],
    },
)
