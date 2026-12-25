import os
from glob import glob
from setuptools import setup

package_name = 'dynamic'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join(
                'share',
                package_name,
                'launch'
            ),
            glob('launch/*.py')
        ),
        (
            os.path.join(
                'share',
                package_name,
                'config'
            ),
            glob('config/*.yaml')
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
            (
                'reference_generator = '
                'dynamic.reference_generator:main'
            ),
            (
                'inverse_dynamics = '
                'dynamic.inverse_dynamics:main'
            ),
            (
                'forward_dynamics = '
                'dynamic.forward_dynamics:main'
            ),
            (
                'visualizer_3d = '
                'dynamic.visualizer_3d:main'
            ),
            (
                'plotter_node = '
                'dynamic.plotter_node:main'
            ),
        ],
    },
)
