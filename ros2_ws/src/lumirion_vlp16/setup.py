import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'lumirion_vlp16'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'numpy', 'pyyaml'],
    zip_safe=True,
    maintainer='Lumirion contributors',
    maintainer_email='tthom289@users.noreply.github.com',
    description='Velodyne VLP-16 rotating-head scanner: per-point deskew, '
                'IMX296 / thermal camera colorization',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'deskew_node = lumirion_vlp16.nodes.deskew_node:main',
        ],
    },
)
