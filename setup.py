from glob import glob
import os

from setuptools import find_packages
from setuptools import setup

package_name = 'toio_fleet_adapter'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='atinfinity',
    maintainer_email='dandelion1124@gmail.com',
    description='Open-RMF EasyFullControl fleet adapter for toio Core Cubes '
    'driven by Nav2',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fleet_adapter=toio_fleet_adapter.fleet_adapter:main',
        ],
    },
)
