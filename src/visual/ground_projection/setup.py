from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ground_projection'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='martin',
    maintainer_email='chen.sihe1@northeastern.edu',
    description='Projects depth images to 2D Laserscan for obstacle avoidance',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'depth_to_scan_node = ground_projection.depth_to_scan_node:main',
        ],
    },
)
