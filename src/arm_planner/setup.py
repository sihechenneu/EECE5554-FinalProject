from setuptools import find_packages, setup

package_name = 'arm_planner'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sheng Wen',
    maintainer_email='sheng.wen@northeastern.edu',
    description='Direct joint control for PincherX-100 arm via Interbotix XS SDK',
    license='BSD',
    entry_points={
        'console_scripts': [
            'point_to_point = arm_planner.point_to_point:main',
            'pick_and_place = arm_planner.pick_and_place:main',
            'pregrep_place = arm_planner.pregrep_place:main',
            'moveit_pick_and_place = arm_planner.moveit_pick_and_place:main',
            'sdk_trajectory_controller = arm_planner.sdk_trajectory_controller:main',
        ],
    },
)
