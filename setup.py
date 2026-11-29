import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'semantic_mapping'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml') + glob('config/*.xml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config', 'benchmark'),
         glob('config/benchmark/*.yaml') + glob('config/benchmark/*.json')
         + ['config/benchmark/small_house_g3_v2_partition_20261119.csv']),
    ],
    install_requires=[
        'setuptools',
        # Exact compatible versions live in requirements-runtime-common.txt.
        # Keep ROS/colcon metadata non-pinning so an offline build never tries
        # to replace the platform Python environment implicitly.
        'numpy',
        'scipy',
        'Pillow',
        'PyYAML',
        'psutil',
    ],
    zip_safe=True,
    maintainer='yk',
    maintainer_email='yk@todo.todo',
    description='Go2 indoor open-vocabulary object navigation and verification.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'planar_odom_velocity = semantic_mapping.runtime.planar_odom_velocity:main',
            'sim_sensor_gate = semantic_mapping.gazebo.simulation_startup:main',
            'run_indoor_semantic_benchmark = semantic_mapping.gazebo.indoor_benchmark:main',
            'run_indoor_semantic_batch = semantic_mapping.gazebo.indoor_batch:main',
            'score_navigation_task = semantic_mapping.offline.score_navigation_task:main',
            'ovn_detector_node = semantic_mapping.runtime.ovn.detector:main',
            'ovn_instance_map_node = semantic_mapping.runtime.ovn.instance_map:main',
            'ovn_task_manager_node = semantic_mapping.runtime.ovn.task_manager:main',
            'nav_goal_bridge_node = '
            'semantic_mapping.runtime.nav_goal_bridge_node:main',
        ],
    },
)
