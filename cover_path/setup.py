from setuptools import find_packages, setup

package_name = 'cover_path'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/cover_path.launch.py',
            'launch/track_path.launch.py',
        ]),
        ('share/' + package_name + '/config', [
            'config/cover_params.yaml',
            'config/path_tracker_params.yaml',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ztl',
    maintainer_email='ztl@todo.todo',
    description='Coverage path planning and tracking for cleaning robot',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'test_planner = cover_path.test_planner:main',
            'cover_path_node = cover_path.cover_path_node:main',
            'path_tracker = cover_path.path_tracker:main',
            'track_path_client = cover_path.track_path_client:main',
            'cover_path_bridge = cover_path.cover_path_bridge:main',
            'brush_bias_test = cover_path.brush_bias_test:main',
            'elevator_enter_test = cover_path.elevator_enter_test:main',
        ],
    },
)
