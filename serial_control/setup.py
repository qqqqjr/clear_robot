from setuptools import find_packages, setup

package_name = 'serial_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/ultrasonic.launch.py']),
    ],
    install_requires=['setuptools','pyserial'],
    zip_safe=True,
    maintainer='ztl',
    maintainer_email='ztl@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        'chassis_node = serial_control.chassis_node:main',
        'motor_controller_node = serial_control.motor_controller_node:main',
        'ultrasonic_node = serial_control.ultrasonic_node:main',
        'odom_node = serial_control.odom_node:main',
        'face_recognition_node = serial_control.face_recognition_node:main',
        'fake_imu_node = serial_control.fake_imu_node:main',
        'map_accumulator_node = serial_control.map_accumulator_node:main',
        'safety_stop_node = serial_control.safety_stop_node:main',
        'odom_test_node = serial_control.odom_test_node:main',
        'odom_rotate_calib_node = serial_control.odom_rotate_calib_node:main',
        'scan_noise_detect_node = serial_control.scan_noise_detect_node:main',
        'ultrasonic_fast_test = serial_control.ultrasonic_fast_test:main',
        'ultrasonic_probe = serial_control.ultrasonic_probe:main',
        'httpnav2 = serial_control.httpnav2:main',
        ],
    },
)
