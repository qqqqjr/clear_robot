from setuptools import setup

package_name = 'reflector'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/detect.launch.py']),
        ('share/' + package_name + '/config', ['config/params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ztl',
    maintainer_email='ztl@todo.todo',
    description='Reflector detection using 3D LiDAR intensity',
    license='TODO',
    entry_points={
        'console_scripts': [
            'detector = reflector.detector_node:main',
        ],
    },
)
