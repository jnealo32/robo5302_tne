from setuptools import find_packages, setup

package_name = 'lidar_stop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tne',
    maintainer_email='tne@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lidar_safety_controller = lidar_stop.lidar_safety_controller:main',
            'checkin_controller = lidar_stop.checkin_controller:main'
        ],
    },
)
