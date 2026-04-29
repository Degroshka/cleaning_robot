from setuptools import setup
from glob import glob

package_name = 'cleaning_robot'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='Autonomous cleaning robot prototype',
    license='Apache-2.0',
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    entry_points={
        'console_scripts': [
            'mission_manager = cleaning_robot.mission_manager:main',
            'safety_node = cleaning_robot.safety_node:main',
            'tf_republisher = cleaning_robot.tf_republisher:main',
        ],
    },
)
