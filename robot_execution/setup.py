from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_execution'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xiami',
    maintainer_email='1819167309@qq.com',
    description='MoveIt grasp and place execution with gripper control',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'grasp_executor = robot_execution.grasp_executor:main',
            'grasp_benchmark = robot_execution.grasp_benchmark:main',
        ],
    },
)
