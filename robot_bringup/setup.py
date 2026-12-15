from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xiami',
    maintainer_email='1819167309@qq.com',
    description='Single launch entry for the Phase 2 grasping stack',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
)
