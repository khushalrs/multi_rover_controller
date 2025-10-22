import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'multi_rover_controller'

launch_files = glob(os.path.join('launch', '*'))
pkg_share_files = [p for p in glob(os.path.join('multi_rover_controller', '**', '*'), recursive=True) if os.path.isfile(p)]
config_files = [p for p in glob(os.path.join('config', '*')) if os.path.isfile(p)]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', launch_files),
        ('share/' + package_name + '/multi_rover_controller', pkg_share_files),
        ('share/' + package_name + '/config', config_files),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='frazergene',
    maintainer_email='khushalrs@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'square_controller = multi_rover_controller.sqaure_controller:main',
            'opposite_square_controller = multi_rover_controller.opposite_square_controller:main',
        ],
    },
)
