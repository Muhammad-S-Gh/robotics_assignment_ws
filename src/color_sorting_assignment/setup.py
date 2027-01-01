from glob import glob
from setuptools import find_packages, setup

package_name = 'color_sorting_assignment'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/worlds', glob('worlds/*.wbt')),
        ('share/' + package_name + '/protos', glob('protos/*.proto')),
        ('share/' + package_name + '/protos/youbot',glob('protos/youbot/*.proto')),
        ('share/' + package_name + '/textures', glob('textures/*')),
        ('share/' + package_name + '/controllers/line_follower',
         glob('controllers/line_follower/*.py')),
        ('share/' + package_name + '/controllers/robot2_idle',
         glob('controllers/robot2_idle/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Color Sorting Assignment Team',
    maintainer_email='team@example.com',
    description='Webots arena and ROS 2 Python package for the color sorting assignment.',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
