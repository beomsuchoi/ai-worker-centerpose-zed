from glob import glob

from setuptools import find_packages, setup

package_name = 'ffw_bin_pick'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.urdf')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='beomsuchoi',
    maintainer_email='beomsoochoi11@gmail.com',
    description='Top-down bin picking with CenterPose + MoveIt for AI Worker',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bin_pick_node = ffw_bin_pick.bin_pick_node:main',
            'fake_robot = ffw_bin_pick.fake_robot:main',
            'demo_runner = ffw_bin_pick.demo_runner:main',
            'initial_pose = ffw_bin_pick.initial_pose:main',
        ],
    },
)
