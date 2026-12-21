from setuptools import setup

name = 'ffw_topdown_pick'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml', 'README.md']),
        ('share/' + name + '/launch', ['launch/topdown_pick.launch.py']),
    ],
    install_requires=['setuptools'],
    description='SG2 vertical pick and hold for Task Control',
    license='Apache-2.0',
    maintainer='beomsuchoi', maintainer_email='beomsoochoi11@gmail.com',
    entry_points={'console_scripts': ['pick_server = ffw_topdown_pick.node:main']},
)
