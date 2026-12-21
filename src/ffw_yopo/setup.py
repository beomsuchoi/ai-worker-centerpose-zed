from setuptools import setup

setup(
    name='ffw_yopo',
    version='0.1.0',
    packages=['ffw_yopo'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/ffw_yopo']),
        ('share/ffw_yopo', ['package.xml']),
        ('share/ffw_yopo/launch', ['launch/yopo.launch.py']),
        ('share/ffw_yopo/config', ['config/zedm_rgb.yaml', 'config/zedm_depth.yaml', 'config/zedm_fast.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    entry_points={'console_scripts': ['yopo_node = ffw_yopo.node:main']},
)
