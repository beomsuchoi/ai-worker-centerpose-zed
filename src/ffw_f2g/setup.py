from setuptools import setup

setup(
    name='ffw_f2g',
    version='0.1.0',
    packages=['ffw_f2g'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/ffw_f2g']),
        ('share/ffw_f2g', ['package.xml']),
        ('share/ffw_f2g/launch', ['launch/f2g.launch.py']),
        ('share/ffw_f2g/config', ['config/zedm_f2g.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    entry_points={'console_scripts': ['f2g_node = ffw_f2g.entrypoint:main']},
)
