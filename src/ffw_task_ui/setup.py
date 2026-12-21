from glob import glob
from setuptools import find_packages, setup

setup(
    name='ffw_task_ui', version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/ffw_task_ui']),
        ('share/ffw_task_ui', ['package.xml', 'README.md']),
        ('share/ffw_task_ui/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Pyo', maintainer_email='pyo@robotis.com',
    description='Manual namespace-selectable Trigger task desktop client',
    license='Apache-2.0', tests_require=['pytest'],
    entry_points={'console_scripts': [
        'task_ui = ffw_task_ui.task_ui:main',
        'yopo_preview = ffw_task_ui.yopo_preview:main',
    ]},
)
