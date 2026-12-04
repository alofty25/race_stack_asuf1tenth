from glob import glob
from setuptools import setup

package_name = 'synpf'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ASUF',
    maintainer_email='noreply@example.com',
    description='ROS 2 SynPF with relocalization',
    license='MIT',
    entry_points={'console_scripts': ['synpf_node = synpf.synpf_node:main']},
)
