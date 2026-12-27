from glob import glob

from setuptools import find_packages, setup

name = 'auv_repair_sim'
nodes = {'firmware': 'firmware_node', 'sensors': 'sensor_node', 'kalman': 'kalman_node', 'crack_detector': 'crack_node',
         'arm': 'arm_node', 'sealant': 'sealant_node', 'mission': 'mission_node',
         'teleop': 'teleop_node', 'compare': 'compare_node', 'plot_filters': 'plot_filters'}
setup(
    name=name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', [f'resource/{name}']), (f'share/{name}', ['package.xml'])]
    + [(f'share/{name}/{d}', glob(f'{d}/*')) for d in ('config', 'launch', 'worlds', 'models', 'media')],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Sagnik Mitra', maintainer_email='user@example.com',
    description='AUV crack inspection and repair simulation', license='TODO',
    entry_points={'console_scripts': [f'{k} = {name}.{v}:main' for k, v in nodes.items()]})
