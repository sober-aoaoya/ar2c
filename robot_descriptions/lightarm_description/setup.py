from setuptools import setup
import os
from glob import glob

package_name = 'lightarm_description'


def collect_data_files(base_dir):
    data = []
    for root, _, files in os.walk(base_dir):
        if not files:
            continue
        install_path = os.path.join('share', package_name, root)
        file_paths = [os.path.join(root, f) for f in files]
        data.append((install_path, file_paths))
    return data

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
    ] + collect_data_files('config'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='author',
    maintainer_email='todo@todo.com',
    description='The ' + package_name + ' package',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
