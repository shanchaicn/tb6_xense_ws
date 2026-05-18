from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'tb6_xense_robot_state_broadcaster'

def get_data_files():
    data_files = []
    data_files.append(('share/ament_index/resource_index/packages', ['resource/' + package_name]))
    data_files.append(('share/' + package_name, ['package.xml']))
    
    directories = ['config']
    for directory in directories:
        for root, dirs, files in os.walk(directory):
            if files:
                dest = os.path.join('share', package_name, root)
                srcs = [os.path.join(root, f) for f in files]
                data_files.append((dest, srcs))
    return data_files

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    package_data={'': ['*.so', '*.so.*', '*.txt', '*.py']},
    data_files=get_data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shan',
    maintainer_email='shan@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_state_broadcaster_node = tb6_xense_robot_state_broadcaster.robot_state_broadcaster_node:main'
        ],
    },
)
