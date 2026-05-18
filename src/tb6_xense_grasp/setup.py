from setuptools import find_packages, setup
import os

package_name = 'tb6_xense_grasp'

def get_data_files():
    data_files = []
    data_files.append(('share/ament_index/resource_index/packages', ['resource/' + package_name]))
    data_files.append(('share/' + package_name, ['package.xml']))
    for d in ['launch', 'config']:
        if os.path.isdir(d):
            for root, _, files in os.walk(d):
                if files:
                    dest = os.path.join('share', package_name, root)
                    data_files.append((dest, [os.path.join(root, f) for f in files]))
    return data_files

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=get_data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shan',
    maintainer_email='shan@todo.todo',
    description='GraspNet + TB6 ROS2 grasp bridge',
    license='TODO',
    entry_points={
        'console_scripts': [
            'grasp_bridge_node = tb6_xense_grasp.grasp_bridge_node:main',
            'static_point_cloud_node = tb6_xense_grasp.static_point_cloud_node:main',
        ],
    },
)
