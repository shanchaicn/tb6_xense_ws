from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'tb6_xense_move'

def get_data_files():
    data_files = []
    data_files.append(('share/ament_index/resource_index/packages', ['resource/' + package_name]))
    data_files.append(('share/' + package_name, ['package.xml']))
    data_files.append(('share/' + package_name, ['plugin.xml']))
    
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
            'trajectory_bridge_node = tb6_xense_move.trajectory_bridge_node:main',
            'fake_trajectory_server = tb6_xense_move.fake_trajectory_server:main',
            'verify_rpc = tb6_xense_move.verify_rpc:main',
            'run_moveabsj_test = tb6_xense_move.run_moveabsj_test:main',
            'run_jog_cartesian_test = tb6_xense_move.run_jog_cartesian_test:main',
        ],
        'rqt_gui.plugin': [
            'tb6_xense_move/RobotPanelPlugin = tb6_xense_move.rqt_robot_panel:RobotPanelPlugin',
        ],
    },
)
