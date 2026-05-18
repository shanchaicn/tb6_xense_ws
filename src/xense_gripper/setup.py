from setuptools import setup

package_name = "xense_gripper"

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/xense_gripper.launch.py"]),
        ("share/" + package_name + "/config", ["config/xense_gripper_node.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="shan",
    maintainer_email="shan@todo.todo",
    description="Xense gripper ROS2 interface in Python using xensegripper.",
    license="TODO: License declaration",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "xense_gripper_node = xense_gripper.xense_gripper_node:main",
            "demo_soft_grasp = xense_gripper.demo_soft_grasp:main",
        ],
    },
)

