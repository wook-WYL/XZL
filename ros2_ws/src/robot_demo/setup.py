from setuptools import setup

package_name = "robot_demo"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="xzl",
    maintainer_email="xzl@example.com",
    description="机器人状态链路示例与在线自检节点",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "status_node = robot_demo.status_node:main",
            "status_listener = robot_demo.status_listener:main",
            "selftest = robot_demo.selftest:main",
        ],
    },
)
