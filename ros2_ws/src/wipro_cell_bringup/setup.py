from glob import glob
from setuptools import find_packages, setup

package_name = "wipro_cell_bringup"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/urdf", glob("urdf/*")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Assignment author",
    maintainer_email="maintainer@example.com",
    description="UR5e retail-cell simulation and collision scene.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "scene_publisher = wipro_cell_bringup.scene_publisher:main",
            "check_cell = wipro_cell_bringup.check_cell:main",
            "check_orders = wipro_cell_bringup.check_orders:main",
            "vision_approach = wipro_cell_bringup.vision_approach:main",
            "execute_orders = wipro_cell_bringup.order_node:main",
            "generate_world = wipro_cell_bringup.scene:main",
        ]
    },
)
