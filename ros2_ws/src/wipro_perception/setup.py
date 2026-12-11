from glob import glob
from setuptools import find_packages, setup

package_name = "wipro_perception"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/models", glob("models/*")),
    ],
    install_requires=["setuptools"],
    description="Learned shelf product detection and RGB-D localization.",
    maintainer="Assignment author",
    maintainer_email="maintainer@example.com",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "check_camera = wipro_perception.check_camera:main",
            "collect_dataset = wipro_perception.collect:main",
            "train_detector = wipro_perception.train:main",
            "detect_products = wipro_perception.node:main",
            "check_perception = wipro_perception.check_perception:main",
        ]
    },
)
