from glob import glob

from setuptools import find_packages, setup

package_name = "builder_level0"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="builder",
    maintainer_email="noreply@example.com",
    description="builder's Level 0 on the real Med 14 and Allegro hand",
    license="MIT",
    entry_points={
        "console_scripts": [
            "level0_node = builder_level0.level0_node:main",
            "tactile_check = builder_level0.tactile_check:main",
        ],
    },
)
