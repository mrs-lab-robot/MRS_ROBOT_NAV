from setuptools import setup

package_name = "openflex_nav_service"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", ["config/places.example.yaml"]),
        ("share/" + package_name + "/config", ["config/places.yaml"]),
        ("share/" + package_name + "/launch", ["launch/nav_service.launch.py"]),
        ("share/" + package_name + "/tools", ["tools/mark_places.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="OpenFlex",
    maintainer_email="dev@openflex.com",
    description="Named-place navigation task service for MRS_ROBOT",
    license="CC-BY-NC-SA-4.0",
    entry_points={
        "console_scripts": [
            "nav_service = openflex_nav_service.nav_service:main",
        ]
    },
)
