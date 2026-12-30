from setuptools import setup

name = "motionbrain_fleet_sim"
setup(
    name=name,
    version="0.1.0",
    packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
    ],
    tests_require=["pytest"],
    install_requires=["setuptools"],
    maintainer="Jeongsoo Park",
    maintainer_email="ParkJsoo@users.noreply.github.com",
    description="Read-only Office fleet recording projection for MotionBrain.",
    license="MIT",
)
