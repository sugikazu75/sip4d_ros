## catkin から呼ばれる。直接 python setup.py する用途は想定していない。
from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup_args = generate_distutils_setup(
    packages=["sip4d_ros", "sip4d_ros.core", "sip4d_ros.collectors"],
    package_dir={"": "src"},
    package_data={"sip4d_ros": ["profiles/*.yaml"]},
)

setup(**setup_args)
