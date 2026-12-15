from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(
    packages=['go_local_sim', 'go_local_core', 'go_local_perception', 'go_planner_sim_assets'],
    package_dir={'': 'src'}))
