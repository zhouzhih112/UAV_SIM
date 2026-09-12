#!/usr/bin/env python3

from distutils.core import setup

from catkin_pkg.python_setup import generate_distutils_setup


setup_args = generate_distutils_setup(
    packages=["uav_sim", "uav_sim.paper_rftcc", "uav_sim_hil"],
    package_dir={"": "src"},
)

setup(**setup_args)
