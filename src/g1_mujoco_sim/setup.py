from setuptools import setup

name = "g1_mujoco_sim"
setup(name=name, version="0.1.0", packages=[name],
      data_files=[("share/ament_index/resource_index/packages", ["resource/" + name]),
                  ("share/" + name, ["package.xml"])],
      entry_points={"console_scripts": [
          "arm_sim = g1_mujoco_sim.node:main",
          "gravity_benchmark = g1_mujoco_sim.benchmark:main"]})
