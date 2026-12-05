from setuptools import find_packages, setup
setup(name='tuwrc_stem_grasp_planner', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/tuwrc_stem_grasp_planner']),
                  ('share/tuwrc_stem_grasp_planner', ['package.xml'])],
      install_requires=['setuptools'], license='Apache-2.0')
