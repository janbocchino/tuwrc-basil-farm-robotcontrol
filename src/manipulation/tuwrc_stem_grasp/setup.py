from setuptools import find_packages, setup
setup(name='tuwrc_stem_grasp', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/tuwrc_stem_grasp']),
                  ('share/tuwrc_stem_grasp', ['package.xml'])],
      install_requires=['setuptools'], license='Apache-2.0',
      entry_points={'console_scripts': ['stem_grasp_server = tuwrc_stem_grasp.server:main',
                                        'stem_grasp = tuwrc_stem_grasp.client:main']})
