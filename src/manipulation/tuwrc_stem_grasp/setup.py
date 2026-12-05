from setuptools import find_packages, setup
from pathlib import Path
from glob import glob
import os
root = Path(__file__).resolve().parents[3]
setup(name='tuwrc_stem_grasp', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/tuwrc_stem_grasp']),
                  ('share/tuwrc_stem_grasp', ['package.xml']),
                  ('share/tuwrc_stem_grasp/launch', glob('launch/*.launch.py')),
                  ('share/tuwrc_stem_grasp/config', [os.path.relpath(root/'config/plant_stations.yaml', Path(__file__).parent),
                                                     os.path.relpath(root/'docs/farm_layout.yaml', Path(__file__).parent)])],
      install_requires=['setuptools'], license='Apache-2.0',
      entry_points={'console_scripts': ['stem_grasp_server = tuwrc_stem_grasp.server:main',
                                        'stem_grasp = tuwrc_stem_grasp.client:main',
                                        'harvest_coordinator = tuwrc_stem_grasp.coordinator:main',
                                        'harvest_plant = tuwrc_stem_grasp.harvest_client:main']})
