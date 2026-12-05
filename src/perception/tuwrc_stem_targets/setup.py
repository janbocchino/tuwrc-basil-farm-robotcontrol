from setuptools import find_packages, setup

setup(name='tuwrc_stem_targets', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/tuwrc_stem_targets']),
                  ('share/tuwrc_stem_targets', ['package.xml'])],
      install_requires=['setuptools', 'numpy', 'scipy', 'PyYAML', 'matplotlib'],
      entry_points={'console_scripts': ['stem_targets = tuwrc_stem_targets.cli:main',
          'plant_capture = tuwrc_stem_targets.capture_node:main',
          'live_stem_detector = tuwrc_stem_targets.detector_node:main']},
      license='Apache-2.0')
