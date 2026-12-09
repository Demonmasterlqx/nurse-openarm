from glob import glob
from setuptools import setup

name = 'openarm_thermal_fusion'
setup(name=name, version='0.1.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                  ('share/' + name, ['package.xml', 'README.md']),
                  *[('share/' + name + '/' + directory, glob(directory + '/*'))
                    for directory in ('models', 'config', 'launch')]],
      tests_require=['pytest'], entry_points={'console_scripts': [
          'thermal_fusion = openarm_thermal_fusion.node:main', 'replay = openarm_thermal_fusion.replay:main']})
