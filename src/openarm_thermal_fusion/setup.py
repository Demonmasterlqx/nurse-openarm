from glob import glob
from setuptools import setup

name = 'openarm_thermal_fusion'
setup(name=name, version='0.1.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                  ('share/' + name, ['package.xml', 'README.md']),
                  ('share/' + name + '/models', glob('models/*')),
                  ('share/' + name + '/config', glob('config/*.yaml')),
                  ('share/' + name + '/launch', glob('launch/*.launch.py'))],
      tests_require=['pytest'], entry_points={'console_scripts': [
          'thermal_fusion = openarm_thermal_fusion.node:main', 'replay = openarm_thermal_fusion.replay:main']})
