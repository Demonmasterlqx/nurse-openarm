from setuptools import setup

name = 'openarm_thermal_camera'
setup(name=name, version='0.1.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                  ('share/' + name, ['package.xml']),
                  ('share/' + name + '/udev', ['udev/70-atk-ti2.rules'])],
      tests_require=['pytest'],
      entry_points={'console_scripts': ['thermal_camera = openarm_thermal_camera.node:main']})
