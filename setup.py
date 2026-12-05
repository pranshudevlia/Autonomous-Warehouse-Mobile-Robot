from setuptools import setup, find_packages
from glob import glob

package_name='warehouse_amr'
setup(name=package_name, version='0.1.0', packages=find_packages(exclude=['tests']),
      data_files=[('share/ament_index/resource_index/packages',['resource/'+package_name]),
                  ('share/'+package_name,['package.xml']),
                  ('share/'+package_name+'/launch',glob('launch/*.launch.py'))],
      install_requires=['setuptools','numpy','matplotlib'], zip_safe=True,
      maintainer='Project Maintainer', maintainer_email='maintainer@example.com',
      description='A* warehouse AMR navigation with ROS 2 and a lightweight simulator',
      license='MIT',
      entry_points={'console_scripts':[
          'planner = warehouse_amr.planner:main',
          'controller = warehouse_amr.controller:main',
          'simulator = warehouse_amr.simulator:main',
          'gui = warehouse_amr.gui:main',
          'preview = warehouse_amr.preview:main']})
