from setuptools import setup, find_packages
from glob import glob

package = 'airmouse_navigation'
setup(name=package,version='0.1.0',packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages',['resource/'+package]),
                  ('share/'+package,['package.xml']),
                  ('share/'+package+'/launch',glob('launch/*.py'))],
      install_requires=['setuptools','numpy','scipy'], zip_safe=True,
      description='Fixed-altitude frontier exploration and safe grid planning',
      maintainer='AirMouse Team',maintainer_email='maintainer@example.invalid',
      license='MIT',
      entry_points={'console_scripts':['navigator = airmouse_navigation.navigator:main']})
