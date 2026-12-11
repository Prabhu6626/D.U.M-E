from glob import glob
from setuptools import setup

name='dume_assistant'
setup(name=name,version='0.1.0',packages=[name],
      data_files=[('share/ament_index/resource_index/packages',['resource/'+name]),
                  ('share/'+name,['package.xml']),('share/'+name+'/config',glob('config/*.json'))],
      install_requires=['setuptools'],zip_safe=True,maintainer='D.U.M-E contributors',
      maintainer_email='maintainers@example.invalid',description='Workshop robot operator and teaching nodes',
      license='MIT',entry_points={'console_scripts':[
          'supervisor = dume_assistant.supervisor:main','safety = dume_assistant.safety:main',
          'observations = dume_assistant.observations:main','keyboard = dume_assistant.operator:keyboard',
          'startup_check = dume_assistant.startup_check:main',
          'command = dume_assistant.operator:command']})
