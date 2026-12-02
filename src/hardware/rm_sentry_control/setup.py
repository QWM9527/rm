from setuptools import setup
from glob import glob
setup(name='rm_sentry_control', version='0.1.0', packages=['rm_sentry_control'],
 data_files=[('share/ament_index/resource_index/packages',['resource/rm_sentry_control']),('share/rm_sentry_control',['package.xml']),('share/rm_sentry_control/launch',glob('launch/*.py')),('share/rm_sentry_control/config',glob('config/*.yaml'))],
 tests_require=['pytest'], install_requires=['setuptools'], zip_safe=True, maintainer='QWM9527', maintainer_email='qwm9527@users.noreply.github.com', description='Sentry integration', license='Apache-2.0',
 entry_points={'console_scripts':['localization_monitor = rm_sentry_control.supervisor:localization_main','safety_supervisor = rm_sentry_control.supervisor:safety_main','guard = rm_sentry_control.nodes:guard_main','mock = rm_sentry_control.nodes:mock_main','serial_bridge = rm_sentry_control.nodes:serial_main','patrol = rm_sentry_control.patrol:main']})
