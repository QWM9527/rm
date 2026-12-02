from setuptools import setup
from glob import glob
setup(name='rm_sentry_control', version='0.1.0', packages=['rm_sentry_control'],
 data_files=[('share/ament_index/resource_index/packages',['resource/rm_sentry_control']),('share/rm_sentry_control',['package.xml']),('share/rm_sentry_control/launch',glob('launch/*')),('share/rm_sentry_control/config',glob('config/*'))],
 tests_require=['pytest'], install_requires=['setuptools'], zip_safe=True, maintainer='QWM9527', maintainer_email='qwm9527@users.noreply.github.com', description='Sentry integration', license='Apache-2.0',
 entry_points={'console_scripts':['guard = rm_sentry_control.nodes:guard_main','mock = rm_sentry_control.nodes:mock_main','serial_bridge = rm_sentry_control.nodes:serial_main','patrol = rm_sentry_control.patrol:main']})
