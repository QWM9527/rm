from glob import glob

from setuptools import setup

setup(
    name='sentry_strategy',
    version='0.1.0',
    packages=['sentry_strategy'],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/sentry_strategy']),
        ('share/sentry_strategy', ['package.xml']),
        ('share/sentry_strategy/config', glob('config/*.yaml')),
    ],
    tests_require=['pytest'],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='QWM9527',
    maintainer_email='QWM9527@users.noreply.github.com',
    description='Autonomous strategy layer for RMUL 3v3 sentry',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'strategy_adapter = sentry_strategy.node:main',
        ],
    },
)
