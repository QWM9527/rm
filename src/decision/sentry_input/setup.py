from glob import glob

from setuptools import setup

setup(
    name='sentry_input',
    version='0.1.0',
    packages=['sentry_input'],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/sentry_input']),
        ('share/sentry_input', ['package.xml']),
        ('share/sentry_input/config', glob('config/*.yaml')),
    ],
    tests_require=['pytest'],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='QWM9527',
    maintainer_email='QWM9527@users.noreply.github.com',
    description='Tactical input handoff from referee, perception, and self-aim contracts',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'tactical_input_adapter = sentry_input.node:main',
        ],
    },
)
