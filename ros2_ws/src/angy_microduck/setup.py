from glob import glob

from setuptools import setup

package_name = 'angy_microduck'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/policies', glob('policies/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alejandro Daniel José Gómez Flórez',
    maintainer_email='aldajo92.gf@gmail.com',
    description='Walks the Microduck in the angy_sim simulator with its trained policy.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'microduck_policy = angy_microduck.policy_node:main',
        ],
    },
)
