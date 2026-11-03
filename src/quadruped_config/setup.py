from setuptools import find_packages, setup


package_name = 'quadruped_config'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    description='Shared configuration loading for quadruped deployment and hardware tools.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'hardware_tool = quadruped_config.hardware_tool:main',
        ],
    },
)
