from setuptools import setup

package_name = 'tf_conversion'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your@email.com',
    description='TF pose conversion node',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'pose_transform = tf_conversion.pose_transform_node:main',
        ],
    },
)
