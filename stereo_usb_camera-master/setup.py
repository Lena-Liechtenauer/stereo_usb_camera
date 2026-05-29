from setuptools import setup

package_name = 'stereo_usb_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/stereo_rtabmap.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Stereo USB camera publisher with RTAB-Map launch integration.',
    license='BSD',
    entry_points={
        'console_scripts': [
            'stereo_camera_publisher = stereo_usb_camera.stereo_camera_publisher:main',
        ],
    },
)