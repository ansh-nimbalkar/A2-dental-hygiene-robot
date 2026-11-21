from setuptools import setup
from glob import glob

package_name = 'basket_yolo_camera'
setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/examples', glob('examples/*.jpg')),
        ('share/' + package_name + '/docs', glob('docs/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MTRN4231 perception team',
    maintainer_email='team@example.invalid',
    description='YOLO RGB basket detection only; works beside C++ ROS 2 packages; no robot motion',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'basket_node = basket_yolo_camera.basket_node:main',
        'photo_replay_node = basket_yolo_camera.photo_replay_node:main',
    ]},
)
