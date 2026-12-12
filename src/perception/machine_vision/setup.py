from setuptools import find_packages, setup

package_name = 'machine_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pcl_segmentation = machine_vision.pcl_segmentation:main',
            'pcl_multi_capture = machine_vision.pcl_multi_capture:main',
            'pcl_tsdf_capture = machine_vision.pcl_tsdf_capture:main'
        ],
    },
)
