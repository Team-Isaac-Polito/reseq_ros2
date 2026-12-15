from glob import glob

from setuptools import find_packages, setup

setup(
    name='reseq_arm_autonomy',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/reseq_arm_autonomy']),
        ('share/reseq_arm_autonomy', ['package.xml']),
        ('share/reseq_arm_autonomy/launch', glob('launch/*.launch.py')),
        ('share/reseq_arm_autonomy/config', glob('config/*.yaml')),
        ('share/reseq_arm_autonomy/worlds', glob('worlds/*.world')),
        ('share/reseq_arm_autonomy/worlds/textures', glob('worlds/textures/*')),
    ],
    install_requires=['setuptools'],
    extras_require={'policy': ['websockets>=12,<16', 'msgpack']},
    entry_points={
        'console_scripts': [
            'arm_manager = reseq_arm_autonomy.manager:main',
            'arm_tool = reseq_arm_autonomy.client:main',
            'arm_eval = reseq_arm_autonomy.evaluate:main',
            'arm_offline = reseq_arm_autonomy.offline:main',
            'arm_generate = reseq_arm_autonomy.generate:main',
        ]
    },
)
