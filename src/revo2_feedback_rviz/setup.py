from glob import glob
from setuptools import setup

pkg = 'revo2_feedback_rviz'
share = 'share/' + pkg
data = [('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        (share, ['package.xml', 'LICENSE', 'SOURCE_NOTES.md'])]
for folder, pattern in [('launch', '*.launch.py'), ('rviz', '*.rviz'), ('config', '*.yaml'),
                        ('urdf', '*.urdf'), ('meshes/revo2_left_hand', '*.STL'),
                        ('meshes/revo2_right_hand', '*.STL')]:
    data.append((share + '/' + folder, glob(folder + '/' + pattern)))
setup(name=pkg, version='0.1.0', packages=[pkg], data_files=data,
      install_requires=['setuptools'], tests_require=['pytest'], zip_safe=False,
      entry_points={'console_scripts': ['feedback_view_adapter = revo2_feedback_rviz.adapter:main']})
