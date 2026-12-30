from glob import glob
from setuptools import setup

pkg = 'wuji_glove_rviz'
share = 'share/' + pkg
setup(name=pkg, version='0.1.0', packages=[pkg],
      data_files=[('share/ament_index/resource_index/packages', ['resource/'+pkg]),
                  (share, ['package.xml', 'LICENSE', 'SOURCE_NOTES.md']),
                  (share+'/launch', glob('launch/*.launch.py')),
                  (share+'/rviz', glob('rviz/*.rviz')),
                  (share+'/glove_model', ['glove_model/LICENSE']),
                  (share+'/glove_model/urdf', glob('glove_model/urdf/*.urdf')),
                  (share+'/glove_model/mesh', glob('glove_model/mesh/*.STL'))],
      install_requires=['setuptools'], tests_require=['pytest'], zip_safe=False,
      entry_points={'console_scripts': ['glove_view_adapter = wuji_glove_rviz.adapter:main']})
