from glob import glob

from setuptools import find_packages, setup

pkg = "wuji_revo2_agx_retarget"
setup(
    name=pkg,
    version="0.1.0",
    packages=find_packages(),
    package_data={
        pkg + "._vendor.agx_retargeting": [
            "LICENSE", "config/*.yaml", "description/urdf/revo2/*.urdf",
            "description/urdf/revo2/LICENSE",
        ],
    },
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + pkg]),
        ("share/" + pkg, ["package.xml", "SOURCE_NOTES.md", "VENDOR_MANIFEST.json",
                          "AGX_ALGORITHM.md", "requirements-agx.txt"]),
        ("share/" + pkg + "/config", glob("config/*.yaml")),
    ],
    # Heavy numerical dependencies are optional and installed in .venv-agx only.
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=False,
    entry_points={"console_scripts": [
        "agx_retarget = wuji_revo2_agx_retarget.retarget_node:main",
    ]},
)
