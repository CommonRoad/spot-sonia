#### setup.py based on Dean Moldovan's minimal example version  ###


import os
import re
import sys
import platform
import subprocess

from setuptools import setup, Extension, find_packages
from setuptools.command.build_ext import build_ext
from distutils.version import LooseVersion

import os

__version__ = '0.0.1'


# check compiler version
def check_compiler_version(compiler):
    version = subprocess.run([compiler, "-dumpversion"], stdout=subprocess.PIPE).stdout
    if int(version[0]) < 7:
        print("{}>=7.0.0!".format(compiler))
        exit(1)


check_compiler_version("gcc")
check_compiler_version("g++")

# add environment args
os.environ['CFLAGS'] = '-fopenmp -O3'
os.environ['LDFLAGS'] = '' ''


class CMakeExtension(Extension):
    def __init__(self, name, sourcedir=''):
        Extension.__init__(self, name, sources=[])
        self.sourcedir = os.path.abspath(sourcedir)


class CMakeBuild(build_ext):
    def run(self):
        try:
            out = subprocess.check_output(['cmake', '--version'])
        except OSError:
            raise RuntimeError(
                "CMake must be installed to build the following extensions: "
                + ", ".join(e.name for e in self.extensions)
            )

        if platform.system() == "Windows":
            cmake_version = LooseVersion(
                re.search(r'version\s*([\d.]+)', out.decode()).group(1)
            )
            if cmake_version < '3.1.0':
                raise RuntimeError("CMake >= 3.1.0 is required on Windows")

        for ext in self.extensions:
            self.build_extension(ext)

    def build_extension(self, ext):
        extdir = os.path.abspath(os.path.dirname(self.get_ext_fullpath(ext.name)))
        cmake_args = [
            '-DCMAKE_LIBRARY_OUTPUT_DIRECTORY=' + extdir,
            '-DPYTHON_EXECUTABLE=' + sys.executable,
            '-DVARIANT:STRING=PYTHON',
        ]

        cfg = 'Debug' if self.debug else 'Release'
        build_args = ['--config', cfg]

        if platform.system() == "Windows":
            cmake_args += [
                '-DCMAKE_LIBRARY_OUTPUT_DIRECTORY_{}={}'.format(cfg.upper(), extdir)
            ]
            if sys.maxsize > 2 ** 32:
                cmake_args += ['-A', 'x64']
            build_args += ['--', '/m']
        else:
            cmake_args += ['-DCMAKE_BUILD_TYPE=' + cfg]
            build_args += ['--']

        if 'BUILD_JOBS' in os.environ:
            build_args += ['-j'] + [os.environ['BUILD_JOBS']]
        else:
            build_args += ['-j'] + ['20']

        env = os.environ.copy()
        env['CXXFLAGS'] = '{} -DVERSION_INFO=\\"{}\\"'.format(
            env.get('CXXFLAGS', ''), self.distribution.get_version()
        )
        if not os.path.exists(self.build_temp):
            os.makedirs(self.build_temp)
        subprocess.check_call(
            ['cmake', ext.sourcedir] + cmake_args, cwd=self.build_temp, env=env
        )
        subprocess.check_call(
            ['cmake', '--build', '.'] + build_args, cwd=self.build_temp
        )


setup(
    name='commonroad-spot',
    version='0.0.1',
    author='Sebastian Kaster',
    author_email='sebastiankaster@googlemail.com',
    description='Using pybind11 and commonroad_spot module to expose SPOT to python',
    long_description=open("README.md", encoding="utf8").read(),
    long_description_content_type="text/markdown",
    ext_modules=[CMakeExtension('spot_pybind11')],
    cmdclass=dict(build_ext=CMakeBuild),
    packages=find_packages('interface/python'),
    package_dir={"commonroad_spot": "interface/python/commonroad_spot"},
    # package_data={'commonroad_spot': ['spot.cpython-37m-x86_64-linux-gnu.so']},
    package_data={"commonroad_spot": ["*.yaml"],
                  "": ["build/lib.linux-x86_64-3.7/spot.cpython-37m-x86_64-linux-gnu.so"]},
    include_package_data=True,
    install_requires=[
        'numpy',
        'line_profiler_pycharm',
        # TODO add more
    ],
    classifiers=[
        "Programming Language :: C++",
        "Programming Language :: Python :: 3.7",
        "Operating System :: POSIX :: Linux",
        "Operating System :: MacOS",
    ],
    zip_safe=False,
)
