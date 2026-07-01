import sys
from setuptools import setup, Extension
import pybind11

# Настройка флагов компиляции в зависимости от ОС
if sys.platform == 'win32':
    extra_compile_args = ['/openmp', '/O2', '/std:c++14']
    extra_link_args = []
else:
    extra_compile_args = ['-fopenmp', '-O3', '-std=c++11']
    extra_link_args = ['-fopenmp']

ext_modules = [
    Extension(
        'lbm_solver',
        ['solver.cpp'],
        include_dirs=[pybind11.get_include()],
        extra_compile_args=extra_compile_args,
        extra_link_args=extra_link_args,
        language='c++'
    ),
]

setup(
    name='lbm_solver',
    version='1.0',
    ext_modules=ext_modules,
    zip_safe=False,
)