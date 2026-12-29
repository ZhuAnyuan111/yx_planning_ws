from distutils.core import setup

from catkin_pkg.python_setup import generate_distutils_setup


setup_args = generate_distutils_setup(
    packages=["bucket_fill_vision"],
    package_dir={"": "src"},
)

setup(**setup_args)
