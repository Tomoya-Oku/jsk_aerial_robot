from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

# Python part of the human-to-DRAGON retargeting (heavy parts: src/kinematics/).
# dracomancer.srv remains the generated service module.
setup(**generate_distutils_setup(
    packages=['retarget'],
    package_dir={'': 'scripts'},
))
