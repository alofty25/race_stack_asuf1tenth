#!/usr/bin/env bash
# Builds range_libc (https://github.com/kctess5/range_libc) for Python 3.12 / ROS 2 and installs it
# into the user site-packages. The upstream setup.py is Python 2 + distutils and imports ROS 1 tf.
set -e
DIR=${1:-$HOME/ws/third_party/range_libc}
[ -d "$DIR" ] || git clone https://github.com/kctess5/range_libc.git "$DIR"
cd "$DIR/pywrapper"
sed -i -E 's/^(\s*)print "(.*)"\s*$/\1print("\2")/' RangeLibc.pyx
sed -i 's/^    import tf.transformations$/    import math/' RangeLibc.pyx
sed -i 's/^    roll, pitch, yaw = tf.transformations.euler_from_quaternion((x, y, z, w))$/    yaw = math.atan2(2.0*(w*z + x*y), 1.0 - 2.0*(y*y + z*z))/' RangeLibc.pyx
cat > setup_py3.py <<'PY'
from setuptools import setup, Extension
from Cython.Build import cythonize
import numpy
ext = Extension("range_libc", ["RangeLibc.pyx", "../vendor/lodepng/lodepng.cpp"],
    extra_compile_args=["-w", "-std=c++11", "-march=native", "-ffast-math", "-fno-math-errno", "-O3"],
    extra_link_args=["-std=c++11"], include_dirs=["../", numpy.get_include()],
    define_macros=[("USE_CUDA", "0")], language="c++")
setup(name="range_libc", version="0.1", ext_modules=cythonize([ext], compiler_directives={"language_level": "2"}))
PY
python3 setup_py3.py build_ext --inplace
SP=$(python3 -m site --user-site); mkdir -p "$SP"
cp range_libc.cpython-*-linux-gnu.so "$SP/"
echo "range_libc installed to $SP"
