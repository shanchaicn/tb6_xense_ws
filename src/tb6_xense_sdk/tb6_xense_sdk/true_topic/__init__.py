import ctypes
import os

_dir = os.path.dirname(os.path.realpath(__file__))
ctypes.CDLL(os.path.join(_dir, 'libprotobuf.so.32'), mode=ctypes.RTLD_GLOBAL)
