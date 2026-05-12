import os
from ctypes import *

sdk_path = r"C:\Program Files\HuarayTech\MV Viewer\Application\x64"

os.add_dll_directory(sdk_path)

dll = WinDLL(os.path.join(sdk_path, "MVSDKmd.dll"))

print("SDK loaded OK")