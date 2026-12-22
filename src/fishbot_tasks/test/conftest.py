import os
import sys

# 允许在源码目录直接 pytest：把包含 fishbot_tasks 包的目录塞进 sys.path
PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)
