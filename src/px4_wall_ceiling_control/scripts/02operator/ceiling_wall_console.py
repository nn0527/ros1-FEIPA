#!/usr/bin/env python3
# 网页测试台入口：加载统一控制台服务，打开测试页面所需的功能由服务模块提供。
from pathlib import Path
import sys

sys.path.append(str(Path(__file__).resolve().parents[2]/'src'))
from px4_wall_ceiling_control.ceiling_wall_console.server import main

if __name__ == '__main__':
    main()
