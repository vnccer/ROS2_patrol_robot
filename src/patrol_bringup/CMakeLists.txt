cmake_minimum_required(VERSION 3.8)
project(patrol_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config maps urdf rviz worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)
# 增量重编时清理 install 中已从源码目录移除的旧文件、死软链和空目录
install(CODE "
  execute_process(
    COMMAND python3 -c \"import os, pathlib, sys
src_root, dst_root = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
for d in ('launch', 'config', 'maps', 'urdf', 'rviz', 'worlds'):
    src_d, dst_d = src_root / d, dst_root / d
    if not dst_d.exists():
        continue
    for root, dirs, files in os.walk(dst_d, topdown=False):
        r = pathlib.Path(root)
        for name in files:
            p = r / name
            if not (src_d / p.relative_to(dst_d)).exists():
                p.unlink()
        if r != dst_d and not any(r.iterdir()):
            r.rmdir()
\" \"${CMAKE_CURRENT_SOURCE_DIR}\" \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}\"
  )
")
ament_package()
