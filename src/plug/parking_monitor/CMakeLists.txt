cmake_minimum_required(VERSION 3.0.2)
project(parking_monitor)
find_package(catkin REQUIRED)
# 本机pip的distutils替代实现不支持Debian专有的--install-layout。
# 仅对此包显式指定catkin的Python目录，兼容两种distutils且不改全局环境。
set(SETUPTOOLS_ARG_EXTRA "--install-lib=${CMAKE_INSTALL_PREFIX}/${PYTHON_INSTALL_DIR}")
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/parking_dashboard.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_model.py)
endif()
