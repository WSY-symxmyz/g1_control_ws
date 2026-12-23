cmake_minimum_required(VERSION 3.8)
project(g1_changer_description)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY meshes urdf launch config DESTINATION share/${PROJECT_NAME}
        PATTERN "__pycache__" EXCLUDE)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(FILES scripts/models.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/dynamics scripts/view scripts/preview_states scripts/gazebo_world
        DESTINATION lib/${PROJECT_NAME})
ament_package()
