cmake_minimum_required(VERSION 3.8)
project(wh_world NONE)
find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Generate the world SDF from the layout at build time.
set(WORLD ${CMAKE_CURRENT_BINARY_DIR}/warehouse.sdf)
add_custom_command(
  OUTPUT ${WORLD}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_world.py
          ${CMAKE_CURRENT_SOURCE_DIR}/config/layout.yaml ${WORLD}
  DEPENDS scripts/make_world.py config/layout.yaml)
add_custom_target(world ALL DEPENDS ${WORLD})

install(FILES ${WORLD} DESTINATION share/${PROJECT_NAME}/worlds)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/make_world.py DESTINATION lib/${PROJECT_NAME})
ament_package()
