add_library(pinocchio_default SHARED IMPORTED GLOBAL)
set_target_properties(
  pinocchio_default
  PROPERTIES IMPORTED_LOCATION
             ${CMAKE_CURRENT_SOURCE_DIR}/lib/libpinocchio_default.so.3.9.0
             INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_library(pinocchio_parsers SHARED IMPORTED GLOBAL)
set_target_properties(
  pinocchio_parsers
  PROPERTIES IMPORTED_LOCATION
             ${CMAKE_CURRENT_SOURCE_DIR}/lib/libpinocchio_parsers.so.3.9.0
             INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pinocchio_parsers INTERFACE pinocchio_default)

add_library(pinocchio_visualizers SHARED IMPORTED GLOBAL)
set_target_properties(
  pinocchio_visualizers
  PROPERTIES IMPORTED_LOCATION
             ${CMAKE_CURRENT_SOURCE_DIR}/lib/libpinocchio_visualizers.so.3.9.0
             INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pinocchio_visualizers INTERFACE pinocchio_default)

add_library(pinocchio INTERFACE IMPORTED GLOBAL)
set_target_properties(
  pinocchio
  PROPERTIES INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(
  pinocchio
  INTERFACE pinocchio_default pinocchio_parsers pinocchio_visualizers)

install(
  FILES ${CMAKE_CURRENT_SOURCE_DIR}/lib/libpinocchio_default.so.3.9.0
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libpinocchio_default.so
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libpinocchio_parsers.so.3.9.0
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libpinocchio_parsers.so
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libpinocchio_visualizers.so.3.9.0
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libpinocchio_visualizers.so
  DESTINATION lib)
