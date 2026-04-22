add_library(eigen INTERFACE)
set_target_properties(
  eigen PROPERTIES INTERFACE_INCLUDE_DIRECTORIES
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/eigen3)
add_library(eigen::Eigen ALIAS eigen)

# install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/eigen3 DESTINATION
# include)
