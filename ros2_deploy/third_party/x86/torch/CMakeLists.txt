# c10
add_library(c10 SHARED IMPORTED GLOBAL)
set_target_properties(
  c10
  PROPERTIES IMPORTED_LOCATION ${CMAKE_CURRENT_SOURCE_DIR}/lib/libc10.so
             INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include)

# torch_cpu
add_library(torch_cpu SHARED IMPORTED GLOBAL)
set_target_properties(
  torch_cpu
  PROPERTIES IMPORTED_LOCATION ${CMAKE_CURRENT_SOURCE_DIR}/lib/libtorch_cpu.so
             INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(torch_cpu INTERFACE c10)

# torch
add_library(torch SHARED IMPORTED GLOBAL)
set_target_properties(
  torch
  PROPERTIES IMPORTED_LOCATION ${CMAKE_CURRENT_SOURCE_DIR}/lib/libtorch.so
             INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(torch INTERFACE torch_cpu)

add_library(torch::torch ALIAS torch)

install(
  FILES ${CMAKE_CURRENT_SOURCE_DIR}/lib/libc10.so
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libtorch_cpu.so
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libtorch.so
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libtorch_global_deps.so DESTINATION lib)
