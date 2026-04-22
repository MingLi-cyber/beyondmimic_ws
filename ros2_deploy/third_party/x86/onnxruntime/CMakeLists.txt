add_library(onnxruntime SHARED IMPORTED GLOBAL)
set_target_properties(
  onnxruntime
  PROPERTIES IMPORTED_LOCATION
             ${CMAKE_CURRENT_SOURCE_DIR}/lib/libonnxruntime.so.1.24.4
             INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_library(onnxruntime::onnxruntime ALIAS onnxruntime)

install(
  FILES ${CMAKE_CURRENT_SOURCE_DIR}/lib/libonnxruntime.so.1.24.4
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libonnxruntime.so.1
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libonnxruntime.so
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libonnxruntime_providers_shared.so
  DESTINATION lib)
