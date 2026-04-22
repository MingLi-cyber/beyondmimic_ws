add_library(ruckig SHARED IMPORTED GLOBAL)
set_target_properties(
  ruckig
  PROPERTIES IMPORTED_LOCATION ${CMAKE_CURRENT_SOURCE_DIR}/lib/libruckig.so
             INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_library(ruckig::ruckig ALIAS ruckig)

install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/lib/libruckig.so DESTINATION lib)
