set(ENGINEAI_ROBOTICS_CRASHPAD_ROOT "${ENGINEAI_ROBOTICS_THIRD_PARTY}")
set(ENGINEAI_ROBOTICS_CRASHPAD_HEADER "${ENGINEAI_ROBOTICS_CRASHPAD_ROOT}/include/crashpad/client/crashpad_client.h")
set(ENGINEAI_ROBOTICS_CRASHPAD_LIB "${ENGINEAI_ROBOTICS_CRASHPAD_ROOT}/lib/libclient.a")
message(STATUS "Calculated Crashpad third-party path: ${ENGINEAI_ROBOTICS_CRASHPAD_ROOT}")

add_library(crashpad_client INTERFACE)

if(EXISTS "${ENGINEAI_ROBOTICS_CRASHPAD_HEADER}" AND EXISTS "${ENGINEAI_ROBOTICS_CRASHPAD_LIB}")
    message(STATUS "Crashpad enabled")
    target_include_directories(crashpad_client INTERFACE
        "${ENGINEAI_ROBOTICS_CRASHPAD_ROOT}/include/crashpad/"
        "${ENGINEAI_ROBOTICS_CRASHPAD_ROOT}/include/crashpad/client/"
        "${ENGINEAI_ROBOTICS_CRASHPAD_ROOT}/include/crashpad/util/"
        "${ENGINEAI_ROBOTICS_CRASHPAD_ROOT}/include/crashpad/snapshot/"
        "${ENGINEAI_ROBOTICS_CRASHPAD_ROOT}/include/crashpad/third_party/mini_chromium/"
    )

    target_link_libraries(crashpad_client INTERFACE
        "${ENGINEAI_ROBOTICS_CRASHPAD_LIB}"
    )
    target_compile_definitions(crashpad_client INTERFACE ENGINEAI_ROBOTICS_WITH_CRASHPAD=1)
else()
    message(WARNING
        "Crashpad assets not found under ${ENGINEAI_ROBOTICS_CRASHPAD_ROOT}. "
        "src_executor will be built without crash dump support."
    )
    target_compile_definitions(crashpad_client INTERFACE ENGINEAI_ROBOTICS_WITH_CRASHPAD=0)
endif()
