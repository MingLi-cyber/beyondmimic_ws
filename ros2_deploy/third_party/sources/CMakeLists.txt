cmake_minimum_required(VERSION 3.16)
project(ThirdPartySuperbuild)

include(ExternalProject)

# 路径定义
set(SOURCE_BASE_DIR ${CMAKE_CURRENT_SOURCE_DIR})

# 检测当前架构并选择安装目录
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm|aarch64)")
    set(ARCH "ARM64")
    set(THIRD_PARTY_INSTALL_DIR arm64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|i[3-6]86)")
    set(ARCH "x86")
    set(THIRD_PARTY_INSTALL_DIR x86)
else()
    message(FATAL_ERROR
        "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}. "
        "Expected x86_64/i386-family or arm/aarch64."
    )
endif()

set(INSTALL_BASE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../${THIRD_PARTY_INSTALL_DIR})

# 通用编译选项
set(COMMON_CMAKE_ARGS
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON
)

# ------------------------------------------------------------------------------
# 1. Eigen (3.4.1) - Header only
# ------------------------------------------------------------------------------
ExternalProject_Add(eigen_build
    SOURCE_DIR ${SOURCE_BASE_DIR}/eigen-3.4.1
    CMAKE_ARGS
        ${COMMON_CMAKE_ARGS}
        -DCMAKE_INSTALL_PREFIX=${INSTALL_BASE_DIR}/eigen
        -DBUILD_TESTING=OFF
)

# ------------------------------------------------------------------------------
# 2. yaml-cpp (0.9.0)
# ------------------------------------------------------------------------------
ExternalProject_Add(yaml_cpp_build
    SOURCE_DIR ${SOURCE_BASE_DIR}/yaml-cpp-0.9.0
    CMAKE_ARGS
        ${COMMON_CMAKE_ARGS}
        -DCMAKE_INSTALL_PREFIX=${INSTALL_BASE_DIR}/yaml-cpp
        -DYAML_CPP_BUILD_TESTS=OFF
        -DYAML_CPP_BUILD_TOOLS=OFF
        -DYAML_BUILD_SHARED_LIBS=ON
)

# ------------------------------------------------------------------------------
# 3. MuJoCo (3.2.3)
# ------------------------------------------------------------------------------
ExternalProject_Add(mujoco_build
    SOURCE_DIR ${SOURCE_BASE_DIR}/mujoco-3.2.3
    CMAKE_ARGS
        ${COMMON_CMAKE_ARGS}
        -DCMAKE_INSTALL_PREFIX=${INSTALL_BASE_DIR}/mujoco
        -DMUJOCO_BUILD_TESTS=OFF
        -DMUJOCO_BUILD_EXAMPLES=ON
        -DMUJOCO_SIMULATE_GLFW=ON
)

# ------------------------------------------------------------------------------
# 4. ONNX Runtime (1.24.4)
# ------------------------------------------------------------------------------
ExternalProject_Add(onnxruntime_build
    SOURCE_DIR ${SOURCE_BASE_DIR}/onnxruntime-1.24.4
    SOURCE_SUBDIR cmake
    CMAKE_ARGS
        ${COMMON_CMAKE_ARGS}
        -DCMAKE_INSTALL_PREFIX=${INSTALL_BASE_DIR}/onnxruntime
        -Donnxruntime_BUILD_SHARED_LIB=ON
        -Donnxruntime_BUILD_UNIT_TESTS=OFF
        -Donnxruntime_BUILD_BENCHMARKS=OFF
        -Donnxruntime_RUN_ONNX_TESTS=OFF
)

# ------------------------------------------------------------------------------
# 5. PyTorch / LibTorch (2.7.1)
# ------------------------------------------------------------------------------
ExternalProject_Add(pytorch_build
    SOURCE_DIR ${SOURCE_BASE_DIR}/pytorch-2.7.1
    CMAKE_ARGS
        ${COMMON_CMAKE_ARGS}
        -DCMAKE_INSTALL_PREFIX=${INSTALL_BASE_DIR}/torch
        -DBUILD_PYTHON=OFF
        -DUSE_CUDA=OFF
        -DUSE_MKLDNN=ON
        -DBUILD_TEST=OFF
        -DUSE_FBGEMM=OFF
)

# ------------------------------------------------------------------------------
# 6. Pinocchio (3.9.0)
# ------------------------------------------------------------------------------
ExternalProject_Add(pinocchio_build
    SOURCE_DIR ${SOURCE_BASE_DIR}/pinocchio-3.9.0
    DEPENDS eigen_build
    CMAKE_ARGS
        ${COMMON_CMAKE_ARGS}
        -DCMAKE_INSTALL_PREFIX=${INSTALL_BASE_DIR}/pinocchio
        -DEigen3_DIR=${INSTALL_BASE_DIR}/eigen/share/eigen3/cmake
        -DBUILD_TESTING=OFF
        -DBUILD_EXAMPLES=OFF
        -DBUILD_PYTHON_INTERFACE=OFF
        -DINSTALL_DOCUMENTATION=OFF
        -DBUILD_WITH_URDF_SUPPORT=ON
        -DBUILD_WITH_SDF_SUPPORT=OFF
        -DBUILD_WITH_COLLISION_SUPPORT=OFF
        -DBUILD_WITH_AUTODIFF_SUPPORT=OFF
        -DBUILD_WITH_CASADI_SUPPORT=OFF
        -DBUILD_WITH_CODEGEN_SUPPORT=OFF
        -DBUILD_WITH_OPENMP_SUPPORT=OFF
        -DBUILD_WITH_EXTRA_SUPPORT=OFF
)

# ------------------------------------------------------------------------------
# 7. qpOASES (3.2.2)
# ------------------------------------------------------------------------------
ExternalProject_Add(qpoases_build
    SOURCE_DIR ${SOURCE_BASE_DIR}/qpOASES-3.2.2
    CMAKE_ARGS
        ${COMMON_CMAKE_ARGS}
        -DCMAKE_INSTALL_PREFIX=${INSTALL_BASE_DIR}/qpOASES
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5
        -DBUILD_SHARED_LIBS=ON
        -DQPOASES_BUILD_EXAMPLES=OFF
)

# ------------------------------------------------------------------------------
# 8. Ruckig (v0.17.3)
# ------------------------------------------------------------------------------
ExternalProject_Add(ruckig_build
    SOURCE_DIR ${SOURCE_BASE_DIR}/ruckig-0.17.3
    CMAKE_ARGS
        ${COMMON_CMAKE_ARGS}
        -DCMAKE_INSTALL_PREFIX=${INSTALL_BASE_DIR}/ruckig
        -DBUILD_SHARED_LIBS=ON
        -DBUILD_EXAMPLES=OFF
        -DBUILD_TESTS=OFF
        -DBUILD_BENCHMARK=OFF
        -DBUILD_PYTHON_MODULE=OFF
        -DBUILD_CLOUD_CLIENT=OFF
)

# 提示信息
message(STATUS "Detected Architecture: ${ARCH}")
message(STATUS "Third-party libraries will be installed to: ${INSTALL_BASE_DIR}")
