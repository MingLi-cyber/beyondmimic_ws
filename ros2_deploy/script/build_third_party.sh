#!/bin/bash

# Exit on error
set -e

# Get the directory of the script
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
WORKSPACE_ROOT="$( cd "$SCRIPT_DIR/.." && pwd )"

# Define paths
SOURCE_DIR="$WORKSPACE_ROOT/third_party/sources"
BUILD_DIR="$WORKSPACE_ROOT/third_party/build"
INSTALL_DIR="$WORKSPACE_ROOT/third_party/x86"

echo "=== DexForce Third-Party Build Script ==="
echo "Workspace Root: $WORKSPACE_ROOT"
echo "Source Directory: $SOURCE_DIR"
echo "Build Directory: $BUILD_DIR"
echo "Install Directory: $INSTALL_DIR"
echo "========================================="

# Create build directory if it doesn't exist
mkdir -p "$BUILD_DIR"

# Configure
echo "Configuring with CMake..."
cmake -S "$SOURCE_DIR" -B "$BUILD_DIR"

# Build and Install
echo "Building and installing dependencies..."
cmake --build "$BUILD_DIR" -j16

echo "========================================="
echo "Third-party dependencies built successfully!"
echo "Installed to: $INSTALL_DIR"
