cmake_minimum_required(VERSION 3.10)
project(Godot_Haptic_Plugin VERSION 1.0)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN 1)

# Ensure we are targeting the M3 ARM architecture
if(APPLE)
    set(CMAKE_OSX_ARCHITECTURES "arm64")
endif()

# 1. Define the Plugin Library
add_library(Godot_Haptic_Plugin SHARED ${PROJECT_SOURCE_DIR}/src/HapticsPlugin.cpp)

# 2. Include Directories
target_include_directories(Godot_Haptic_Plugin PRIVATE
   ${PROJECT_SOURCE_DIR}/src
   ${PROJECT_SOURCE_DIR}/include/glm-0.9.9.0
   ${PROJECT_SOURCE_DIR}/include/Eigen
   ${PROJECT_SOURCE_DIR}/include/CHAI3D
)

# 3. Link CHAI3D and its macOS Dependencies
# Note: On macOS, libchai3d.a requires these system frameworks to function.
target_link_libraries(Godot_Haptic_Plugin PRIVATE
   ${PROJECT_SOURCE_DIR}/lib/libchai3d.a
   ${PROJECT_SOURCE_DIR}/lib/libdhd.a
   ${PROJECT_SOURCE_DIR}/lib/libdrd.a
   "-framework OpenGL"
   "-framework IOKit"
   "-framework CoreFoundation"
   "-framework Cocoa"
   "-framework GLUT"
)

# 4. Test Executable
add_executable(Test_Haptics_Plugin ${PROJECT_SOURCE_DIR}/test/TestHapticPlugin.cpp)
target_link_libraries(Test_Haptics_Plugin PRIVATE Godot_Haptic_Plugin)