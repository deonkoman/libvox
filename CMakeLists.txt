cmake_minimum_required(VERSION 3.15)

project(libvox VERSION 1.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
	add_compile_options(-mavx)
endif()

add_library(libvox STATIC 
	"src/Core.cpp"
	"src/Math.cpp"
)

set_target_properties(libvox PROPERTIES VERSION ${PROJECT_VERSION})
set_target_properties(libvox PROPERTIES PUBLIC_HEADER "include/Vox/Vox.h")

target_include_directories(libvox PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty")
target_include_directories(libvox PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_include_directories(libvox PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
