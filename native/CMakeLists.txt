cmake_minimum_required(VERSION 3.22)
project(GarnetPhysics LANGUAGES C)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(BUILD_SHARED_LIBS OFF)
if(MSVC)
    # Crystal links with the dynamic CRT, and src/garnet-physics.cr expects
    # build/garnet-physics.lib and build/box2d.lib whatever configuration the
    # Visual Studio generator builds (it otherwise nests them in <Config>/).
    set(CMAKE_MSVC_RUNTIME_LIBRARY MultiThreadedDLL)
    foreach(config IN ITEMS "" _DEBUG _RELEASE _RELWITHDEBINFO _MINSIZEREL)
        set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY${config} ${CMAKE_BINARY_DIR})
    endforeach()
endif()
add_subdirectory(vendor/box2d)
add_library(garnet-physics STATIC bridge.c)
target_link_libraries(garnet-physics PRIVATE box2d)
