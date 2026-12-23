cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME project)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
    Core/Inc/drv8334.h
    Core/Src/mc_basic.c
    Core/Inc/mc_basic.h
    Core/Src/encoder.c
    Core/Inc/encoder.h)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# ---------------------------------------------------------------------------
# 自动收集用户源码
#   Core/Src 下所有 *.c 里，扣掉已经由 CubeMX 加进目标的那些，剩下的全部加入。
#   以后新建 .c/.h 放在 Core/Src、Core/Inc 里就不用再改这个文件了。
#   CONFIGURE_DEPENDS 让文件增删后下一次 build 自动重新 configure。
# ---------------------------------------------------------------------------
# 收集所有已经由 CubeMX 编译的源文件（主目标 + 两个 OBJECT 库），用来去重
set(_known_sources "")
foreach(_tgt ${CMAKE_PROJECT_NAME} STM32_Drivers USB_Device_Library)
    if(TARGET ${_tgt})
        get_target_property(_tgt_sources ${_tgt} SOURCES)
        if(_tgt_sources)
            foreach(_s ${_tgt_sources})
                get_filename_component(_s_abs "${_s}" ABSOLUTE)
                list(APPEND _known_sources "${_s_abs}")
            endforeach()
        endif()
    endif()
endforeach()

file(GLOB _core_srcs CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/*.c)

set(_user_sources "")
foreach(_src ${_core_srcs})
    get_filename_component(_src_abs "${_src}" ABSOLUTE)
    list(FIND _known_sources "${_src_abs}" _idx)
    if(_idx EQUAL -1)
        list(APPEND _user_sources "${_src_abs}")
    endif()
endforeach()

if(_user_sources)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${_user_sources})
    list(LENGTH _user_sources _user_count)
    string(REPLACE ";" "\n    " _user_list "${_user_sources}")
    message(STATUS "自动加入用户源码 (${_user_count}):\n    ${_user_list}")
endif()

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
