# Cross-compile for 64-bit Windows from Linux with MinGW-w64.

set(CMAKE_SYSTEM_NAME Windows)
set(CMAKE_SYSTEM_PROCESSOR AMD64)

find_program(MINGW_CXX_COMPILER
    NAMES x86_64-w64-mingw32ucrt-g++ x86_64-w64-mingw32-g++
    DOC "MinGW-w64 C++ compiler for x86_64"
    REQUIRED)
get_filename_component(_mingw_cxx "${MINGW_CXX_COMPILER}" NAME)
string(REGEX REPLACE "-g\\+\\+$" "" _triple "${_mingw_cxx}")

set(CMAKE_C_COMPILER   ${_triple}-gcc)
set(CMAKE_CXX_COMPILER ${_triple}-g++)
set(CMAKE_RC_COMPILER  ${_triple}-windres)

# Debian/Ubuntu keep the target tree in /usr/<triple>, Fedora in /usr/<triple>/sys-root/mingw.
foreach (_root "/usr/${_triple}/sys-root/mingw" "/usr/${_triple}")
    if (EXISTS "${_root}/include")
        list(APPEND CMAKE_FIND_ROOT_PATH "${_root}")
        break()
    endif()
endforeach()

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

unset(_root)
unset(_mingw_cxx)
unset(_triple)
