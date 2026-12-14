cmake_minimum_required(VERSION 3.16)
project(MazeStudio LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(WIN32)
    # Windows: полноценное графическое приложение без сторонних библиотек.
    add_executable(MazeStudio WIN32 main.cpp)
    target_compile_definitions(MazeStudio PRIVATE UNICODE _UNICODE)
    target_link_libraries(MazeStudio PRIVATE user32 gdi32)
    if(MSVC)
        target_compile_options(MazeStudio PRIVATE /W4 /utf-8)
    else()
        target_compile_options(MazeStudio PRIVATE -Wall -Wextra -Wpedantic -finput-charset=UTF-8 -fexec-charset=UTF-8)
        target_link_options(MazeStudio PRIVATE -municode -mwindows)
    endif()
else()
    # Linux/macOS: консольная версия с теми же алгоритмами.
    add_executable(maze_generator main.cpp)
    if(NOT MSVC)
        target_compile_options(maze_generator PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()


include(CTest)
if(BUILD_TESTING AND NOT WIN32)
    add_executable(maze_tests tests/maze_tests.cpp)
    target_compile_options(maze_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME maze_algorithm_tests COMMAND maze_tests)
endif()
