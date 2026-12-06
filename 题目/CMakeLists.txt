cmake_minimum_required(VERSION 4.0.0)
project(opencv VERSION 0.1.0 LANGUAGES C CXX)

add_executable(opencv main.cpp armor.cpp cal.cpp)

set(OpenCV_DIR "D:/opencv/opencv/mingw64_build/install")
include(CTest)
enable_testing()
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})
target_link_libraries(opencv ${OpenCV_LIBS})

set(CPACK_PROJECT_NAME ${PROJECT_NAME})
set(CPACK_PROJECT_VERSION ${PROJECT_VERSION})
include(CPack)
