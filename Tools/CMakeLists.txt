cmake_minimum_required(VERSION 3.8)
project(GanerateProjection)

set(CMAKE_CXX_STANDARD 17)

find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(include)

include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(prog src/main.cpp src/csvcreate.cpp)


target_link_libraries (prog ${PCL_LIBRARIES})
target_link_libraries(prog ${OpenCV_LIBS})