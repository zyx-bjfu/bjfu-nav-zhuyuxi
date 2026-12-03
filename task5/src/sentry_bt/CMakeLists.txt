cmake_minimum_required(VERSION 3.16)
project(sentry_bt CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(behaviortree_cpp REQUIRED)

add_executable(sentry_bt
  src/main.cpp
  src/sentry_nodes.cpp
)
target_include_directories(sentry_bt PRIVATE include)
target_link_libraries(sentry_bt BT::behaviortree_cpp)
