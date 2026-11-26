cmake_minimum_required(VERSION 3.16)
project(leader_follower CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(MAVSDK REQUIRED)
find_package(Threads REQUIRED)

add_executable(leader_follower leader_follower.cpp)
target_link_libraries(leader_follower MAVSDK::mavsdk Threads::Threads)
target_compile_options(leader_follower PRIVATE -Wall -Wextra -Wpedantic)
