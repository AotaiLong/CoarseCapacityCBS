cmake_minimum_required(VERSION 3.10)
project(CoarseCapacityCBS)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

find_package(Boost REQUIRED COMPONENTS program_options)

include_directories(inc)
include_directories(${Boost_INCLUDE_DIRS})

set(SOURCES
    src/Instance.cpp
    src/CapacityConstraintTable.cpp
    src/RegionLoadTable.cpp
    src/CoarseAStar.cpp
    src/CapacityCBS.cpp
    src/driver.cpp
)

add_executable(coarse_cbs ${SOURCES})
target_link_libraries(coarse_cbs ${Boost_LIBRARIES})
