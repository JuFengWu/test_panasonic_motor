cmake_minimum_required(VERSION 3.0)

# Project Name
set(PROJ_NAME EtherCAT_Test)
project(${PROJ_NAME})

# Binary output path
set(EXECUTABLE_OUTPUT_PATH ${CMAKE_SOURCE_DIR}/bin)

FILE(GLOB HEADER_LIST "${CMAKE_SOURCE_DIR}/src/*.h")
#FILE(GLOB SOURCE_LIST "${CMAKE_SOURCE_DIR}/src/*.cpp")  
FILE(GLOB SOURCE_LIST src/ethercat_manager.cpp src/minas_client.cpp src/minas_app.cpp src/time_stamp.cpp src/main.cpp )


add_executable(${PROJ_NAME} ${SOURCE_LIST} ${HEADER_LIST})


add_executable(test_csp src/test_csp.cpp src/ethercat_manager.cpp src/minas_client.cpp src/minas_app.cpp src/time_stamp.cpp)

add_executable(test_pp src/test_pp.cpp src/ethercat_manager.cpp src/minas_client.cpp src/minas_app.cpp src/time_stamp.cpp)

#Boost
find_package(Boost COMPONENTS thread REQUIRED)
if (Boost_FOUND)
    include_directories(${Boost_INCLUDE_DIRS})
    target_link_libraries(${PROJ_NAME} ${Boost_LIBRARIES})

    include_directories(${Boost_INCLUDE_DIRS})
    target_link_libraries(test_csp ${Boost_LIBRARIES})
    target_link_libraries(test_pp ${Boost_LIBRARIES})
    message("Boost Ready.")
endif()

# SOEM
set(SOEM_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/include")
set(SOEM_LIB "${CMAKE_SOURCE_DIR}/lib/libsoem.a")

set(OS_LIBS pthread rt)

include_directories(${SOEM_INCLUDE_DIR})
target_link_libraries(${PROJ_NAME} ${SOEM_LIB} ${OS_LIBS})
target_link_libraries(test_csp ${SOEM_LIB} ${OS_LIBS})
target_link_libraries(test_pp ${SOEM_LIB} ${OS_LIBS})
message("SOEM Ready.")