cmake_minimum_required(VERSION 3.10)
project(cppado)

# find_package(Boost REQUIRED)

set(CMAKE_CXX_FLAGS "-std=c++11 ${CMAKE_CXX_FLAGS}")

file(GLOB_RECURSE ALL_HDRS "include/*.hpp")
file(GLOB_RECURSE ALL_SRCS "source/*.cpp")

file(GLOB_RECURSE LKH_HDRS "LKH3/SRC/INCLUDE/*.h" "LKH3/SRC/INCLUDE/*.hpp")
file(GLOB_RECURSE LKH_SRCS "LKH3/SRC/*.c" "LKH3/SRC/*.cpp")

include_directories(DIRECTORY
  include/${PROJECT_NAME}
  include
	LKH3/SRC/INCLUDE
)

add_library(${PROJECT_NAME} SHARED
  ${ALL_SRCS}
	${LKH_SRCS}
)

set(prog_cpp_dir "program/")
set(prog_cpp_files "")
file(GLOB_RECURSE prog_cpp_files "${prog_cpp_dir}/*.cpp")
foreach(prog_cpp_file ${prog_cpp_files})
  get_filename_component(prog_cpp_name ${prog_cpp_file} NAME_WE)
  ADD_EXECUTABLE(${prog_cpp_name} ${prog_cpp_dir}/${prog_cpp_name}.cpp)
  TARGET_LINK_LIBRARIES(${prog_cpp_name}
    ${PROJECT_NAME}
  )
endforeach(prog_cpp_file ${prog_cpp_files})
