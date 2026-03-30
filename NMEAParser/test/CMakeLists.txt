cmake_minimum_required(VERSION 3.16)

project(NMEAParserTest)

include_directories(../include)

set(SRC_FILES
        ../NMEAParser.cpp
        NMEAParserTest.cpp
)

add_executable(NMEAParserTest ${SRC_FILES})
