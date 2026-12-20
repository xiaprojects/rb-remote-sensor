# RB-11 remote sensor. Build through BuildMachine.sh, or by hand:
#   idf.py -B build/<template> -DSDKCONFIG=build/<template>/sdkconfig \
#          -DIDF_TARGET=esp32c3 -DRS_TEMPLATE=<template> build
cmake_minimum_required(VERSION 3.16)
set(COMPONENTS main) # main and what it requires, nothing else
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(rb_remote_sensor)
