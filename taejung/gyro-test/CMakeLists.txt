cmake_minimum_required(VERSION 3.20)

# project() 앞에서 SDK가 툴체인을 고른다
find_package(PebbleSDK REQUIRED HINTS $ENV{PEBBLE_SDK})

project(gyro-test C)

pebble_app(SOURCES src/c/gyro_test.c)
