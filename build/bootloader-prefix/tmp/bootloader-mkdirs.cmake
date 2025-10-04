# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/biofuel/esp/esp-idf/components/bootloader/subproject"
  "/home/biofuel/biofuel-FTK/build/bootloader"
  "/home/biofuel/biofuel-FTK/build/bootloader-prefix"
  "/home/biofuel/biofuel-FTK/build/bootloader-prefix/tmp"
  "/home/biofuel/biofuel-FTK/build/bootloader-prefix/src/bootloader-stamp"
  "/home/biofuel/biofuel-FTK/build/bootloader-prefix/src"
  "/home/biofuel/biofuel-FTK/build/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/biofuel/biofuel-FTK/build/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
