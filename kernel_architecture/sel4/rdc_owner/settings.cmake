#
# Copyright 2019, Data61, CSIRO (ABN 41 687 119 230)
#
# SPDX-License-Identifier: BSD-2-Clause
#
# Derived from seL4test projects/sel4test/settings.cmake at
# 60b7b47ee0a67f56e15951735a6aa9d270d47f55.
#

cmake_minimum_required(VERSION 3.16.0)

# Staged at <workspace>/projects/rdc_owner inside a pinned seL4test tree.
set(project_dir "${CMAKE_CURRENT_LIST_DIR}/../..")
file(GLOB project_modules ${project_dir}/projects/*)
list(APPEND CMAKE_MODULE_PATH ${project_dir}/kernel ${project_dir}/tools/seL4/cmake-tool/helpers/
     ${project_dir}/tools/seL4/elfloader-tool/ ${project_modules})
set(SEL4_CONFIG_DEFAULT_ADVANCED ON)
include(application_settings)

set(PLATFORM "imx8mp-evk" CACHE STRING "")
set(AARCH64 ON CACHE BOOL "")
correct_platform_strings()

find_package(seL4 REQUIRED)
sel4_configure_platform_settings()

# A release kernel that still prints, and user access to the generic timer's
# virtual counter.
set(KernelMaxNumNodes 1 CACHE STRING "" FORCE)
set(KernelIsMCS OFF CACHE BOOL "" FORCE)
ApplyCommonReleaseVerificationSettings(TRUE FALSE)
set(KernelPrinting ON CACHE BOOL "" FORCE)
set(KernelArmExportVCNTUser ON CACHE BOOL "" FORCE)

option(RDC_WATCH "Build the measurement of transfers in progress instead of the checks" OFF)
