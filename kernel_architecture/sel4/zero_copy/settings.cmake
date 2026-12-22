#
# Copyright 2019, Data61, CSIRO (ABN 41 687 119 230)
#
# SPDX-License-Identifier: BSD-2-Clause
#
# Derived from seL4test projects/sel4test/settings.cmake at
# 60b7b47ee0a67f56e15951735a6aa9d270d47f55.
#

cmake_minimum_required(VERSION 3.16.0)

# Staged at <workspace>/projects/zero_copy inside a pinned seL4test tree.
set(project_dir "${CMAKE_CURRENT_LIST_DIR}/../..")
file(GLOB project_modules ${project_dir}/projects/*)
set(ZC_KERNEL_DIR "${project_dir}/kernel" CACHE PATH "The seL4 kernel's source tree")
list(APPEND CMAKE_MODULE_PATH ${ZC_KERNEL_DIR} ${project_dir}/tools/seL4/cmake-tool/helpers/
     ${project_dir}/tools/seL4/elfloader-tool/ ${project_modules})
set(OPENSBI_PATH "${project_dir}/tools/opensbi" CACHE STRING "OpenSBI Folder location")
set(SEL4_CONFIG_DEFAULT_ADVANCED ON)
include(application_settings)

# qemu-riscv-virt (the default) runs in simulation and counts kernel entries;
# imx8mp-evk, for the RSB-3720, runs a release kernel and times handoffs.
set(PLATFORM "qemu-riscv-virt" CACHE STRING "")
if(PLATFORM STREQUAL "qemu-riscv-virt")
    set(RISCV64 ON CACHE BOOL "")
else()
    set(AARCH64 ON CACHE BOOL "")
endif()
correct_platform_strings()

find_package(seL4 REQUIRED)
sel4_configure_platform_settings()

# Step 5, the take-back across cores, comes with the second core. On one core it can be asked
# for, to have the same measurement there.
set(ZC_CORES 1 CACHE STRING "Cores the kernel boots")
option(ZC_TAKE_BACK "Build step 5" OFF)
if(ZC_CORES GREATER 1)
    set(ZC_TAKE_BACK ON CACHE BOOL "" FORCE)
endif()
set(KernelMaxNumNodes ${ZC_CORES} CACHE STRING "" FORCE)
if(ZC_TAKE_BACK)
    # Step 5 has a client on every core, and loading each one takes slots.
    set(KernelRootCNodeSizeBits 14 CACHE STRING "" FORCE)
endif()
set(KernelIsMCS OFF CACHE BOOL "" FORCE)
if(PLATFORM STREQUAL "qemu-riscv-virt")
    set(SIMULATION ON CACHE BOOL "" FORCE)
    ApplyCommonSimulationSettings(${KernelSel4Arch})
    ApplyCommonReleaseVerificationSettings(FALSE FALSE)
    # Step 3 counts handoff costs from the kernel's log of its own entries.
    set(KernelBenchmarks "track_kernel_entries" CACHE STRING "" FORCE)
else()
    # Step 3 times handoffs: a release kernel without assertions that still
    # prints, and user access to the generic timer's virtual counter.
    ApplyCommonReleaseVerificationSettings(TRUE FALSE)
    set(KernelPrinting ON CACHE BOOL "" FORCE)
    set(KernelArmExportVCNTUser ON CACHE BOOL "" FORCE)
    set(KernelBenchmarks "none" CACHE STRING "" FORCE)
endif()
