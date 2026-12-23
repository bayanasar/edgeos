#
# Copyright 2019, Data61, CSIRO (ABN 41 687 119 230)
#
# SPDX-License-Identifier: BSD-2-Clause
#
# Derived from seL4test projects/sel4test/CMakeLists.txt and
# apps/sel4test-driver/CMakeLists.txt at
# 60b7b47ee0a67f56e15951735a6aa9d270d47f55.
#

cmake_minimum_required(VERSION 3.16.0)

include(settings.cmake)

project(rdc_owner_image C ASM)

find_package(seL4 REQUIRED)
find_package(elfloader-tool REQUIRED)
find_package(musllibc REQUIRED)
find_package(util_libs REQUIRED)
find_package(seL4_libs REQUIRED)

sel4_import_kernel()
ApplyData61ElfLoaderSettings(${KernelPlatform} ${KernelSel4Arch})
elfloader_import_project()

musllibc_setup_build_environment_with_sel4runtime()
sel4_import_libsel4()
util_libs_import_libraries()
sel4_libs_import_libraries()

add_compile_options(-Wall -Werror)

# The owner and the untrusted driver run in address spaces of their own; the
# root task loads them from a CPIO archive linked into its image.
add_executable(rdc_owner EXCLUDE_FROM_ALL src/owner.c src/rdc.c)
add_executable(rdc_driver EXCLUDE_FROM_ALL src/driver.c)
foreach(process rdc_owner rdc_driver)
    target_link_libraries(${process} PUBLIC sel4_autoconf muslc sel4 sel4runtime sel4muslcsys utils)
endforeach()

include(cpio)
MakeCPIO(archive.o "$<TARGET_FILE:rdc_owner>;$<TARGET_FILE:rdc_driver>")

add_executable(rdc_root src/main.c archive.o)
if(RDC_WATCH)
    target_sources(rdc_owner PRIVATE src/watch.c)
    target_compile_definitions(rdc_owner PRIVATE RDC_WATCH)
    target_sources(rdc_root PRIVATE src/inflight.c)
    target_compile_definitions(rdc_root PRIVATE RDC_WATCH)
else()
    target_sources(rdc_root PRIVATE src/checks.c)
endif()
target_compile_definitions(rdc_root PRIVATE RDC_PLATFORM="${PLATFORM}")
target_link_libraries(
    rdc_root
    PUBLIC
        sel4_autoconf
        muslc
        sel4
        sel4runtime
        sel4allocman
        sel4vka
        sel4vspace
        sel4utils
        sel4simple
        sel4simple-default
        sel4platsupport
        sel4muslcsys
        platsupport
        utils
)

include(rootserver)
DeclareRootserver(rdc_root)
