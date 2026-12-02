# HDF5 "tools" target shim for building Project Chrono 10.0.0 (not used by the
# SEA-Stack build itself).
#
# Chrono links hdf5::hdf5_tools-shared (or -static) whenever the HDF5 package
# config provides hdf5::hdf5-shared (or -static). Some HDF5 packages, vcpkg's
# among them, do not export the tools target, and the Chrono configure then
# stops with "target hdf5::hdf5_tools-shared was not found".
#
# Pass this file to the Chrono configure so that it runs right after project():
#   -DCMAKE_PROJECT_INCLUDE=<sea-stack>/cmake/ChronoHdf5ToolsShim.cmake
# scripts/windows/build_chrono.ps1 does this. It defines the missing target as
# an interface to the main HDF5 library; targets that exist are left untouched.

find_package(hdf5 CONFIG QUIET)

foreach(_seastack_hdf5_kind shared static)
    if(TARGET hdf5::hdf5-${_seastack_hdf5_kind}
       AND NOT TARGET hdf5::hdf5_tools-${_seastack_hdf5_kind})
        add_library(hdf5::hdf5_tools-${_seastack_hdf5_kind} INTERFACE IMPORTED GLOBAL)
        set_target_properties(hdf5::hdf5_tools-${_seastack_hdf5_kind} PROPERTIES
            INTERFACE_LINK_LIBRARIES hdf5::hdf5-${_seastack_hdf5_kind})
        message(STATUS "ChronoHdf5ToolsShim: defined hdf5::hdf5_tools-${_seastack_hdf5_kind}")
    endif()
endforeach()
unset(_seastack_hdf5_kind)
