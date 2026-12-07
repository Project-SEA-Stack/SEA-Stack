# Windows build-tree runtime DLL staging (VSG + HDF5).
# Include only under if(WIN32), after find_package(Chrono ...) / add_CHRONO_DLLS_copy_command().
#
# Chrono_parsers.dll imports Chrono_fsi*_vsg.dll -> Chrono_vsg.dll -> vsg-*.dll / vsgImGui.dll /
# vsgXchange.dll at load time even when SEASTACK_ENABLE_VSG is OFF, and run_seastack / the test
# executables import hdf5.dll / hdf5_cpp.dll. add_CHRONO_DLLS_copy_command() only stages Chrono's
# own DLLs, so without this every build-tree run (and every Windows ctest) depends on the user's
# PATH containing the VSG and HDF5 bin directories; when it does not, each launch fails with
# 0xC0000135 and Windows shows a "vsgImGui.dll was not found" dialog per process.
#
# Outputs (parent scope): VSG_DLL_DIR (if derivable), SEASTACK_WINDOWS_RUNTIME_DLLS.
# Provides: seastack_windows_runtime_dlls_postbuild(<target>) -- POST_BUILD copy next to <target>.

set(SEASTACK_WINDOWS_RUNTIME_DLLS "")

# VSG: Chrono sets VSG_DLL_DIR only when its VSG component is requested; otherwise derive it from
# vsg_DIR (vcpkg: <root>/share/vsg; CMake install: <root>/lib/cmake/vsg).
if((NOT DEFINED VSG_DLL_DIR OR VSG_DLL_DIR STREQUAL "") AND DEFINED vsg_DIR AND vsg_DIR)
    get_filename_component(_ssrt_up1 "${vsg_DIR}" DIRECTORY)
    get_filename_component(_ssrt_up1_name "${_ssrt_up1}" NAME)
    if(_ssrt_up1_name STREQUAL "share")
        get_filename_component(_ssrt_root "${_ssrt_up1}" DIRECTORY)
    else()
        get_filename_component(_ssrt_root "${_ssrt_up1}" DIRECTORY)
        get_filename_component(_ssrt_root "${_ssrt_root}" DIRECTORY)
    endif()
    set(VSG_DLL_DIR "${_ssrt_root}/bin")
endif()
if(DEFINED VSG_DLL_DIR AND EXISTS "${VSG_DLL_DIR}")
    file(GLOB _ssrt_vsg "${VSG_DLL_DIR}/*.dll")
    list(FILTER _ssrt_vsg EXCLUDE REGEX "_d\\.dll$")
    list(FILTER _ssrt_vsg EXCLUDE REGEX "(glslangd|glslang-default-resource-limitsd|SPIRVd|SPIRV-Tools-sharedd|SPVRemapperd)\\.dll$")
    list(APPEND SEASTACK_WINDOWS_RUNTIME_DLLS ${_ssrt_vsg})
endif()

# HDF5 (shared) plus the zlib/szip peers that sit next to hdf5.dll in vcpkg layouts.
if(TARGET hdf5::hdf5-shared)
    foreach(_ssrt_tgt hdf5::hdf5-shared hdf5::hdf5_cpp-shared hdf5::hdf5_hl-shared hdf5::hdf5_hl_cpp-shared)
        if(TARGET ${_ssrt_tgt})
            get_target_property(_ssrt_dll ${_ssrt_tgt} IMPORTED_LOCATION_RELEASE)
            if(_ssrt_dll AND EXISTS "${_ssrt_dll}")
                list(APPEND SEASTACK_WINDOWS_RUNTIME_DLLS "${_ssrt_dll}")
            endif()
        endif()
    endforeach()
    get_target_property(_ssrt_h5 hdf5::hdf5-shared IMPORTED_LOCATION_RELEASE)
    if(_ssrt_h5 AND EXISTS "${_ssrt_h5}")
        get_filename_component(_ssrt_h5dir "${_ssrt_h5}" DIRECTORY)
        foreach(_ssrt_peer IN ITEMS zlib1.dll libz.dll szip.dll libaec.dll aec.dll)
            if(EXISTS "${_ssrt_h5dir}/${_ssrt_peer}")
                list(APPEND SEASTACK_WINDOWS_RUNTIME_DLLS "${_ssrt_h5dir}/${_ssrt_peer}")
            endif()
        endforeach()
    endif()
endif()

if(SEASTACK_WINDOWS_RUNTIME_DLLS)
    list(REMOVE_DUPLICATES SEASTACK_WINDOWS_RUNTIME_DLLS)
    list(LENGTH SEASTACK_WINDOWS_RUNTIME_DLLS _ssrt_n)
    message(STATUS "SEA-Stack: staging ${_ssrt_n} VSG/HDF5 runtime DLLs next to build-tree executables")
else()
    message(WARNING "SEA-Stack: no VSG/HDF5 runtime DLLs found to stage; build-tree runs will need them on PATH")
endif()

# Copy the DLLs next to <target> after it links. All SEA-Stack executables and tests share
# CMAKE_RUNTIME_OUTPUT_DIRECTORY_<CONFIG>, so calling this for run_seastack covers ctest too.
# Must be called from the directory that creates <target>.
function(seastack_windows_runtime_dlls_postbuild _target)
    if(NOT WIN32 OR NOT SEASTACK_WINDOWS_RUNTIME_DLLS)
        return()
    endif()
    add_custom_command(TARGET ${_target} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different ${SEASTACK_WINDOWS_RUNTIME_DLLS} "$<TARGET_FILE_DIR:${_target}>"
        COMMENT "Staging VSG/HDF5 runtime DLLs for ${_target}"
        VERBATIM)
endfunction()
