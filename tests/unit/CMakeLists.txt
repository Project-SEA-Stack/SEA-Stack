# Unit tests — standalone executables (most need no repo data files).
# HydroIO tests require HDF5; test_h5_reader_simulation_params reads data/demos/run_seastack/.../*.h5.

function(build_unit_test TEST_NAME)
    set(TEST_SRC ${TEST_NAME}.cpp)
    add_executable(${TEST_NAME} ${TEST_SRC})
    target_compile_features(${TEST_NAME} PRIVATE cxx_std_17)
    seastack_apply_compile_settings(${TEST_NAME})
    add_test(
        NAME ${TEST_NAME}
        WORKING_DIRECTORY "$<TARGET_FILE_DIR:${TEST_NAME}>"
        COMMAND $<TARGET_FILE:${TEST_NAME}>
    )
    set_tests_properties(${TEST_NAME} PROPERTIES LABELS "unit" COST 1)
    # On Windows, prepend DLL search paths so Chrono/HDF5 DLLs are found (same as legacy project)
    seastack_prepend_test_dll_path(${TEST_NAME})
endfunction()

# Windows: an unactivated conda interpreter cannot load numpy/h5py DLLs unless
# its root, Library/bin and DLLs folders are on PATH (what `conda activate`
# adds). Prepend them for Python tests, as the comparison tests do.
function(seastack_python_interpreter_dll_path TEST_NAME)
    if(NOT CMAKE_SYSTEM_NAME STREQUAL "Windows" OR CMAKE_VERSION VERSION_LESS "3.22")
        return()
    endif()
    get_filename_component(_py_root "${Python3_EXECUTABLE}" DIRECTORY)
    set_property(TEST ${TEST_NAME} APPEND PROPERTY ENVIRONMENT_MODIFICATION
        "PATH=path_list_prepend:${_py_root}/DLLs"
        "PATH=path_list_prepend:${_py_root}/Library/bin"
        "PATH=path_list_prepend:${_py_root}")
endfunction()

# Comparison contract of the test harness (tests/utilities/comparison_verdict.py
# and the four comparison families), with negative controls on synthetic data.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_FOUND)
    add_test(NAME test_comparison_contract
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_SOURCE_DIR}/tests/regression/utilities/test_comparison_contract.py")
    set_tests_properties(test_comparison_contract PROPERTIES
        LABELS "unit;chrono-free"
        SKIP_RETURN_CODE 77  # numpy or matplotlib missing
        ENVIRONMENT "MPLBACKEND=Agg")
    seastack_python_interpreter_dll_path(test_comparison_contract)
else()
    message(WARNING "Python 3 not found: test_comparison_contract is not registered")
endif()

# Radiation state-space tests (Chrono-free, HDF5-free)
# These need access to private headers in libs/hydro/src
build_unit_test(test_radiation_ss_model)
target_link_libraries(test_radiation_ss_model PRIVATE SEAStack::Hydro)
target_include_directories(test_radiation_ss_model PRIVATE
    "${CMAKE_SOURCE_DIR}/libs/hydro/src"
)
set_tests_properties(test_radiation_ss_model PROPERTIES LABELS "unit;chrono-free")

build_unit_test(test_radiation_ss_fitter)
target_link_libraries(test_radiation_ss_fitter PRIVATE SEAStack::Hydro)
target_include_directories(test_radiation_ss_fitter PRIVATE
    "${CMAKE_SOURCE_DIR}/libs/hydro/src"
)
set_tests_properties(test_radiation_ss_fitter PROPERTIES LABELS "unit;chrono-free")

# Directional waves test (requires HDF5 via HydroIO, but no Chrono)
if(TARGET seastack_hydro_io)
    build_unit_test(test_directional_waves)
    target_link_libraries(test_directional_waves PRIVATE SEAStack::HydroIO)
    set_tests_properties(test_directional_waves PROPERTIES LABELS "unit;chrono-free")

    # BEMIO string scalar water_depth (rm3) + float scalar (wigley) — needs repo data files
    set(_seastack_test_rm3_h5 "${CMAKE_SOURCE_DIR}/data/demos/run_seastack/rm3/assets/hydroData/rm3.h5")
    set(_seastack_test_wigley_h5
        "${CMAKE_SOURCE_DIR}/data/demos/run_seastack/wigley/assets/hydroData/wigley_directional.h5")
    build_unit_test(test_h5_reader_simulation_params)
    target_link_libraries(test_h5_reader_simulation_params PRIVATE SEAStack::HydroIO)
    target_compile_definitions(test_h5_reader_simulation_params PRIVATE
        "SEASTACK_TEST_RM3_H5_FILE=\"${_seastack_test_rm3_h5}\""
        "SEASTACK_TEST_WIGLEY_H5_FILE=\"${_seastack_test_wigley_h5}\"")
    set_tests_properties(test_h5_reader_simulation_params PROPERTIES LABELS "unit;chrono-free")
    # Malformed and equivalent BEM fixtures are generated with h5py and read by
    # the production reader above. A missing h5py fails the test explicitly.
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_FOUND)
        add_test(NAME test_bem_reader_inputs
            COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test_bem_reader_inputs.py"
                $<TARGET_FILE:test_h5_reader_simulation_params>)
        set_tests_properties(test_bem_reader_inputs PROPERTIES LABELS "unit;chrono-free")
        seastack_python_interpreter_dll_path(test_bem_reader_inputs)
    else()
        message(WARNING "Python 3 not found: test_bem_reader_inputs is not registered")
    endif()

    # Excitation phase convention: shipped BEM files are exp(+i*omega*t); a
    # conjugated copy (made with h5py) is flagged and stops Build().
    build_unit_test(test_excitation_phase_convention)
    target_link_libraries(test_excitation_phase_convention PRIVATE SEAStack::HydroIO)
    target_compile_definitions(test_excitation_phase_convention PRIVATE "SEASTACK_SOURCE_DIR=\"${CMAKE_SOURCE_DIR}\"")
    set_tests_properties(test_excitation_phase_convention PROPERTIES LABELS "unit;chrono-free")
    if(Python3_FOUND)
        add_test(NAME test_excitation_phase_check
            COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/python/test_excitation_phase_check.py"
                $<TARGET_FILE:test_excitation_phase_convention>)
        # Exit code 77 = no h5py.
        set_tests_properties(test_excitation_phase_check PROPERTIES
            LABELS "unit;chrono-free" COST 2 SKIP_RETURN_CODE 77)
        seastack_python_interpreter_dll_path(test_excitation_phase_check)
    else()
        message(WARNING "Python 3 not found: test_excitation_phase_check is not registered")
    endif()

    # IRF excitation frees component sets its kernel can no longer reach
    build_unit_test(test_irf_layer_release)
    target_link_libraries(test_irf_layer_release PRIVATE SEAStack::HydroIO)
    target_compile_definitions(test_irf_layer_release PRIVATE "SEASTACK_SOURCE_DIR=\"${CMAKE_SOURCE_DIR}\"")
    set_tests_properties(test_irf_layer_release PROPERTIES LABELS "unit;chrono-free")

    build_unit_test(test_rm3_wave_yaml_depth_precedence)
    target_link_libraries(test_rm3_wave_yaml_depth_precedence PRIVATE SEAStack::HydroIO)
    target_compile_definitions(test_rm3_wave_yaml_depth_precedence PRIVATE
        "SEASTACK_TEST_RM3_H5_FILE=\"${_seastack_test_rm3_h5}\"")
    set_tests_properties(test_rm3_wave_yaml_depth_precedence PROPERTIES LABELS "unit;chrono-free")

    # Nonlinear Froude-Krylov builder wiring: per-body toggle and build-time errors
    build_unit_test(test_nonlinear_froude_krylov_builder)
    target_link_libraries(test_nonlinear_froude_krylov_builder PRIVATE SEAStack::HydroIO)
    target_compile_definitions(test_nonlinear_froude_krylov_builder PRIVATE
        "SEASTACK_TEST_RM3_H5_FILE=\"${_seastack_test_rm3_h5}\""
        "SEASTACK_TEST_RM3_FLOAT_OBJ=\"${CMAKE_SOURCE_DIR}/data/demos/run_seastack/rm3/assets/geometry/float.obj\"")
    set_tests_properties(test_nonlinear_froude_krylov_builder PROPERTIES LABELS "unit;chrono-free")

    # State-space radiation fit reporting and r2_threshold validation (RM3 data)
    build_unit_test(test_radiation_ss_reporting)
    target_link_libraries(test_radiation_ss_reporting PRIVATE SEAStack::HydroIO SEAStack::Infra)
    target_compile_definitions(test_radiation_ss_reporting PRIVATE
        "SEASTACK_TEST_RM3_H5_FILE=\"${_seastack_test_rm3_h5}\""
        "SEASTACK_TEST_SPHERE_H5_FILE=\"${CMAKE_SOURCE_DIR}/data/demos/run_seastack/iea_sphere/assets/hydroData/sphere.h5\"")
    set_tests_properties(test_radiation_ss_reporting PROPERTIES LABELS "unit;chrono-free")

    # RadiationComponent on the bundled sphere and RM3 kernels against a direct sum
    build_unit_test(test_radiation_component)
    target_link_libraries(test_radiation_component PRIVATE SEAStack::HydroIO)
    target_compile_definitions(test_radiation_component PRIVATE
        "SEASTACK_TEST_RM3_H5_FILE=\"${_seastack_test_rm3_h5}\""
        "SEASTACK_TEST_SPHERE_H5_FILE=\"${CMAKE_SOURCE_DIR}/data/demos/run_seastack/iea_sphere/assets/hydroData/sphere.h5\"")
    set_tests_properties(test_radiation_component PROPERTIES LABELS "unit;chrono-free")

    # ExcitationIrfComponent (closed form and ramp correction) against a direct sum, RM3 and OSWEC data
    build_unit_test(test_excitation_irf_closed_form)
    target_link_libraries(test_excitation_irf_closed_form PRIVATE SEAStack::HydroIO)
    target_compile_definitions(test_excitation_irf_closed_form PRIVATE
        "SEASTACK_TEST_RM3_H5_FILE=\"${_seastack_test_rm3_h5}\""
        "SEASTACK_TEST_OSWEC_H5_FILE=\"${CMAKE_SOURCE_DIR}/data/demos/run_seastack/oswec/assets/hydroData/oswec.h5\"")
    set_tests_properties(test_excitation_irf_closed_form PROPERTIES LABELS "unit;chrono-free")
else()
    message(STATUS "Skipping test_directional_waves (requires SEASTACK_ENABLE_HYDRO_IO)")
endif()

# SHA-256 used for results-file provenance digests (Chrono-free, HDF5-free)
build_unit_test(test_sha256)
target_link_libraries(test_sha256 PRIVATE SEAStack::Infra)
set_tests_properties(test_sha256 PROPERTIES LABELS "unit;chrono-free")

# YAML parser tests (Chrono-free, HDF5-free)
build_unit_test(test_yaml_parser)
target_link_libraries(test_yaml_parser PRIVATE SEAStack::Hydro)
target_compile_definitions(test_yaml_parser PRIVATE "SEASTACK_TEST_DATA_DIR=\"${CMAKE_SOURCE_DIR}/data\"")
set_tests_properties(test_yaml_parser PROPERTIES LABELS "unit;chrono-free")

# Mesh submerged volume (nonlinear hydrostatics geometry; Chrono-free, HDF5-free)
build_unit_test(test_submerged_volume)
target_link_libraries(test_submerged_volume PRIVATE SEAStack::Hydro)
set_tests_properties(test_submerged_volume PROPERTIES LABELS "unit;chrono-free")

# Wetted-surface pressure integration for nonlinear Froude-Krylov (Chrono-free, HDF5-free)
build_unit_test(test_wetted_surface_pressure)
target_link_libraries(test_wetted_surface_pressure PRIVATE SEAStack::Hydro)
set_tests_properties(test_wetted_surface_pressure PROPERTIES LABELS "unit;chrono-free")

# Incident-wave dynamic pressure for nonlinear Froude-Krylov (Chrono-free, HDF5-free)
build_unit_test(test_wave_pressure)
target_link_libraries(test_wave_pressure PRIVATE SEAStack::Hydro)
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    # Thread-count invariance check of the batched wave evaluation
    target_link_libraries(test_wave_pressure PRIVATE OpenMP::OpenMP_CXX)
endif()
set_tests_properties(test_wave_pressure PROPERTIES LABELS "unit;chrono-free")

# Nonlinear Froude-Krylov component: frames, a^2 scaling, convergence (Chrono-free, HDF5-free)
build_unit_test(test_nonlinear_froude_krylov)
target_link_libraries(test_nonlinear_froude_krylov PRIVATE SEAStack::Hydro)
set_tests_properties(test_nonlinear_froude_krylov PROPERTIES LABELS "unit;chrono-free")

# Excitation ramp factor for GUI visualization (Chrono-free, HDF5-free)
build_unit_test(test_excitation_ramp_visualization)
target_link_libraries(test_excitation_ramp_visualization PRIVATE SEAStack::Hydro)
set_tests_properties(test_excitation_ramp_visualization PROPERTIES LABELS "unit;chrono-free")

# GUI simulation pacing and run clock (Chrono-free, VSG-free)
build_unit_test(test_simulation_pacer)
target_link_libraries(test_simulation_pacer PRIVATE SEAStack::VizCore)
set_tests_properties(test_simulation_pacer PROPERTIES LABELS "unit;chrono-free")

build_unit_test(test_scene_framing)
target_link_libraries(test_scene_framing PRIVATE SEAStack::VizCore)
set_tests_properties(test_scene_framing PROPERTIES LABELS "unit;chrono-free")

build_unit_test(test_viewer_preferences)
target_link_libraries(test_viewer_preferences PRIVATE SEAStack::VizCore)
set_tests_properties(test_viewer_preferences PROPERTIES LABELS "unit;chrono-free")

build_unit_test(test_water_colormap)
target_link_libraries(test_water_colormap PRIVATE SEAStack::VizCore)
set_tests_properties(test_water_colormap PROPERTIES LABELS "unit;chrono-free")

build_unit_test(test_mesh_normals)
target_link_libraries(test_mesh_normals PRIVATE SEAStack::VizCore)
set_tests_properties(test_mesh_normals PROPERTIES LABELS "unit;chrono-free")

build_unit_test(test_color_range)
target_link_libraries(test_color_range PRIVATE SEAStack::VizCore)
set_tests_properties(test_color_range PROPERTIES LABELS "unit;chrono-free")

build_unit_test(test_slider_step)
target_link_libraries(test_slider_step PRIVATE SEAStack::VizCore)
set_tests_properties(test_slider_step PROPERTIES LABELS "unit;chrono-free")

build_unit_test(test_scene_model)
target_link_libraries(test_scene_model PRIVATE SEAStack::VizCore)
set_tests_properties(test_scene_model PROPERTIES LABELS "unit;chrono-free")

# Plots / trajectories / force arrows: series from recorded frames (viz_core only)
build_unit_test(test_frame_series)
target_link_libraries(test_frame_series PRIVATE SEAStack::VizCore)
set_tests_properties(test_frame_series PROPERTIES LABELS "unit;chrono-free")

# Mouse picking: camera rays and ray / shape intersection (viz_core only)
build_unit_test(test_scene_picking)
target_link_libraries(test_scene_picking PRIVATE SEAStack::VizCore)
set_tests_properties(test_scene_picking PROPERTIES LABELS "unit;chrono-free")

build_unit_test(test_primitive_meshes)
target_link_libraries(test_primitive_meshes PRIVATE SEAStack::VizCore)
set_tests_properties(test_primitive_meshes PROPERTIES LABELS "unit;chrono-free")

# Radiated-wave overlay: patterns from B(w) / excitation and time-domain synthesis (viz_core only)
build_unit_test(test_radiated_waves)
target_link_libraries(test_radiated_waves PRIVATE SEAStack::VizCore)
set_tests_properties(test_radiated_waves PROPERTIES LABELS "unit;chrono-free")

# PTO tests (Chrono-free, HDF5-free)
build_unit_test(test_linear_pto)
target_link_libraries(test_linear_pto PRIVATE SEAStack::PTO)
set_tests_properties(test_linear_pto PROPERTIES LABELS "unit;chrono-free")

build_unit_test(test_hydraulic_components)
target_link_libraries(test_hydraulic_components PRIVATE SEAStack::PTO)
set_tests_properties(test_hydraulic_components PROPERTIES LABELS "unit;chrono-free")

# MoorDyn orientation-convention test (Chrono-free, header-only: no MoorDyn link)
build_unit_test(test_moordyn_euler_convention)
target_link_libraries(test_moordyn_euler_convention PRIVATE SEAStack::Core)
target_include_directories(test_moordyn_euler_convention PRIVATE
    "${CMAKE_SOURCE_DIR}/libs/mooring/include"
)
set_tests_properties(test_moordyn_euler_convention PROPERTIES LABELS "unit;chrono-free")

# Control tests (Chrono-free, HDF5-free)
build_unit_test(test_pi_controller)
target_link_libraries(test_pi_controller PRIVATE SEAStack::Control)
set_tests_properties(test_pi_controller PROPERTIES LABELS "unit;chrono-free")

# Hydraulic PTO assembly test (Chrono-free, HDF5-free)
build_unit_test(test_rectified_hydraulic_pto)
target_link_libraries(test_rectified_hydraulic_pto PRIVATE SEAStack::PTO)
set_tests_properties(test_rectified_hydraulic_pto PROPERTIES LABELS "unit;chrono-free")

# Hydraulic PTO chamber bridge, accumulator reserve and limit policies (Chrono-free, HDF5-free)
build_unit_test(test_hydraulic_chamber_bridge)
target_link_libraries(test_hydraulic_chamber_bridge PRIVATE SEAStack::PTO)
set_tests_properties(test_hydraulic_chamber_bridge PROPERTIES LABELS "unit;chrono-free")

# External force modules (optional)
if(TARGET seastack_external)
    add_executable(mock_external_module mock_external_module.cpp)
    target_compile_features(mock_external_module PRIVATE cxx_std_17)
    seastack_apply_compile_settings(mock_external_module)
    if(WIN32)
        target_link_libraries(mock_external_module PRIVATE ws2_32)
    endif()

    build_unit_test(test_ipc_external_force_model)
    target_link_libraries(test_ipc_external_force_model PRIVATE SEAStack::External)
    add_dependencies(test_ipc_external_force_model mock_external_module)
    set_tests_properties(test_ipc_external_force_model PROPERTIES LABELS "unit;chrono-free")

    build_unit_test(test_external_pto_model)
    target_link_libraries(test_external_pto_model PRIVATE SEAStack::External)
    set_tests_properties(test_external_pto_model PROPERTIES LABELS "unit;chrono-free")

    if(TARGET seastack_chrono_adapter AND SEASTACK_ENABLE_CHRONO)
        build_unit_test(test_external_pto_functors)
        target_link_libraries(test_external_pto_functors PRIVATE SEAStack::ChronoAdapter)
        target_include_directories(test_external_pto_functors PRIVATE "${CMAKE_BINARY_DIR}")
        set_tests_properties(test_external_pto_functors PROPERTIES LABELS "unit")
    endif()

    # External controller (preview): registry vs docs table, every channel on a
    # small Chrono rig, zero-order hold, validation messages, RSDA step vs
    # analytic. In-process model; no Python.
    if(TARGET seastack_app_lib)
        build_unit_test(test_external_controller)
        target_link_libraries(test_external_controller PRIVATE seastack_app_lib)
        target_include_directories(test_external_controller PRIVATE "${CMAKE_BINARY_DIR}")
        target_compile_definitions(test_external_controller PRIVATE
            "SEASTACK_SOURCE_DIR=\"${CMAKE_SOURCE_DIR}\"")
        set_tests_properties(test_external_controller PROPERTIES LABELS "unit")
    endif()

    if(TARGET external_pto_example)
        add_test(
            NAME test_example_external_pto_mock
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:external_pto_example>"
            COMMAND $<TARGET_FILE:external_pto_example>
                --mock $<TARGET_FILE:mock_external_module>
        )
        set_tests_properties(test_example_external_pto_mock PROPERTIES
            LABELS "unit;chrono-free" COST 1)
        add_dependencies(external_pto_example mock_external_module)
    endif()

    # Prescribed-input golden tests for the three Python example modules
    # (linear / adaptive / hydraulic). Pure Python, no IPC/Chrono/RM3 run:
    # each case is checked against an independent oracle.
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_FOUND)
        add_test(
            NAME test_external_pto_examples_golden
            COMMAND ${Python3_EXECUTABLE}
                "${CMAKE_SOURCE_DIR}/examples/external_pto/verify_examples.py"
        )
        set_tests_properties(test_external_pto_examples_golden PROPERTIES
            LABELS "unit;chrono-free" COST 1)

        add_test(
            NAME test_external_pto_python_api
            COMMAND ${Python3_EXECUTABLE}
                "${CMAKE_SOURCE_DIR}/examples/external_pto/test_pto_python_api.py"
        )
        set_tests_properties(test_external_pto_python_api PROPERTIES
            LABELS "unit;chrono-free" COST 1)

        add_test(
            NAME test_controller_python_api
            COMMAND ${Python3_EXECUTABLE}
                "${CMAKE_CURRENT_SOURCE_DIR}/python/test_controller_python_api.py"
        )
        set_tests_properties(test_controller_python_api PROPERTIES
            LABELS "unit;chrono-free" COST 1)

        add_test(
            NAME test_crane_controller_python
            COMMAND ${Python3_EXECUTABLE}
                "${CMAKE_CURRENT_SOURCE_DIR}/python/test_crane_controller_python.py"
        )
        set_tests_properties(test_crane_controller_python PROPERTIES
            LABELS "unit;chrono-free" COST 1)

        # IPC-level equivalence: the same prescribed trace through the full IPC
        # transport must match a direct in-process run of each module. Verifies
        # framing / JSON / config passing / C++ time-caching (no Chrono).
        if(TARGET external_pto_example)
            set(_ext_pto_cmp
                "${CMAKE_SOURCE_DIR}/examples/external_pto/compare_ipc_replay.py")
            set(_ext_pto_rm3 "${CMAKE_SOURCE_DIR}/data/demos/run_seastack/rm3")
            foreach(_case
                    "linear;external_pto;linear_damper_pto.py;LinearDamperPTO"
                    "adaptive;external_pto_adaptive;adaptive_damping_pto.py;AdaptiveDampingPTO"
                    "hydraulic;external_pto_hydraulic;hydraulic_accumulator_pto.py;HydraulicAccumulatorPTO")
                list(GET _case 0 _name)
                list(GET _case 1 _dir)
                list(GET _case 2 _script)
                list(GET _case 3 _class)
                add_test(
                    NAME test_external_pto_ipc_${_name}
                    COMMAND ${Python3_EXECUTABLE} "${_ext_pto_cmp}"
                        --exe $<TARGET_FILE:external_pto_example>
                        --module "${_ext_pto_rm3}/${_dir}/${_script}"
                        --class ${_class}
                )
                set_tests_properties(test_external_pto_ipc_${_name} PROPERTIES
                    LABELS "unit;chrono-free" COST 2
                    ENVIRONMENT "PYTHON=${Python3_EXECUTABLE}")
            endforeach()
        endif()

        # Focused Chrono regression: run the three RM3 external-PTO demos through
        # run_seastack. Linear is an exact-equivalence check vs a native Chrono
        # LinearPTO twin (generated on the fly); adaptive/hydraulic use aggregate
        # and cross-case ordering checks (no committed time-history baselines).
        # Skips (77) if h5py is unavailable.
        if(TARGET run_seastack AND SEASTACK_ENABLE_CHRONO)
            add_test(
                NAME test_external_pto_rm3_regression
                COMMAND ${Python3_EXECUTABLE}
                    "${CMAKE_SOURCE_DIR}/examples/external_pto/verify_rm3_regression.py"
                    --exe $<TARGET_FILE:run_seastack>
            )
            # Four ~600 s irregular-wave Chrono runs (3 demos + native twin).
            # Same time limit as the regression suite: the 300 s limit of the
            # unit tests is too short for these runs on a slow machine.
            set_tests_properties(test_external_pto_rm3_regression PROPERTIES
                LABELS "external;chrono" COST 120 SKIP_RETURN_CODE 77 TIMEOUT 1800)
            # On Windows, run_seastack needs Chrono/HDF5/VSG DLLs (VSG is loaded
            # even with --nogui) plus a `python` interpreter (the demos spawn
            # `python <module>.py`). We pass these directories to the test script
            # via a '|'-separated variable rather than on PATH, so the script's
            # own interpreter (which imports h5py) keeps a clean DLL search path
            # and only the run_seastack subprocess sees them.
            if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
                get_filename_component(_ext_pto_pydir "${Python3_EXECUTABLE}" DIRECTORY)
                set(_ext_pto_run_dirs
                    "$<TARGET_FILE_DIR:run_seastack>" "${_ext_pto_pydir}")
                if(TARGET Chrono::Chrono_core)
                    list(APPEND _ext_pto_run_dirs "$<TARGET_FILE_DIR:Chrono::Chrono_core>")
                endif()
                if(TARGET hdf5::hdf5-shared)
                    list(APPEND _ext_pto_run_dirs "$<TARGET_FILE_DIR:hdf5::hdf5-shared>")
                elseif(TARGET HDF5::HDF5)
                    list(APPEND _ext_pto_run_dirs "$<TARGET_FILE_DIR:HDF5::HDF5>")
                endif()
                if(VSG_DLL_DIR)
                    list(APPEND _ext_pto_run_dirs "${VSG_DLL_DIR}")
                endif()
                if(SEASTACK_ENABLE_MOORING AND TARGET moordyn)
                    list(APPEND _ext_pto_run_dirs "$<TARGET_FILE_DIR:moordyn>")
                endif()
                list(JOIN _ext_pto_run_dirs "|" _ext_pto_run_path)
                set_tests_properties(test_external_pto_rm3_regression PROPERTIES
                    ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_ext_pto_run_path}")
            endif()
            seastack_python_interpreter_dll_path(test_external_pto_rm3_regression)
        endif()
    else()
        message(STATUS "Skipping test_external_pto_examples_golden (Python3 not found)")
    endif()
endif()

# Demo feature tools (h5_reader.py, MHKiT_writer.py). Exit code 77 = pytest
# not installed, or pytest skipped a test (the writer tests without MHKiT).
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_FOUND)
    add_test(NAME test_sampled_history
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/python/test_sampled_history.py")
    set_tests_properties(test_sampled_history PROPERTIES LABELS "unit;chrono-free")
    seastack_python_interpreter_dll_path(test_sampled_history)
    # Summary of checks against limits in the test reports (standard library only).
    add_test(NAME test_report_summary
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/python/test_report_summary.py")
    set_tests_properties(test_report_summary PROPERTIES LABELS "unit;chrono-free")
    # Retry decision for workflow runs with unstarted jobs (standard library only).
    add_test(NAME test_unstarted_jobs
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/python/test_unstarted_jobs.py")
    set_tests_properties(test_unstarted_jobs PROPERTIES LABELS "unit;chrono-free")
    add_test(
        NAME test_demo_features_python
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_CURRENT_SOURCE_DIR}/python/test_demo_features.py"
    )
    set_tests_properties(test_demo_features_python PROPERTIES
        LABELS "unit" COST 5 SKIP_RETURN_CODE 77)
    # Capytaine phase fix runs once per file (exit code 77 = no h5py).
    add_test(
        NAME test_fix_capytaine_excitation_phase
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_CURRENT_SOURCE_DIR}/python/test_fix_capytaine_excitation_phase.py"
    )
    set_tests_properties(test_fix_capytaine_excitation_phase PROPERTIES
        LABELS "unit;chrono-free" COST 1 SKIP_RETURN_CODE 77)
    seastack_python_interpreter_dll_path(test_fix_capytaine_excitation_phase)
    if(TARGET run_seastack)
        set_property(TEST test_demo_features_python APPEND PROPERTY
            ENVIRONMENT "SEASTACK_RUN_SEASTACK=$<TARGET_FILE:run_seastack>")
    endif()
    seastack_python_interpreter_dll_path(test_demo_features_python)
endif()

# Doctor diagnostics tests (Chrono-free, uses Infra only).
# Compiles doctor.cpp directly to avoid pulling the full app lib (and Chrono).
add_executable(test_doctor
    test_doctor.cpp
    "${CMAKE_SOURCE_DIR}/apps/seastack/doctor.cpp"
)
target_compile_features(test_doctor PRIVATE cxx_std_17)
seastack_apply_compile_settings(test_doctor)
target_link_libraries(test_doctor PRIVATE SEAStack::Infra)
target_include_directories(test_doctor PRIVATE
    "${CMAKE_SOURCE_DIR}/apps/seastack"
    "${CMAKE_BINARY_DIR}"
)
add_test(
    NAME test_doctor
    WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_doctor>"
    COMMAND $<TARGET_FILE:test_doctor>
)
set_tests_properties(test_doctor PROPERTIES LABELS "unit;chrono-free" COST 1)
seastack_prepend_test_dll_path(test_doctor)

# Excitation ramp accumulation test (Chrono-free, HDF5-free)
# Regression test for the excitation ramp bug where ComputeFromTFData()
# applied the ramp multiplier to the entire force vector, zeroing buoyancy.
build_unit_test(test_excitation_ramp_accumulation)
target_link_libraries(test_excitation_ramp_accumulation PRIVATE SEAStack::Hydro)
set_tests_properties(test_excitation_ramp_accumulation PROPERTIES LABELS "unit;chrono-free")

# Excitation ramp shapes and RIRF truncation quadrature weights (Chrono-free)
build_unit_test(test_ramp_and_rirf_truncation)
target_link_libraries(test_ramp_and_rirf_truncation PRIVATE SEAStack::Hydro)
set_tests_properties(test_ramp_and_rirf_truncation PROPERTIES LABELS "unit;chrono-free")

# Radiation convolution against a direct evaluation of its quadrature (Chrono-free, HDF5-free)
build_unit_test(test_radiation_rirf_convolution)
target_link_libraries(test_radiation_rirf_convolution PRIVATE SEAStack::Hydro)
set_tests_properties(test_radiation_rirf_convolution PROPERTIES LABELS "unit;chrono-free")

# Runtime wave amplitude envelope (live wave height) and FD excitation scaling (Chrono-free)
build_unit_test(test_amplitude_envelope)
target_link_libraries(test_amplitude_envelope PRIVATE SEAStack::Hydro)
set_tests_properties(test_amplitude_envelope PROPERTIES LABELS "unit;chrono-free")

# Frequency-domain excitation summed per distinct frequency against a term-by-term sum (Chrono-free)
build_unit_test(test_excitation_frequency_sums)
target_link_libraries(test_excitation_frequency_sums PRIVATE SEAStack::Hydro)
set_tests_properties(test_excitation_frequency_sums PROPERTIES LABELS "unit;chrono-free")

# Wave components from an elevation record against a direct Fourier transform (Chrono-free)
build_unit_test(test_eta_file_components)
target_link_libraries(test_eta_file_components PRIVATE SEAStack::Hydro)
set_tests_properties(test_eta_file_components PROPERTIES LABELS "unit;chrono-free")

# Incident elevation series at the origin against the sum over wave components (Chrono-free)
build_unit_test(test_elevation_time_series)
target_link_libraries(test_elevation_time_series PRIVATE SEAStack::Hydro)
set_tests_properties(test_elevation_time_series PROPERTIES LABELS "unit;chrono-free")

# Live wave period / direction: guardrails, crossfade, FD excitation (Chrono-free)
build_unit_test(test_sea_state_change)
target_link_libraries(test_sea_state_change PRIVATE SEAStack::Hydro)
set_tests_properties(test_sea_state_change PROPERTIES LABELS "unit;chrono-free")

# GPU water: displayed wave components vs the visualization elevation (header in apps/seastack/gui)
build_unit_test(test_water_display_components)
target_link_libraries(test_water_display_components PRIVATE SEAStack::Hydro)
target_include_directories(test_water_display_components PRIVATE "${CMAKE_SOURCE_DIR}/apps/seastack/gui")
set_tests_properties(test_water_display_components PROPERTIES LABELS "unit;chrono-free")

# Excitation TF interpolation on uniform vs non-uniform omega grids (Chrono-free, HDF5-free)
build_unit_test(test_excitation_nonuniform_grid)
target_link_libraries(test_excitation_nonuniform_grid PRIVATE SEAStack::Hydro)
set_tests_properties(test_excitation_nonuniform_grid PROPERTIES LABELS "unit;chrono-free")

# Excitation heading bracket and IRF kernel selection by wave direction (Chrono-free, HDF5-free)
build_unit_test(test_excitation_irf_heading)
target_link_libraries(test_excitation_irf_heading PRIVATE SEAStack::Hydro)
set_tests_properties(test_excitation_irf_heading PROPERTIES LABELS "unit;chrono-free")

# Two-TU Eigen allocator ABI: Core-style TU vs Chrono-facing TU must share the
# same Eigen heap protocol (allocate in one, destroy in the other, both ways).
# OBJECT libraries keep Chrono INTERFACE flags off the Core TU.
if(TARGET Chrono::Chrono_core AND TARGET SEAStack::Core)
    add_library(test_eigen_allocator_abi_core_tu OBJECT
        test_eigen_allocator_abi_core_tu.cpp)
    target_include_directories(test_eigen_allocator_abi_core_tu PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(test_eigen_allocator_abi_core_tu PUBLIC SEAStack::Core)
    target_compile_features(test_eigen_allocator_abi_core_tu PUBLIC cxx_std_17)
    seastack_apply_compile_settings(test_eigen_allocator_abi_core_tu)

    add_library(test_eigen_allocator_abi_chrono_tu OBJECT
        test_eigen_allocator_abi_chrono_tu.cpp)
    target_include_directories(test_eigen_allocator_abi_chrono_tu PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(test_eigen_allocator_abi_chrono_tu PUBLIC
        SEAStack::Core Chrono::Chrono_core)
    target_compile_features(test_eigen_allocator_abi_chrono_tu PUBLIC cxx_std_17)
    seastack_apply_compile_settings(test_eigen_allocator_abi_chrono_tu)

    add_executable(test_eigen_allocator_abi test_eigen_allocator_abi_main.cpp)
    target_include_directories(test_eigen_allocator_abi PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}")
    # Linking the OBJECT libs pulls in their .o files and usage requirements.
    # Chrono INTERFACE flags apply to the Chrono OBJECT TU and to main.cpp, not
    # to the Core OBJECT TU (compiled only against SEAStack::Core).
    target_link_libraries(test_eigen_allocator_abi PRIVATE
        test_eigen_allocator_abi_core_tu
        test_eigen_allocator_abi_chrono_tu
        Chrono::Chrono_core)
    target_compile_features(test_eigen_allocator_abi PRIVATE cxx_std_17)
    seastack_apply_compile_settings(test_eigen_allocator_abi)
    add_test(
        NAME test_eigen_allocator_abi
        WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_eigen_allocator_abi>"
        COMMAND $<TARGET_FILE:test_eigen_allocator_abi>)
    set_tests_properties(test_eigen_allocator_abi PROPERTIES LABELS "unit;chrono" COST 1)
    seastack_prepend_test_dll_path(test_eigen_allocator_abi)
endif()

# Constant-coefficient (regular-wave) radiation: H5 scaling, matching, builder,
# component, and Chrono added-mass replacement. Reads bundled sphere/rm3 H5 files.
if(TARGET seastack_hydro_io AND TARGET seastack_chrono_adapter)
    build_unit_test(test_radiation_constant_coefficients)
    target_link_libraries(test_radiation_constant_coefficients PRIVATE SEAStack::ChronoAdapter)
    target_compile_definitions(test_radiation_constant_coefficients PRIVATE
        "SEASTACK_TEST_SPHERE_H5_FILE=\"${CMAKE_SOURCE_DIR}/data/demos/run_seastack/iea_sphere/assets/hydroData/sphere.h5\""
        "SEASTACK_TEST_RM3_H5_FILE=\"${CMAKE_SOURCE_DIR}/data/demos/run_seastack/rm3/assets/hydroData/rm3.h5\"")
    set_tests_properties(test_radiation_constant_coefficients PROPERTIES LABELS "unit;chrono")

    # v1.1.0-style positional initialiser of HydroSystemConfig (source compatibility).
    build_unit_test(test_hydro_system_config_compat)
    target_link_libraries(test_hydro_system_config_compat PRIVATE SEAStack::ChronoAdapter)
    target_compile_definitions(test_hydro_system_config_compat PRIVATE SEASTACK_COMPAT_CHECK_V111_MEMBERS)
    set_tests_properties(test_hydro_system_config_compat PROPERTIES LABELS "unit;chrono")

    # Radiated-wave overlay inputs: B(w) from the RIRF, Haskind power, heading-frame velocities.
    build_unit_test(test_radiation_viz_inputs)
    target_link_libraries(test_radiation_viz_inputs PRIVATE SEAStack::ChronoAdapter)
    target_compile_definitions(test_radiation_viz_inputs PRIVATE
        "SEASTACK_TEST_RM3_H5_FILE=\"${CMAKE_SOURCE_DIR}/data/demos/run_seastack/rm3/assets/hydroData/rm3.h5\""
        "SEASTACK_TEST_WIGLEY_H5_FILE=\"${CMAKE_SOURCE_DIR}/data/demos/run_seastack/wigley/assets/hydroData/wigley_directional.h5\"")
    set_tests_properties(test_radiation_viz_inputs PROPERTIES LABELS "unit;chrono")

    # Block-style hull damping in hydro YAML reaches the simulation (TALOS-style:
    # one body, regular waves, constant_coefficients).
    build_unit_test(test_yaml_damping_regression)
    target_link_libraries(test_yaml_damping_regression PRIVATE SEAStack::ChronoAdapter)
    target_compile_definitions(test_yaml_damping_regression PRIVATE
        "SEASTACK_TEST_SPHERE_H5_FILE=\"${CMAKE_SOURCE_DIR}/data/demos/run_seastack/iea_sphere/assets/hydroData/sphere.h5\"")
    set_tests_properties(test_yaml_damping_regression PROPERTIES LABELS "unit;chrono")

    # Linear BEM forces evaluated in the body's heading frame (yawed body).
    build_unit_test(test_heading_frame_transport)
    target_link_libraries(test_heading_frame_transport PRIVATE SEAStack::HydroIO)
    target_compile_definitions(test_heading_frame_transport PRIVATE
        "SEASTACK_TEST_WIGLEY_H5_FILE=\"${CMAKE_SOURCE_DIR}/data/demos/run_seastack/wigley/assets/hydroData/wigley_directional.h5\"")
    set_tests_properties(test_heading_frame_transport PROPERTIES LABELS "unit")
else()
    message(STATUS "Skipping test_radiation_constant_coefficients and test_yaml_damping_regression (requires SEASTACK_ENABLE_HYDRO_IO + SEASTACK_ENABLE_CHRONO)")
endif()

# Added mass determinism test (requires Chrono adapter)
if(TARGET seastack_chrono_adapter)
    build_unit_test(test_added_mass_determinism)
    target_link_libraries(test_added_mass_determinism PRIVATE SEAStack::ChronoAdapter)
    set_tests_properties(test_added_mass_determinism PROPERTIES LABELS "unit;chrono")
else()
    message(STATUS "Skipping test_added_mass_determinism (requires SEASTACK_ENABLE_CHRONO)")
endif()

# Adapter-layer unit tests (ChronoForceAttacher caching/divergence, HydroSystemConfig)
if(TARGET seastack_chrono_adapter)
    build_unit_test(test_adapter_layer)
    target_link_libraries(test_adapter_layer PRIVATE SEAStack::ChronoAdapter)
    set_tests_properties(test_adapter_layer PROPERTIES LABELS "unit;chrono")
else()
    message(STATUS "Skipping test_adapter_layer (requires SEASTACK_ENABLE_CHRONO)")
endif()

# Runtime controls: registry, ownership, bit-identical functor swap, schedules
if(TARGET seastack_chrono_adapter)
    build_unit_test(test_runtime_controls)
    target_link_libraries(test_runtime_controls PRIVATE SEAStack::ChronoAdapter)
    set_tests_properties(test_runtime_controls PROPERTIES LABELS "unit;chrono")
endif()

# Chrono -> viz_core scene extractor (headless Chrono, no VSG)
if(TARGET seastack_chrono_adapter)
    build_unit_test(test_viz_extractor)
    target_link_libraries(test_viz_extractor PRIVATE SEAStack::ChronoAdapter)
    set_tests_properties(test_viz_extractor PROPERTIES LABELS "unit;chrono")
endif()

# Export redesign tests (H5Writer compression/F32, HydroForces per-component, ExportConfig)
if(TARGET seastack_hydro_io AND TARGET seastack_chrono_adapter)
    build_unit_test(test_export_redesign)
    # ChronoAdapter already PUBLIC-links Hydro, HydroIO (when built), Infra, PTO, Core, Chrono.
    target_link_libraries(test_export_redesign PRIVATE SEAStack::ChronoAdapter)
    set_tests_properties(test_export_redesign PROPERTIES LABELS "unit")

    # Replay data: exporter /visualization + series -> LoadReplayRecording round trip
    build_unit_test(test_visualization_recording)
    target_link_libraries(test_visualization_recording PRIVATE SEAStack::ChronoAdapter)
    set_tests_properties(test_visualization_recording PROPERTIES LABELS "unit;chrono")

    # RunSingleCase keeps results when the viewer or replay recording fails
    if(TARGET seastack_app_lib)
        build_unit_test(test_single_run_failures)
        target_link_libraries(test_single_run_failures PRIVATE seastack_app_lib)
        target_include_directories(test_single_run_failures PRIVATE
            "${CMAKE_BINARY_DIR}" "${CMAKE_SOURCE_DIR}/apps/seastack/gui")
        target_compile_definitions(test_single_run_failures PRIVATE
            "SEASTACK_SOURCE_DIR=\"${CMAKE_SOURCE_DIR}\"")
        set_tests_properties(test_single_run_failures PROPERTIES LABELS "unit;chrono" COST 20)

        # Panel theme switches do not compound the display scale
        if(SEASTACK_ENABLE_VSG AND TARGET Chrono::Chrono_vsg)
            build_unit_test(test_vsg_theme)
            target_link_libraries(test_vsg_theme PRIVATE seastack_app_lib)
            target_include_directories(test_vsg_theme PRIVATE "${CMAKE_SOURCE_DIR}/apps/seastack/gui")
            set_tests_properties(test_vsg_theme PROPERTIES LABELS "unit;chrono")
        endif()
    endif()
else()
    message(STATUS "Skipping test_export_redesign (requires SEASTACK_ENABLE_HYDRO_IO + SEASTACK_ENABLE_CHRONO)")
endif()

seastack_set_suite_timeout(300)
