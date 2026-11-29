find_package(Python3 COMPONENTS Interpreter REQUIRED)

# Optional integration tests can report unavailable dependencies as skipped.
set(SEASTACK_SKIP_MISSING_PYTHON_DEPS 77)

function(build_regression_test TEST_GROUP TEST_NAME MULTIPLE)
   if(ARGC GREATER 3)
       set(TEST_CATEGORY ${ARGV3})
   else()
       set(TEST_CATEGORY "regression")
   endif()

   message(STATUS "...${TEST_NAME} [${TEST_CATEGORY}]")

   seastack_regression_case_id("${TEST_GROUP}" "${TEST_NAME}" CASE_ID)
   seastack_ctest_name(regression "${TEST_GROUP}" "${CASE_ID}" RUN TEST_CTEST_NAME)
   seastack_ctest_name(regression "${TEST_GROUP}" "${CASE_ID}" REFERENCE TEST_REF_CTEST_NAME)
   seastack_fixture_regression("${TEST_GROUP}" "${CASE_ID}" FIXTURE_FILE)

   set(TEST_SRC ${TEST_GROUP}/test_${TEST_NAME}.cpp)
   set(TEST_EXE test_${TEST_NAME})
   set(COMPARE_SCRIPT ${CMAKE_SOURCE_DIR}/tests/regression/${TEST_GROUP}/compare_${TEST_NAME}.py)
   if(MULTIPLE)
     set(FILE_REF ${SEASTACK_BUILD_DATA}/reference_data/${TEST_GROUP}/ss_ref_${TEST_NAME}_1.txt)
     set(FILE_RST results/tests/regression/${TEST_GROUP}/results_${TEST_NAME}_1.txt)
   else()
     set(FILE_REF ${SEASTACK_BUILD_DATA}/reference_data/${TEST_GROUP}/ss_ref_${TEST_NAME}.txt)
     set(FILE_RST results/tests/regression/${TEST_GROUP}/results_${TEST_NAME}.txt)
   endif()

   add_executable(${TEST_EXE} ${TEST_SRC})
   source_group("" FILES ${TEST_SRC})

   target_compile_definitions(${TEST_EXE}
	   PRIVATE
       "REFERENCE_FILE_NAME=\"${FILE_REF}\""
       "RESULTS_DIR_NAME=\"regression/${TEST_GROUP}\""
       "RESULTS_FILE_NAME=\"results_${TEST_NAME}\""
   )

   if(MSVC)
       set_target_properties(${TEST_EXE} PROPERTIES VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:${TEST_EXE}>")
   endif()

   target_link_libraries(${TEST_EXE} PRIVATE SEAStack::ChronoAdapter)
   target_compile_features(${TEST_EXE} PRIVATE ${SEASTACK_CXX_STANDARD})

   # Regular-wave conditions have individual simulation and comparison fixtures below.
   if(MULTIPLE)
       return()
   endif()

   add_test(
       NAME ${TEST_CTEST_NAME}
       WORKING_DIRECTORY "$<TARGET_FILE_DIR:${TEST_EXE}>"
       COMMAND $<TARGET_FILE:${TEST_EXE}> --no_gui --no_plot)

   set(TEST_COST 30)
   if("${TEST_NAME}" MATCHES "reg_waves")
       set(TEST_COST 50)
   elseif("${TEST_NAME}" MATCHES "irreg_waves")
       set(TEST_COST 120)
   elseif("${TEST_NAME}" MATCHES "decay")
       set(TEST_COST 30)
   endif()

   set_tests_properties(
       ${TEST_CTEST_NAME}
       PROPERTIES
       LABELS "regression;${TEST_GROUP};execute;${TEST_CATEGORY}"
       FIXTURES_SETUP ${FIXTURE_FILE}
       ENVIRONMENT "SEASTACK_DATA_DIR=${SEASTACK_BUILD_DATA}"
       COST ${TEST_COST}
   )

   add_test(
       NAME ${TEST_REF_CTEST_NAME}
       WORKING_DIRECTORY "$<TARGET_FILE_DIR:${TEST_EXE}>"
       COMMAND ${Python3_EXECUTABLE} ${COMPARE_SCRIPT} ${FILE_REF} $<TARGET_FILE_DIR:${TEST_EXE}>/${FILE_RST}
   )

   if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
       set_tests_properties(
           ${TEST_REF_CTEST_NAME}
           PROPERTIES
           LABELS "regression;${TEST_GROUP};reference"
           FIXTURES_REQUIRED ${FIXTURE_FILE}
           ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs"
           ENVIRONMENT "SEASTACK_BUILD_DIR=${CMAKE_BINARY_DIR}"
           SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
           COST 5
       )
   else()
       set_tests_properties(
           ${TEST_REF_CTEST_NAME}
           PROPERTIES
           LABELS "regression;${TEST_GROUP};reference"
           FIXTURES_REQUIRED ${FIXTURE_FILE}
           ENVIRONMENT "PATH=${Python3_ROOT_DIR};SEASTACK_BUILD_DIR=${CMAKE_BINARY_DIR}"
           SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
           COST 5
       )
   endif()

endfunction()

option(SEASTACK_CORE_REGRESSION_SUBSET
    "Run only a representative subset of regular-wave conditions in core regression. \
Turn OFF to run the full sweep (e.g. for verification or local analysis)." ON)

message(STATUS "Add SEA-Stack regression tests")

build_regression_test(sphere  sphere_decay            FALSE)
build_regression_test(sphere  sphere_decay_ss         FALSE)
build_regression_test(sphere  sphere_reg_waves        TRUE)
build_regression_test(sphere  sphere_irreg_waves      FALSE)
build_regression_test(sphere  sphere_irreg_waves_ss   FALSE)
build_regression_test(sphere  sphere_irreg_waves_eta  FALSE)
build_regression_test(sphere  sphere_irreg_waves_eta_consistency  FALSE  consistency)
build_regression_test(oswec   oswec_decay             FALSE)
build_regression_test(oswec   oswec_decay_ss          FALSE)
build_regression_test(oswec   oswec_irreg_waves       FALSE)
build_regression_test(oswec   oswec_irreg_waves_ss    FALSE)
build_regression_test(oswec   oswec_reg_waves         TRUE)
build_regression_test(rm3     rm3_decay               FALSE)
build_regression_test(rm3     rm3_reg_waves           FALSE)
build_regression_test(f3of    f3of_decay_c1                FALSE)
build_regression_test(f3of    f3of_decay_c2                FALSE)
build_regression_test(f3of    f3of_decay_c3                FALSE)

if(SEASTACK_CORE_REGRESSION_SUBSET)
    target_compile_definitions(test_sphere_reg_waves PRIVATE "REGRESSION_CONDITION_SUBSET=3,7")
    target_compile_definitions(test_oswec_reg_waves  PRIVATE "REGRESSION_CONDITION_SUBSET=3,12")
    message(STATUS "  Core regression subset ON: sphere_reg_waves={3,7}, oswec_reg_waves={3,12}")

    foreach(CONDITION_NUM 3 7)
        set(CASE_ID "reg_waves_c${CONDITION_NUM}")
        seastack_ctest_name(regression sphere "${CASE_ID}" RUN CONDITION_CTEST_NAME)
        seastack_ctest_name(regression sphere "${CASE_ID}" REFERENCE CONDITION_REF_CTEST_NAME)
        seastack_fixture_regression_condition(sphere reg_waves ${CONDITION_NUM} FIXTURE_FILE)
        set(FILE_REF ${SEASTACK_BUILD_DATA}/reference_data/sphere/ss_ref_sphere_reg_waves_${CONDITION_NUM}.txt)
        set(FILE_RST results/tests/regression/sphere/results_sphere_reg_waves_${CONDITION_NUM}.txt)

        add_test(
            NAME ${CONDITION_CTEST_NAME}
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_sphere_reg_waves>"
            COMMAND $<TARGET_FILE:test_sphere_reg_waves> --condition ${CONDITION_NUM} --no_gui --no_plot)

        set_tests_properties(
            ${CONDITION_CTEST_NAME}
            PROPERTIES
            LABELS "regression;sphere;execute;sphere_reg_waves_per_condition;core"
            FIXTURES_SETUP ${FIXTURE_FILE}
            ENVIRONMENT "SEASTACK_DATA_DIR=${SEASTACK_BUILD_DATA}"
        )

        add_test(
            NAME ${CONDITION_REF_CTEST_NAME}
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_sphere_reg_waves>"
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/regression/sphere/compare_sphere_reg_waves.py ${FILE_REF} $<TARGET_FILE_DIR:test_sphere_reg_waves>/${FILE_RST} --condition ${CONDITION_NUM}
        )

        if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
            set_tests_properties(
                ${CONDITION_REF_CTEST_NAME}
                PROPERTIES
                LABELS "regression;sphere;reference;sphere_reg_waves_per_condition;core"
                FIXTURES_REQUIRED ${FIXTURE_FILE}
                ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs"
                ENVIRONMENT "SEASTACK_BUILD_DIR=${CMAKE_BINARY_DIR}"
                SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
            )
        else()
            set_tests_properties(
                ${CONDITION_REF_CTEST_NAME}
                PROPERTIES
                LABELS "regression;sphere;reference;sphere_reg_waves_per_condition;core"
                FIXTURES_REQUIRED ${FIXTURE_FILE}
                ENVIRONMENT "PATH=${Python3_ROOT_DIR};SEASTACK_BUILD_DIR=${CMAKE_BINARY_DIR}"
                SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
            )
        endif()
    endforeach()

    foreach(CONDITION_NUM 3 12)
        set(CASE_ID "reg_waves_c${CONDITION_NUM}")
        seastack_ctest_name(regression oswec "${CASE_ID}" RUN CONDITION_CTEST_NAME)
        seastack_ctest_name(regression oswec "${CASE_ID}" REFERENCE CONDITION_REF_CTEST_NAME)
        seastack_fixture_regression_condition(oswec reg_waves ${CONDITION_NUM} FIXTURE_FILE)
        set(FILE_REF ${SEASTACK_BUILD_DATA}/reference_data/oswec/ss_ref_oswec_reg_waves_${CONDITION_NUM}.txt)
        set(FILE_RST results/tests/regression/oswec/results_oswec_reg_waves_${CONDITION_NUM}.txt)

        add_test(
            NAME ${CONDITION_CTEST_NAME}
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_oswec_reg_waves>"
            COMMAND $<TARGET_FILE:test_oswec_reg_waves> --condition ${CONDITION_NUM} --no_gui --no_plot)

        set_tests_properties(
            ${CONDITION_CTEST_NAME}
            PROPERTIES
            LABELS "regression;oswec;execute;oswec_reg_waves_per_condition;core"
            FIXTURES_SETUP ${FIXTURE_FILE}
            ENVIRONMENT "SEASTACK_DATA_DIR=${SEASTACK_BUILD_DATA}"
        )

        add_test(
            NAME ${CONDITION_REF_CTEST_NAME}
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_oswec_reg_waves>"
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/regression/oswec/compare_oswec_reg_waves.py ${FILE_REF} $<TARGET_FILE_DIR:test_oswec_reg_waves>/${FILE_RST} --condition ${CONDITION_NUM}
        )

        if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
            set_tests_properties(
                ${CONDITION_REF_CTEST_NAME}
                PROPERTIES
                LABELS "regression;oswec;reference;oswec_reg_waves_per_condition;core"
                FIXTURES_REQUIRED ${FIXTURE_FILE}
                ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs"
                ENVIRONMENT "SEASTACK_BUILD_DIR=${CMAKE_BINARY_DIR}"
                SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
            )
        else()
            set_tests_properties(
                ${CONDITION_REF_CTEST_NAME}
                PROPERTIES
                LABELS "regression;oswec;reference;oswec_reg_waves_per_condition;core"
                FIXTURES_REQUIRED ${FIXTURE_FILE}
                ENVIRONMENT "PATH=${Python3_ROOT_DIR};SEASTACK_BUILD_DIR=${CMAKE_BINARY_DIR}"
                SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
            )
        endif()
    endforeach()
else()
    foreach(CONDITION_NUM RANGE 1 10)
        set(CASE_ID "reg_waves_c${CONDITION_NUM}")
        seastack_ctest_name(regression sphere "${CASE_ID}" RUN CONDITION_CTEST_NAME)
        seastack_ctest_name(regression sphere "${CASE_ID}" REFERENCE CONDITION_REF_CTEST_NAME)
        seastack_fixture_regression_condition(sphere reg_waves ${CONDITION_NUM} FIXTURE_FILE)
        set(FILE_REF ${SEASTACK_BUILD_DATA}/reference_data/sphere/ss_ref_sphere_reg_waves_${CONDITION_NUM}.txt)
        set(FILE_RST results/tests/regression/sphere/results_sphere_reg_waves_${CONDITION_NUM}.txt)

        add_test(
            NAME ${CONDITION_CTEST_NAME}
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_sphere_reg_waves>"
            COMMAND $<TARGET_FILE:test_sphere_reg_waves> --condition ${CONDITION_NUM} --no_gui --no_plot)

        set_tests_properties(
            ${CONDITION_CTEST_NAME}
            PROPERTIES
            LABELS "regression;sphere;execute;sphere_reg_waves_per_condition"
            FIXTURES_SETUP ${FIXTURE_FILE}
            ENVIRONMENT "SEASTACK_DATA_DIR=${SEASTACK_BUILD_DATA}"
        )

        add_test(
            NAME ${CONDITION_REF_CTEST_NAME}
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_sphere_reg_waves>"
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/regression/sphere/compare_sphere_reg_waves.py ${FILE_REF} $<TARGET_FILE_DIR:test_sphere_reg_waves>/${FILE_RST} --condition ${CONDITION_NUM}
        )

        if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
            set_tests_properties(
                ${CONDITION_REF_CTEST_NAME}
                PROPERTIES
                LABELS "regression;sphere;reference;sphere_reg_waves_per_condition"
                FIXTURES_REQUIRED ${FIXTURE_FILE}
                ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs"
                ENVIRONMENT "SEASTACK_BUILD_DIR=${CMAKE_BINARY_DIR}"
                SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
            )
        else()
            set_tests_properties(
                ${CONDITION_REF_CTEST_NAME}
                PROPERTIES
                LABELS "regression;sphere;reference;sphere_reg_waves_per_condition"
                FIXTURES_REQUIRED ${FIXTURE_FILE}
                ENVIRONMENT "PATH=${Python3_ROOT_DIR};SEASTACK_BUILD_DIR=${CMAKE_BINARY_DIR}"
                SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
            )
        endif()
    endforeach()

    foreach(CONDITION_NUM RANGE 1 16)
        set(CASE_ID "reg_waves_c${CONDITION_NUM}")
        seastack_ctest_name(regression oswec "${CASE_ID}" RUN CONDITION_CTEST_NAME)
        seastack_ctest_name(regression oswec "${CASE_ID}" REFERENCE CONDITION_REF_CTEST_NAME)
        seastack_fixture_regression_condition(oswec reg_waves ${CONDITION_NUM} FIXTURE_FILE)
        set(FILE_REF ${SEASTACK_BUILD_DATA}/reference_data/oswec/ss_ref_oswec_reg_waves_${CONDITION_NUM}.txt)
        set(FILE_RST results/tests/regression/oswec/results_oswec_reg_waves_${CONDITION_NUM}.txt)

        add_test(
            NAME ${CONDITION_CTEST_NAME}
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_oswec_reg_waves>"
            COMMAND $<TARGET_FILE:test_oswec_reg_waves> --condition ${CONDITION_NUM} --no_gui --no_plot)

        set_tests_properties(
            ${CONDITION_CTEST_NAME}
            PROPERTIES
            LABELS "regression;oswec;execute;oswec_reg_waves_per_condition"
            FIXTURES_SETUP ${FIXTURE_FILE}
            ENVIRONMENT "SEASTACK_DATA_DIR=${SEASTACK_BUILD_DATA}"
        )

        add_test(
            NAME ${CONDITION_REF_CTEST_NAME}
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_oswec_reg_waves>"
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/regression/oswec/compare_oswec_reg_waves.py ${FILE_REF} $<TARGET_FILE_DIR:test_oswec_reg_waves>/${FILE_RST} --condition ${CONDITION_NUM}
        )

        if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
            set_tests_properties(
                ${CONDITION_REF_CTEST_NAME}
                PROPERTIES
                LABELS "regression;oswec;reference;oswec_reg_waves_per_condition"
                FIXTURES_REQUIRED ${FIXTURE_FILE}
                ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs"
                ENVIRONMENT "SEASTACK_BUILD_DIR=${CMAKE_BINARY_DIR}"
                SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
            )
        else()
            set_tests_properties(
                ${CONDITION_REF_CTEST_NAME}
                PROPERTIES
                LABELS "regression;oswec;reference;oswec_reg_waves_per_condition"
                FIXTURES_REQUIRED ${FIXTURE_FILE}
                ENVIRONMENT "PATH=${Python3_ROOT_DIR};SEASTACK_BUILD_DIR=${CMAKE_BINARY_DIR}"
                SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
            )
        endif()
    endforeach()
endif()

add_executable(test_sphere_reg_waves_full sphere/test_sphere_reg_waves.cpp)
target_compile_definitions(test_sphere_reg_waves_full PRIVATE
    "REFERENCE_FILE_NAME=\"${SEASTACK_BUILD_DATA}/reference_data/sphere/ss_ref_sphere_reg_waves_1.txt\""
    "RESULTS_DIR_NAME=\"verification/sphere_rao_sweep/histories\""
    "RESULTS_FILE_NAME=\"results_sphere_reg_waves\""
)
target_link_libraries(test_sphere_reg_waves_full PRIVATE SEAStack::ChronoAdapter)
target_compile_features(test_sphere_reg_waves_full PRIVATE ${SEASTACK_CXX_STANDARD})
if(MSVC)
    set_target_properties(test_sphere_reg_waves_full PROPERTIES VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_sphere_reg_waves_full>")
endif()
add_executable(test_oswec_reg_waves_full oswec/test_oswec_reg_waves.cpp)
target_compile_definitions(test_oswec_reg_waves_full PRIVATE
    "REFERENCE_FILE_NAME=\"${SEASTACK_BUILD_DATA}/reference_data/oswec/ss_ref_oswec_reg_waves_1.txt\""
    "RESULTS_DIR_NAME=\"verification/oswec_rao_sweep/histories\""
    "RESULTS_FILE_NAME=\"results_oswec_reg_waves\""
)
target_link_libraries(test_oswec_reg_waves_full PRIVATE SEAStack::ChronoAdapter)
target_compile_features(test_oswec_reg_waves_full PRIVATE ${SEASTACK_CXX_STANDARD})
if(MSVC)
    set_target_properties(test_oswec_reg_waves_full PROPERTIES VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:test_oswec_reg_waves_full>")
endif()

# Constant-coefficient radiation through the real run_seastack / RunSingleCase
# funnel: on-grid success and off-grid configuration rejection before stepping.
if(TARGET run_seastack AND SEASTACK_ENABLE_CHRONO)
    add_test(
        NAME test_constant_coefficients_funnel
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_constant_coefficients_funnel.py"
            --exe $<TARGET_FILE:run_seastack>
    )
    set_tests_properties(test_constant_coefficients_funnel PROPERTIES
        LABELS "regression;chrono;rm3;execute"
        COST 5
    )
    if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
        get_filename_component(_cc_funnel_pydir "${Python3_EXECUTABLE}" DIRECTORY)
        set(_cc_funnel_run_dirs
            "$<TARGET_FILE_DIR:run_seastack>" "${_cc_funnel_pydir}")
        if(TARGET Chrono::Chrono_core)
            list(APPEND _cc_funnel_run_dirs "$<TARGET_FILE_DIR:Chrono::Chrono_core>")
        endif()
        if(TARGET hdf5::hdf5-shared)
            list(APPEND _cc_funnel_run_dirs "$<TARGET_FILE_DIR:hdf5::hdf5-shared>")
        elseif(TARGET HDF5::HDF5)
            list(APPEND _cc_funnel_run_dirs "$<TARGET_FILE_DIR:HDF5::HDF5>")
        endif()
        if(VSG_DLL_DIR)
            list(APPEND _cc_funnel_run_dirs "${VSG_DLL_DIR}")
        endif()
        if(SEASTACK_ENABLE_MOORING AND TARGET moordyn)
            list(APPEND _cc_funnel_run_dirs "$<TARGET_FILE_DIR:moordyn>")
        endif()
        list(JOIN _cc_funnel_run_dirs "|" _cc_funnel_run_path)
        set_tests_properties(test_constant_coefficients_funnel PROPERTIES
            ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
    endif()

    # Initial body velocity from the model YAML (initial_linear_velocity):
    # IEA sphere decay from equilibrium vs from an offset.
    add_test(
        NAME test_initial_velocity
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_initial_velocity.py"
            --exe $<TARGET_FILE:run_seastack>
    )
    set_tests_properties(test_initial_velocity PROPERTIES
        LABELS "regression;chrono;sphere;execute"
        COST 5
        SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
    )
    if(TARGET seastack_hydro_io)
        add_test(NAME test_hydro_integrity
            COMMAND ${Python3_EXECUTABLE}
                "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_hydro_integrity.py"
                --exe $<TARGET_FILE:run_seastack> $<$<BOOL:${SEASTACK_ENABLE_MOORING}>:--mooring>
            COMMAND_EXPAND_LISTS)
        set_tests_properties(test_hydro_integrity PROPERTIES LABELS "regression;chrono;rm3;execute" COST 10)
        if(WIN32)
            set_tests_properties(test_hydro_integrity PROPERTIES
                ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}"
                ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin")
        endif()
    endif()
    if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
        # numpy / h5py from a conda Python need its DLL folders on PATH.
        set_tests_properties(test_initial_velocity PROPERTIES
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs")
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
        set_tests_properties(test_initial_velocity PROPERTIES
            ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
    endif()

    # Runtime parameter changes (--schedule): RM3 TSDA and OSWEC RSDA PTO
    # damping; bit-identical functor swap, reruns and /events.
    add_test(
        NAME test_runtime_schedule
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_runtime_schedule.py"
            --exe $<TARGET_FILE:run_seastack>
    )
    set_tests_properties(test_runtime_schedule PROPERTIES
        LABELS "regression;chrono;rm3;oswec;execute"
        COST 10
        SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
    )
    if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
        set_tests_properties(test_runtime_schedule PROPERTIES
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs")
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
        set_tests_properties(test_runtime_schedule PROPERTIES
            ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
    endif()

    # Live wave height through --schedule (PR-5): same-height schedule is
    # bit-identical, halved height halves the steady response (FD and IRF),
    # NLFK reruns, /events.
    add_test(
        NAME test_runtime_waves
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_runtime_waves.py"
            --exe $<TARGET_FILE:run_seastack>
    )
    set_tests_properties(test_runtime_waves PROPERTIES
        LABELS "regression;chrono;rm3;sphere;execute"
        COST 10
        SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
    )
    if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
        set_tests_properties(test_runtime_waves PROPERTIES
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs")
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
        set_tests_properties(test_runtime_waves PROPERTIES
            ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
    endif()

    # Live wave period and direction through --schedule (PR-5): layered paths
    # match the unchanged run, a turned sea has the excitation of a run started
    # there (FD, IRF), a period change reaches the new steady state, and every
    # refused case stops the run with its reason.
    add_test(
        NAME test_runtime_sea_state
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_runtime_sea_state.py"
            --exe $<TARGET_FILE:run_seastack>
    )
    set_tests_properties(test_runtime_sea_state PROPERTIES
        LABELS "regression;chrono;rm3;sphere;oswec;execute"
        COST 10
        SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
    )
    if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
        set_tests_properties(test_runtime_sea_state PROPERTIES
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs")
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
        set_tests_properties(test_runtime_sea_state PROPERTIES
            ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
    endif()

    # Input provenance in results files: SHA-256 digests of the embedded YAML,
    # embedded setup/hydro text, wave summary values or statuses, campaign cell.
    add_test(
        NAME test_results_provenance
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_results_provenance.py"
            --exe $<TARGET_FILE:run_seastack>
    )
    set_tests_properties(test_results_provenance PROPERTIES
        LABELS "regression;chrono;rm3;execute"
        COST 5
        SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
    )
    if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
        set_tests_properties(test_results_provenance PROPERTIES
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs")
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
        set_tests_properties(test_results_provenance PROPERTIES
            ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
    endif()

    # Simulation time step and end time from the parsed simulation YAML: values
    # as written, default end time, malformed values and conflicting steps.
    add_test(
        NAME test_simulation_timing
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_simulation_timing.py"
            --exe $<TARGET_FILE:run_seastack>
    )
    set_tests_properties(test_simulation_timing PROPERTIES
        LABELS "regression;chrono;rm3;execute"
        COST 5
        SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
    )
    if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
        set_tests_properties(test_simulation_timing PROPERTIES
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs")
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
        set_tests_properties(test_simulation_timing PROPERTIES
            ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
    endif()

    # Input checks that stop a run before the first step (excitation IRF lags and
    # headings, campaign axes on a fixed sea, hydro value tokens), with controls.
    add_test(
        NAME test_input_checks
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_input_checks.py"
            --exe $<TARGET_FILE:run_seastack>
    )
    set_tests_properties(test_input_checks PROPERTIES
        LABELS "regression;chrono;rm3;execute"
        COST 5
        SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
    )
    if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
        set_tests_properties(test_input_checks PROPERTIES
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs")
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
        set_tests_properties(test_input_checks PROPERTIES
            ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
    endif()

    # Campaign configuration and attribution: effective setup in serial and
    # parallel cells, cell identity and names, seed and direction labels,
    # completeness, AEP coverage and the summary's completeness marker.
    add_test(
        NAME test_campaign_attribution
        COMMAND ${Python3_EXECUTABLE}
            "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_campaign_attribution.py"
            --exe $<TARGET_FILE:run_seastack>
    )
    set_tests_properties(test_campaign_attribution PROPERTIES
        LABELS "regression;chrono;rm3;execute"
        COST 5
        SKIP_RETURN_CODE ${SEASTACK_SKIP_MISSING_PYTHON_DEPS}
    )
    if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.22")
        set_tests_properties(test_campaign_attribution PROPERTIES
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${Python3_ROOT_DIR};PATH=path_list_prepend:${Python3_ROOT_DIR}/Library/bin;PATH=path_list_prepend:${Python3_ROOT_DIR}/DLLs")
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
        set_tests_properties(test_campaign_attribution PROPERTIES
            ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
    endif()

    # External controller (preview) through run_seastack: YAML mistakes, bad
    # step() returns, process failures, print forwarding and cost per tick.
    # Standard-library Python only.
    if(TARGET seastack_external)
        add_test(
            NAME test_controller_robustness
            COMMAND ${Python3_EXECUTABLE}
                "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_controller_robustness.py"
                --exe $<TARGET_FILE:run_seastack>
        )
        set_tests_properties(test_controller_robustness PROPERTIES
            LABELS "external;chrono;execute"
            COST 10
        )
        if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
            set_tests_properties(test_controller_robustness PROPERTIES
                ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
        endif()

        # Crane demo: 15 s lift_baseline and lift_3dmc runs; finite output,
        # tension-only rope, 3D-MC tip error well below open loop.
        add_test(
            NAME test_crane_lift
            COMMAND ${Python3_EXECUTABLE}
                "${CMAKE_SOURCE_DIR}/tests/regression/run_seastack/test_crane_lift.py"
                --exe $<TARGET_FILE:run_seastack>
        )
        set_tests_properties(test_crane_lift PROPERTIES
            LABELS "external;chrono;execute"
            COST 15
        )
        if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
            set_tests_properties(test_crane_lift PROPERTIES
                ENVIRONMENT "SEASTACK_RUN_DLL_DIRS=${_cc_funnel_run_path}")
        endif()
    endif()
endif()

# Includes the long-duration mode. Timeouts detect hangs, not performance regressions.
seastack_set_suite_timeout(1800)
