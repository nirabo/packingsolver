# Characterization tests for the six CLI binaries. They invoke the built
# executables directly so the tests always exercise the tree under test.
set(CLI_TEST_DIR ${CMAKE_CURRENT_SOURCE_DIR})
set(CLI_EXPECTED_DIR ${CMAKE_CURRENT_SOURCE_DIR}/expected)

function(add_cli_golden_test name family case)
    add_test(NAME "Cli.${name}"
        COMMAND ${CMAKE_COMMAND}
            -DBINARY=$<TARGET_FILE:PackingSolver_${family}_main>
            -DFAMILY=${family}
            -DCASE=${case}
            -DEXPECTED_DIR=${CLI_EXPECTED_DIR}
            -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/${name}
            -P ${CLI_TEST_DIR}/run_cli_test.cmake)
endfunction()

function(add_cli_smoke_test family arg1 arg2)
    add_test(NAME "Cli.${family}.Smoke"
        COMMAND ${CMAKE_COMMAND}
            -DBINARY=$<TARGET_FILE:PackingSolver_${family}_main>
            -DFAMILY=${family}
            -DCASE=smoke
            -DARG1=${arg1}
            -DARG2=${arg2}
            -DEXPECTED_DIR=${CLI_EXPECTED_DIR}
            -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/${family}.Smoke
            -P ${CLI_TEST_DIR}/run_cli_test.cmake)
endfunction()

foreach(family box boxstacks rectangle rectangleguillotine irregular onedimensional)
    add_cli_golden_test("${family}.ShortHelp" ${family} short-help)
    add_cli_golden_test("${family}.LongHelp" ${family} long-help)
    add_cli_golden_test("${family}.MissingInput" ${family} missing)
endforeach()

function(add_cli_options_test family arg1 arg2)
    set(extra_args "")
    if(ARGN)
        string(REPLACE ";" "|" extra_args "${ARGN}")
    endif()
    add_test(NAME "Cli.${family}.Options"
        COMMAND ${CMAKE_COMMAND}
            -DBINARY=$<TARGET_FILE:PackingSolver_${family}_main>
            -DFAMILY=${family}
            -DCASE=options
            -DARG1=${arg1}
            -DARG2=${arg2}
            -DEXTRA_ARGS=${extra_args}
            -DEXPECTED_DIR=${CLI_EXPECTED_DIR}
            -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/${family}.Options
            -P ${CLI_TEST_DIR}/run_cli_test.cmake)
endfunction()

add_cli_smoke_test(box --items ${PROJECT_SOURCE_DIR}/data/box/tests/open_dimension_x_4_different_items_xz)
add_cli_smoke_test(boxstacks --items ${PROJECT_SOURCE_DIR}/data/boxstacks/tests/bin_packing_lift_item_dimensions)
add_cli_smoke_test(rectangle --items ${PROJECT_SOURCE_DIR}/data/rectangle/tests/knapsack_all_items_fit_exactly)
add_cli_smoke_test(rectangleguillotine --items ${PROJECT_SOURCE_DIR}/data/rectangleguillotine/tests/knapsack_uo)
add_cli_smoke_test(irregular --input ${PROJECT_SOURCE_DIR}/data/irregular/tests/bin_packing_squares.json)
add_cli_smoke_test(onedimensional --items ${PROJECT_SOURCE_DIR}/data/onedimensional/tests/bin_packing_item_item_minimum_spacing)

add_cli_options_test(box --items ${PROJECT_SOURCE_DIR}/data/box/tests/open_dimension_x_4_different_items_xz)
add_cli_options_test(boxstacks --items ${PROJECT_SOURCE_DIR}/data/boxstacks/tests/bin_packing_lift_item_dimensions)
add_cli_options_test(rectangle --items ${PROJECT_SOURCE_DIR}/data/rectangle/tests/knapsack_all_items_fit_exactly)
add_cli_options_test(rectangleguillotine --items ${PROJECT_SOURCE_DIR}/data/rectangleguillotine/tests/knapsack_uo --seed 0 --use-tree-search 1)
add_cli_options_test(irregular --input ${PROJECT_SOURCE_DIR}/data/irregular/tests/bin_packing_squares.json --item-item-minimum-spacing 0 --seed 0 --use-tree-search 1 --continuous-rotations)
add_cli_options_test(onedimensional --items ${PROJECT_SOURCE_DIR}/data/onedimensional/tests/bin_packing_item_item_minimum_spacing --multiple-choice-knapsack-maximum-size 1000000)

add_executable(PackingSolver_cli_args_test cli_args_test.cpp)
target_include_directories(PackingSolver_cli_args_test PRIVATE
    ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(PackingSolver_cli_args_test
    PackingSolver_box
    Boost::filesystem
    Boost::program_options
    GTest::gtest_main)
gtest_discover_tests(PackingSolver_cli_args_test
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR})

add_executable(PackingSolver_cli_input_test cli_input_test.cpp)
target_include_directories(PackingSolver_cli_input_test PRIVATE
    ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(PackingSolver_cli_input_test
    PackingSolver_box
    Boost::filesystem
    Boost::program_options
    GTest::gtest_main)
gtest_discover_tests(PackingSolver_cli_input_test
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR})

add_executable(PackingSolver_cli_driver_test cli_driver_test.cpp)
target_include_directories(PackingSolver_cli_driver_test PRIVATE
    ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(PackingSolver_cli_driver_test
    PackingSolver_box
    Boost::filesystem
    Boost::program_options
    GTest::gtest_main)
gtest_discover_tests(PackingSolver_cli_driver_test
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR})
