# Characterization harness for the six packingsolver command-line drivers.
#
# Modes:
#   short-help / long-help / missing - compare stdout, stderr and exit code to goldens.
#   smoke                            - run a fixture deterministically and validate the JSON output.

if(NOT DEFINED BINARY OR NOT DEFINED FAMILY OR NOT DEFINED CASE
        OR NOT DEFINED EXPECTED_DIR OR NOT DEFINED WORK_DIR)
    message(FATAL_ERROR "run_cli_test.cmake requires BINARY, FAMILY, CASE, EXPECTED_DIR and WORK_DIR")
endif()

file(MAKE_DIRECTORY "${WORK_DIR}")
set(stdout_path "${WORK_DIR}/stdout")
set(stderr_path "${WORK_DIR}/stderr")

if(CASE STREQUAL "smoke" OR CASE STREQUAL "options")
    if(NOT DEFINED ARG1 OR NOT DEFINED ARG2)
        message(FATAL_ERROR "${CASE} case requires ARG1 and ARG2")
    endif()
    set(output_path "${WORK_DIR}/output.json")
    set(certificate_path "${WORK_DIR}/certificate.csv")
    file(REMOVE "${output_path}" "${certificate_path}")
    set(extra_args)
    if(CASE STREQUAL "options")
        set(extra_args
            "--memory-limit" "512"
            "--reduce" "0"
            "--linear-programming-solver" "CLP"
            "--certificate" "${certificate_path}")
        if(DEFINED EXTRA_ARGS AND NOT EXTRA_ARGS STREQUAL "")
            string(REPLACE "|" ";" _extra_args "${EXTRA_ARGS}")
            list(APPEND extra_args ${_extra_args})
        endif()
    endif()
    execute_process(
        COMMAND "${BINARY}"
            "${ARG1}" "${ARG2}"
            "--optimization-mode" "not-anytime-deterministic"
            "--verbosity-level" "0"
            "--output" "${output_path}"
            ${extra_args}
        RESULT_VARIABLE result
        OUTPUT_VARIABLE stdout
        ERROR_VARIABLE stderr)
    if(NOT "${result}" STREQUAL "0")
        message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: expected exit 0, got '${result}'\nstdout:\n${stdout}\nstderr:\n${stderr}")
    endif()
    if(NOT "${stdout}" STREQUAL "")
        message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: expected empty stdout, got\n${stdout}")
    endif()
    if(NOT "${stderr}" STREQUAL "")
        message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: expected empty stderr, got\n${stderr}")
    endif()
    if(NOT EXISTS "${output_path}")
        message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: expected output JSON at '${output_path}'")
    endif()
    file(SIZE "${output_path}" json_size)
    if(json_size EQUAL 0)
        message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: output JSON is empty")
    endif()
    file(READ "${output_path}" json)
    string(JSON json_type ERROR_VARIABLE json_error TYPE "${json}")
    if(NOT json_error STREQUAL "" AND NOT json_error STREQUAL "NOTFOUND")
        message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: output is not valid JSON: ${json_error}")
    endif()
    if(NOT json_type STREQUAL "OBJECT")
        message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: expected JSON object, got '${json_type}'")
    endif()
    foreach(member Output IntermediaryOutputs Parameters)
        string(JSON member_type ERROR_VARIABLE member_error TYPE "${json}" "${member}")
        if(NOT member_error STREQUAL "" AND NOT member_error STREQUAL "NOTFOUND")
            message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: missing JSON member '${member}': ${member_error}")
        endif()
        if(member STREQUAL "IntermediaryOutputs")
            set(expected_type ARRAY)
        else()
            set(expected_type OBJECT)
        endif()
        if(NOT member_type STREQUAL "${expected_type}")
            message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: member '${member}' has type '${member_type}', expected '${expected_type}'")
        endif()
    endforeach()
    if(CASE STREQUAL "options")
        if(NOT EXISTS "${certificate_path}")
            message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: expected certificate at '${certificate_path}'")
        endif()
        file(SIZE "${certificate_path}" certificate_size)
        if(certificate_size EQUAL 0)
            message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: certificate is empty")
        endif()
    endif()
    message(STATUS "Cli.${FAMILY}.${CASE}: valid JSON output (${json_size} bytes)")
    return()
endif()

if(CASE STREQUAL "short-help")
    execute_process(
        COMMAND "${BINARY}" "-h"
        RESULT_VARIABLE result
        OUTPUT_VARIABLE stdout
        ERROR_VARIABLE stderr)
    set(expected_stdout "${EXPECTED_DIR}/${FAMILY}-short-help.stdout")
    set(expected_stderr "${EXPECTED_DIR}/${FAMILY}-short-help.stderr")
    set(expected_exit 1)
elseif(CASE STREQUAL "long-help")
    execute_process(
        COMMAND "${BINARY}" "--help"
        RESULT_VARIABLE result
        OUTPUT_VARIABLE stdout
        ERROR_VARIABLE stderr)
    set(expected_stdout "${EXPECTED_DIR}/${FAMILY}-long-help.stdout")
    set(expected_stderr "${EXPECTED_DIR}/${FAMILY}-long-help.stderr")
    set(expected_exit 1)
elseif(CASE STREQUAL "missing")
    execute_process(
        COMMAND "${BINARY}"
        RESULT_VARIABLE result
        OUTPUT_VARIABLE stdout
        ERROR_VARIABLE stderr)
    set(expected_stdout "${EXPECTED_DIR}/${FAMILY}-missing.stdout")
    set(expected_stderr "${EXPECTED_DIR}/${FAMILY}-missing.stderr")
    set(expected_exit 1)
else()
    message(FATAL_ERROR "unknown CASE '${CASE}'")
endif()

if(NOT "${result}" STREQUAL "${expected_exit}")
    message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: expected exit ${expected_exit}, got '${result}'")
endif()
file(READ "${expected_stdout}" expected_stdout_text)
if(NOT "${stdout}" STREQUAL "${expected_stdout_text}")
    file(WRITE "${stdout_path}" "${stdout}")
    message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: stdout differs from '${expected_stdout}' (actual: '${stdout_path}')")
endif()
file(READ "${expected_stderr}" expected_stderr_text)
if(NOT "${stderr}" STREQUAL "${expected_stderr_text}")
    file(WRITE "${stderr_path}" "${stderr}")
    message(FATAL_ERROR "Cli.${FAMILY}.${CASE}: stderr differs from '${expected_stderr}' (actual: '${stderr_path}')")
endif()
message(STATUS "Cli.${FAMILY}.${CASE}: matched goldens")
