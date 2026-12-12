# Builds a target that must be rejected by a concept at the point of use, and
# requires the diagnostic to say so. The near-miss it builds failed to compile
# before the concepts were tightened too, deep inside the seed generator, so a
# check that only asks whether the build failed would pass on the old concepts.

foreach (required BUILD_DIR TARGET)
    if (NOT DEFINED ${required})
        message(FATAL_ERROR "expect_concept_rejection.cmake requires -D${required}")
    endif ()
endforeach ()

set(config_arguments "")
if (CONFIG)
    set(config_arguments --config "${CONFIG}")
endif ()

execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${BUILD_DIR}" --target "${TARGET}" ${config_arguments}
    OUTPUT_VARIABLE build_stdout
    ERROR_VARIABLE build_stderr
    RESULT_VARIABLE build_result)
set(report "${build_stdout}${build_stderr}")

if (build_result EQUAL 0)
    message(FATAL_ERROR "${TARGET} compiled; the concept accepted the near-miss\n${report}")
endif ()
if (report MATCHES "No such file or directory|file not found")
    message(FATAL_ERROR
        "${TARGET} failed on a missing header rather than on the concept; "
        "its include plumbing is broken\n${report}")
endif ()
if (NOT report MATCHES
        "template constraint failure|constraints not satisfied|does not satisfy|associated constraints are not satisfied")
    message(FATAL_ERROR "${TARGET} failed without naming an unsatisfied constraint\n${report}")
endif ()
string(FIND "${report}" "halton_seed_generator" deep_frame)
if (NOT deep_frame EQUAL -1)
    message(FATAL_ERROR
        "${TARGET} was rejected inside halton_seed_generator rather than at the point of use\n${report}")
endif ()
