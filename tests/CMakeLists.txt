# Every test is a plain program with a hard time limit. Exit code 77 = a local file is missing, reported as "Skipped".
function(g1_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE g1_control)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
  target_compile_definitions(${name} PRIVATE SOURCE_DIR="${CMAKE_SOURCE_DIR}")
endfunction()
function(g1_run name)  # NAME PROGRAM [ARGUMENT...]
  add_test(NAME ${name} COMMAND timeout -k 5 60 ${ARGN})
  set_tests_properties(${name} PROPERTIES SKIP_RETURN_CODE 77)
endfunction()

foreach(name test_config test_console test_gamepad test_fsm)
  g1_test(${name})
  g1_run(${name} $<TARGET_FILE:${name}>)
endforeach()
g1_test(test_policy)
g1_run(test_policy $<TARGET_FILE:test_policy> basic)  # fails without the policy file
g1_run(test_policy_reference $<TARGET_FILE:test_policy> reference)  # "Skipped" without the recorded training steps

# These use DDS domain 1 on lo, one at a time.
g1_test(test_io)
g1_run(test_io $<TARGET_FILE:test_io>)
g1_test(test_authority)  # fake motion and locomotion services; no robot
g1_run(authority_release $<TARGET_FILE:test_authority> release)
g1_run(authority_return $<TARGET_FILE:test_authority> return)
g1_test(test_loopback)
set(loopback_tests test_io authority_release authority_return)
foreach(scenario normal start_checks policy_faults state_faults foreign_command gamepad stop_during_inference blocked_terminal blocked_pipe)
  g1_run(loopback_${scenario} $<TARGET_FILE:test_loopback> ${scenario})
  list(APPEND loopback_tests loopback_${scenario})
endforeach()
g1_test(test_tools)
g1_run(test_tools $<TARGET_FILE:test_tools> $<TARGET_FILE:g1_diagnostics>)
list(APPEND loopback_tests test_tools)
g1_run(tools_are_read_only bash ${CMAKE_CURRENT_SOURCE_DIR}/test_no_sending_code.sh ${CMAKE_BINARY_DIR})
set_tests_properties(${loopback_tests} PROPERTIES RESOURCE_LOCK dds_domain_1)
g1_run(test_libraries bash ${CMAKE_CURRENT_SOURCE_DIR}/test_libraries.sh ${CMAKE_BINARY_DIR} ${DDS_LIB})
