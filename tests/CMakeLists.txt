# The library's tests: several nodes in one process on a simulated bus, with
# a clock the tests drive. No framework is fetched; check.h is the runner.

add_executable(beebus_tests
    test_main.cpp
    sim_bus.cpp
    test_frames.cpp
    test_topics.cpp
)
target_link_libraries(beebus_tests PRIVATE beebus)
target_include_directories(beebus_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

if(MSVC)
    target_compile_options(beebus_tests PRIVATE /W4)
else()
    target_compile_options(beebus_tests PRIVATE -Wall -Wextra)
endif()

# One CTest entry per test, so a failure names itself.
set(BEEBUS_TEST_NAMES
    frame_codec_two_large_sections
    frame_full_size_received
    frame_over_old_limit_round_trips
    ring_registers_and_topics
    topic_served_removed_and_served_again
    topic_lists_replaced_on_running_node
)
foreach(name IN LISTS BEEBUS_TEST_NAMES)
    add_test(NAME ${name} COMMAND beebus_tests ${name})
endforeach()
