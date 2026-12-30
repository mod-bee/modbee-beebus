# The library's tests: several nodes in one process on a simulated bus, with
# a clock the tests drive. No framework is fetched; check.h is the runner.

add_executable(beebus_tests
    test_main.cpp
    sim_bus.cpp
    test_frames.cpp
    test_tunnel.cpp
    test_topics.cpp
    test_bulk.cpp
    test_ring.cpp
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
    frame_debug_shows_bulk
    ring_registers_and_topics
    ring_member_lost_soon_after_forming
    operation_larger_than_link_given_up
    tunnel_open_refuse_close
    tunnel_channels_run_out
    tunnel_100k_both_ways_under_loss
    tunnel_peer_lost
    tunnel_to_restarted_node
    tunnel_flow_control
    topic_served_removed_and_served_again
    topic_lists_replaced_on_running_node
    topic_lists_of_hundreds_replaced_on_running_node
    topic_refused_then_announced_is_subscribed
    topic_subscriber_restarts
    topic_flows_after_bulk
    topic_list_fetched_once
    bulk_others_stand_back
    bulk_lapses_and_is_capped
    tunnel_throughput
    tunnel_over_radio
    tunnel_over_radio_1200
    tunnel_over_mesh
    tunnel_over_radio_clean
    tunnel_over_packet_limit
    tunnel_over_packet_limit_slow
    bystander_waits_for_long_answers_over_radio
    lost_token_regenerated
    lost_token_regenerated_over_radio
    window_counts_spread_once
    passed_over_member_rejoins
    passed_over_member_rejoins_over_radio
    late_node_joins_without_solicitation
    late_node_joins_without_solicitation_over_radio
    answer_gap_over_repeating_radio
    late_node_joins_over_datagrams
    second_token_let_go_over_radio
)
foreach(name IN LISTS BEEBUS_TEST_NAMES)
    add_test(NAME ${name} COMMAND beebus_tests ${name})
endforeach()
