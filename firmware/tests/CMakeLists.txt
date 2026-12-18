cmake_minimum_required(VERSION 3.16)

project(stackchan_firmware_tests LANGUAGES CXX)

enable_testing()

add_executable(motion_math_test
    motion_math_test.cpp
    ../main/stackchan/motion/motion_math.cpp
)

target_include_directories(motion_math_test PRIVATE
    ../main
)

target_compile_features(motion_math_test PRIVATE cxx_std_17)

add_test(NAME motion_math_test COMMAND $<TARGET_FILE:motion_math_test>)

add_executable(timed_servo_move_test timed_servo_move_test.cpp)
target_include_directories(timed_servo_move_test PRIVATE ../main)
target_compile_features(timed_servo_move_test PRIVATE cxx_std_17)
add_test(NAME timed_servo_move_test COMMAND $<TARGET_FILE:timed_servo_move_test>)

add_executable(speech_mouth_test speech_mouth_test.cpp)
target_include_directories(speech_mouth_test PRIVATE ../main)
target_compile_features(speech_mouth_test PRIVATE cxx_std_17)
add_test(NAME speech_mouth_test COMMAND $<TARGET_FILE:speech_mouth_test>)

add_executable(motion_completion_test motion_completion_test.cpp)
target_include_directories(motion_completion_test PRIVATE ../main)
target_compile_features(motion_completion_test PRIVATE cxx_std_17)
add_test(NAME motion_completion_test COMMAND $<TARGET_FILE:motion_completion_test>)

add_executable(event_timer_test event_timer_test.cpp)
target_include_directories(event_timer_test PRIVATE ../main)
target_compile_features(event_timer_test PRIVATE cxx_std_17)
add_test(NAME event_timer_test COMMAND $<TARGET_FILE:event_timer_test>)

add_executable(speech_effects_test speech_effects_test.cpp)
target_include_directories(speech_effects_test PRIVATE ../main)
target_compile_features(speech_effects_test PRIVATE cxx_std_17)
add_test(NAME speech_effects_test COMMAND $<TARGET_FILE:speech_effects_test>)

add_executable(server_endpoint_test server_endpoint_test.cpp)
target_include_directories(server_endpoint_test PRIVATE ../main)
target_compile_features(server_endpoint_test PRIVATE cxx_std_17)
add_test(NAME server_endpoint_test COMMAND $<TARGET_FILE:server_endpoint_test>)

add_executable(server_boot_policy_test server_boot_policy_test.cpp)
target_include_directories(server_boot_policy_test PRIVATE ../main)
target_compile_features(server_boot_policy_test PRIVATE cxx_std_17)
add_test(NAME server_boot_policy_test COMMAND $<TARGET_FILE:server_boot_policy_test>)

add_executable(servo_reply_parser_test servo_reply_parser_test.cpp)
target_include_directories(servo_reply_parser_test PRIVATE ../main/hal/drivers/FTServo_Arduino/src)
target_compile_features(servo_reply_parser_test PRIVATE cxx_std_17)
add_test(NAME servo_reply_parser_test COMMAND $<TARGET_FILE:servo_reply_parser_test>)

add_executable(tracking_step_test tracking_step_test.cpp)
target_include_directories(tracking_step_test PRIVATE ../main/stackchan/motion)
target_compile_features(tracking_step_test PRIVATE cxx_std_17)
add_test(NAME tracking_step_test COMMAND $<TARGET_FILE:tracking_step_test>)

add_executable(perception_mailbox_test perception_mailbox_test.cpp)
target_include_directories(perception_mailbox_test PRIVATE ../main/stackchan/port_stage1)
target_compile_features(perception_mailbox_test PRIVATE cxx_std_17)
add_test(NAME perception_mailbox_test COMMAND $<TARGET_FILE:perception_mailbox_test>)

add_executable(face_filter_guard_test face_filter_guard_test.cpp)
target_include_directories(face_filter_guard_test PRIVATE ../main/stackchan/port_stage1)
target_compile_features(face_filter_guard_test PRIVATE cxx_std_17)
add_test(NAME face_filter_guard_test COMMAND $<TARGET_FILE:face_filter_guard_test>)


add_executable(charge_protection_test charge_protection_test.cpp)
target_include_directories(charge_protection_test PRIVATE ../main)
target_compile_features(charge_protection_test PRIVATE cxx_std_17)
add_test(NAME charge_protection_test COMMAND $<TARGET_FILE:charge_protection_test>)

add_executable(low_battery_test low_battery_test.cpp)
target_include_directories(low_battery_test PRIVATE ../main)
target_compile_features(low_battery_test PRIVATE cxx_std_17)
add_test(NAME low_battery_test COMMAND $<TARGET_FILE:low_battery_test>)

add_executable(random_led_test random_led_test.cpp)
target_include_directories(random_led_test PRIVATE ../main)
target_compile_features(random_led_test PRIVATE cxx_std_20)
add_test(NAME random_led_test COMMAND $<TARGET_FILE:random_led_test>)

add_executable(conversation_lighting_request_test conversation_lighting_request_test.cpp)
target_include_directories(conversation_lighting_request_test PRIVATE ../main)
target_compile_features(conversation_lighting_request_test PRIVATE cxx_std_17)
add_test(NAME conversation_lighting_request_test COMMAND $<TARGET_FILE:conversation_lighting_request_test>)

# The lifecycle test shares the pinned firmware dependency's real header.
# Standalone host-only checkouts may not have fetched that dependency yet.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../xiaozhi-esp32/main/speech_event_lifecycle.h")
    add_executable(speech_event_lifecycle_test speech_event_lifecycle_test.cpp)
    target_include_directories(speech_event_lifecycle_test PRIVATE ../main ../xiaozhi-esp32/main)
    target_compile_features(speech_event_lifecycle_test PRIVATE cxx_std_17)
    add_test(NAME speech_event_lifecycle_test COMMAND $<TARGET_FILE:speech_event_lifecycle_test>)
endif()

add_executable(event_manager_test event_manager_test.cpp)
target_include_directories(event_manager_test PRIVATE ../main)
target_compile_features(event_manager_test PRIVATE cxx_std_17)
add_test(NAME event_manager_test COMMAND $<TARGET_FILE:event_manager_test>)

# Draft common lifecycle core; keep the existing automatic-event tests intact.
add_executable(event_lifecycle_core_test event_lifecycle_core_test.cpp)
target_include_directories(event_lifecycle_core_test PRIVATE ../main)
target_compile_features(event_lifecycle_core_test PRIVATE cxx_std_17)
add_test(NAME event_lifecycle_core_test COMMAND $<TARGET_FILE:event_lifecycle_core_test>)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../xiaozhi-esp32/main/speech_event_lifecycle.h")
    add_executable(managed_speech_event_test managed_speech_event_test.cpp)
    target_include_directories(managed_speech_event_test PRIVATE ../main ../xiaozhi-esp32/main)
    target_compile_features(managed_speech_event_test PRIVATE cxx_std_17)
    add_test(NAME managed_speech_event_test COMMAND $<TARGET_FILE:managed_speech_event_test>)
endif()

add_executable(manual_sleep_event_test manual_sleep_event_test.cpp)
target_include_directories(manual_sleep_event_test PRIVATE ../main)
target_compile_features(manual_sleep_event_test PRIVATE cxx_std_17)
add_test(NAME manual_sleep_event_test COMMAND $<TARGET_FILE:manual_sleep_event_test>)

add_executable(controller_events_test controller_events_test.cpp)
target_include_directories(controller_events_test PRIVATE ../main)
target_compile_features(controller_events_test PRIVATE cxx_std_17)
add_test(NAME controller_events_test COMMAND $<TARGET_FILE:controller_events_test>)

find_package(Threads REQUIRED)
add_executable(external_event_test external_event_test.cpp)
target_include_directories(external_event_test PRIVATE ../main)
target_compile_features(external_event_test PRIVATE cxx_std_17)
target_link_libraries(external_event_test PRIVATE Threads::Threads)
add_test(NAME external_event_test COMMAND $<TARGET_FILE:external_event_test>)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../xiaozhi-esp32/main/network_manager.h")
    add_executable(network_manager_test network_manager_test.cpp)
    target_include_directories(network_manager_test PRIVATE ../xiaozhi-esp32/main)
    target_compile_features(network_manager_test PRIVATE cxx_std_17)
    add_test(NAME network_manager_test COMMAND $<TARGET_FILE:network_manager_test>)
endif()

add_executable(caption_presentation_test caption_presentation_test.cpp)
target_include_directories(caption_presentation_test PRIVATE ../main)
target_compile_features(caption_presentation_test PRIVATE cxx_std_17)
add_test(NAME caption_presentation_test COMMAND $<TARGET_FILE:caption_presentation_test>)

# Compile the real controller and facade using test-only transport/HAL adapters.
# This does not replace the separate ESP-IDF firmware build.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../xiaozhi-esp32/main/audio_activity_lifecycle.h")
    add_executable(speech_controller_integration_test
        speech_controller_integration_test.cpp
        ../main/stackchan/controllers/speech/speech_controller.cpp
        ../main/stackchan/port_stage1/voice_client.cpp)
    target_include_directories(speech_controller_integration_test PRIVATE speech_controller_stubs ../main ../xiaozhi-esp32/main)
    target_compile_features(speech_controller_integration_test PRIVATE cxx_std_17)
    add_test(NAME speech_controller_integration_test COMMAND $<TARGET_FILE:speech_controller_integration_test>)
endif()

add_executable(lifecycle_log_policy_test lifecycle_log_policy_test.cpp)
target_include_directories(lifecycle_log_policy_test PRIVATE ../main)
target_compile_features(lifecycle_log_policy_test PRIVATE cxx_std_17)
add_test(NAME lifecycle_log_policy_test COMMAND $<TARGET_FILE:lifecycle_log_policy_test>)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../xiaozhi-esp32/main/device_state.h")
    add_executable(conversation_perception_policy_test conversation_perception_policy_test.cpp)
    target_include_directories(conversation_perception_policy_test PRIVATE ../main ../xiaozhi-esp32/main)
    target_compile_features(conversation_perception_policy_test PRIVATE cxx_std_17)
    add_test(NAME conversation_perception_policy_test COMMAND $<TARGET_FILE:conversation_perception_policy_test>)
endif()

add_executable(wake_doa_job_test wake_doa_job_test.cpp)
target_include_directories(wake_doa_job_test PRIVATE ../main)
target_compile_features(wake_doa_job_test PRIVATE cxx_std_17)
target_link_libraries(wake_doa_job_test PRIVATE Threads::Threads)
add_test(NAME wake_doa_job_test COMMAND $<TARGET_FILE:wake_doa_job_test>)

add_executable(dream_context_test dream_context_test.cpp)
target_include_directories(dream_context_test PRIVATE ../main)
target_compile_features(dream_context_test PRIVATE cxx_std_17)
add_test(NAME dream_context_test COMMAND $<TARGET_FILE:dream_context_test>)

add_executable(perception_rate_test perception_rate_test.cpp)
target_include_directories(perception_rate_test PRIVATE ../main)
target_compile_features(perception_rate_test PRIVATE cxx_std_17)
add_test(NAME perception_rate_test COMMAND $<TARGET_FILE:perception_rate_test>)


add_executable(perception_capture_policy_test perception_capture_policy_test.cpp)
target_include_directories(perception_capture_policy_test PRIVATE ../main)
target_compile_features(perception_capture_policy_test PRIVATE cxx_std_17)
add_test(NAME perception_capture_policy_test COMMAND perception_capture_policy_test)

add_executable(rtp_pacer_test rtp_pacer_test.cpp)
target_include_directories(rtp_pacer_test PRIVATE ../main)
target_compile_features(rtp_pacer_test PRIVATE cxx_std_17)
add_test(NAME rtp_pacer_test COMMAND rtp_pacer_test)

add_executable(speech_text_log_test speech_text_log_test.cpp)
target_include_directories(speech_text_log_test PRIVATE ../main)
target_compile_features(speech_text_log_test PRIVATE cxx_std_17)
add_test(NAME speech_text_log_test COMMAND $<TARGET_FILE:speech_text_log_test>)

add_executable(subtitle_timing_test subtitle_timing_test.cpp)
target_include_directories(subtitle_timing_test PRIVATE ../main)
target_compile_features(subtitle_timing_test PRIVATE cxx_std_17)
add_test(NAME subtitle_timing_test COMMAND $<TARGET_FILE:subtitle_timing_test>)

add_executable(person_search_policy_test person_search_policy_test.cpp)
target_include_directories(person_search_policy_test PRIVATE ../main/stackchan/port_stage1)
target_compile_features(person_search_policy_test PRIVATE cxx_std_17)
add_test(NAME person_search_policy_test COMMAND person_search_policy_test)

add_executable(perception_transport_policy_test perception_transport_policy_test.cpp)
target_include_directories(perception_transport_policy_test PRIVATE ../main)
target_compile_features(perception_transport_policy_test PRIVATE cxx_std_17)
add_test(NAME perception_transport_policy_test COMMAND perception_transport_policy_test)

add_executable(tracking_evidence_test tracking_evidence_test.cpp)
target_include_directories(tracking_evidence_test PRIVATE ../main)
target_compile_features(tracking_evidence_test PRIVATE cxx_std_17)
add_test(NAME tracking_evidence_test COMMAND tracking_evidence_test)

add_executable(measured_pose_history_test measured_pose_history_test.cpp)
target_include_directories(measured_pose_history_test PRIVATE ../main)
target_compile_features(measured_pose_history_test PRIVATE cxx_std_17)
add_test(NAME measured_pose_history_test COMMAND measured_pose_history_test)

add_executable(servo_fault_log_test servo_fault_log_test.cpp)
target_include_directories(servo_fault_log_test PRIVATE ../main)
target_compile_features(servo_fault_log_test PRIVATE cxx_std_17)
add_test(NAME servo_fault_log_test COMMAND $<TARGET_FILE:servo_fault_log_test>)


add_executable(perception_test_config_test perception_test_config_test.cpp)
target_include_directories(perception_test_config_test PRIVATE ../main)
target_compile_features(perception_test_config_test PRIVATE cxx_std_17)
add_test(NAME perception_test_config_test COMMAND perception_test_config_test)

# Needs the pinned xiaozhi dependency's sleep-talk transcript header.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../xiaozhi-esp32/main/sleep_talk_transcript.h")
    add_executable(dream_remark_memory_test dream_remark_memory_test.cpp)
    target_include_directories(dream_remark_memory_test PRIVATE dream_remark_stubs ../main ../xiaozhi-esp32/main)
    target_compile_features(dream_remark_memory_test PRIVATE cxx_std_17)
    add_test(NAME dream_remark_memory_test COMMAND $<TARGET_FILE:dream_remark_memory_test>)
endif()

add_executable(rtp_jpeg_packetizer_test rtp_jpeg_packetizer_test.cpp)
target_include_directories(rtp_jpeg_packetizer_test PRIVATE ../main)
target_compile_features(rtp_jpeg_packetizer_test PRIVATE cxx_std_17)
add_test(NAME rtp_jpeg_packetizer_test COMMAND $<TARGET_FILE:rtp_jpeg_packetizer_test>)

add_executable(stage1_quiet_test stage1/quiet_test.cpp)
target_include_directories(stage1_quiet_test PRIVATE ../main/stackchan/port_stage1)
target_compile_features(stage1_quiet_test PRIVATE cxx_std_17)
add_test(NAME stage1_quiet_test COMMAND $<TARGET_FILE:stage1_quiet_test>)

find_program(NODE_EXECUTABLE NAMES node nodejs)
if(NODE_EXECUTABLE)
    add_test(NAME web_lifecycle_log_test
        COMMAND ${NODE_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/web_lifecycle_log_test.js)
    add_test(NAME web_sensor_monitor_test
        COMMAND ${NODE_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/web_sensor_monitor_test.js)
endif()

add_executable(wake_model_settings_test wake_model_settings_test.cpp)
target_include_directories(wake_model_settings_test PRIVATE ../main)
target_compile_features(wake_model_settings_test PRIVATE cxx_std_17)
add_test(NAME wake_model_settings_test COMMAND $<TARGET_FILE:wake_model_settings_test>)
add_executable(speech_face_policy_test speech_face_policy_test.cpp)
target_include_directories(speech_face_policy_test PRIVATE ../main)
target_compile_features(speech_face_policy_test PRIVATE cxx_std_17)
add_test(NAME speech_face_policy_test COMMAND $<TARGET_FILE:speech_face_policy_test>)
add_executable(presentation_lease_test presentation_lease_test.cpp)
target_include_directories(presentation_lease_test PRIVATE ../main)
target_compile_features(presentation_lease_test PRIVATE cxx_std_17)
add_test(NAME presentation_lease_test COMMAND $<TARGET_FILE:presentation_lease_test>)
