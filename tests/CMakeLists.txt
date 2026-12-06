add_executable(mock_usb_tests mock_usb_tests.cpp)
target_include_directories(mock_usb_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${LIBUSB_INCLUDE_DIRS}
)
target_link_libraries(mock_usb_tests PRIVATE zcqcomlib)
add_test(NAME mock_usb_enumeration COMMAND mock_usb_tests)

add_executable(timestamp_tests timestamp_tests.cpp)
target_include_directories(timestamp_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(timestamp_tests PRIVATE zcqcomlib)
add_test(NAME timestamp_conversion COMMAND timestamp_tests)
