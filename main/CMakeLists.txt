idf_component_register(SRCS "main.c" "usb_device.c" "status_led.c"
                       INCLUDE_DIRS ".")

# Hand our tusb_config.h to the TinyUSB component.
idf_component_get_property(tusb_lib espressif__tinyusb COMPONENT_LIB)
target_include_directories(${tusb_lib} PRIVATE ".")

# --- Read-only drive image with the Windows companion app --------------------
set(pcapp_exe "${PROJECT_DIR}/pcapp/build/RezBt.exe")
set(storage_files "${pcapp_exe}" "${PROJECT_DIR}/pcapp/README.txt")
set(storage_image "${CMAKE_BINARY_DIR}/storage.bin")

if(NOT EXISTS "${pcapp_exe}")
    message(FATAL_ERROR "${pcapp_exe} is missing. Build everything with tools/build.ps1 "
                        "(it compiles the Windows app before the firmware).")
endif()

partition_table_get_partition_info(storage_size "--partition-name storage" "size")
idf_build_get_property(python PYTHON)
add_custom_command(OUTPUT "${storage_image}"
    COMMAND ${python} "${PROJECT_DIR}/tools/mkfatimg.py" --label REZBT --max-size ${storage_size}
            --output "${storage_image}" ${storage_files}
    DEPENDS ${storage_files} "${PROJECT_DIR}/tools/mkfatimg.py"
    VERBATIM)
add_custom_target(storage_image ALL DEPENDS "${storage_image}")

esptool_py_flash_to_partition(flash "storage" "${storage_image}")
add_dependencies(flash storage_image)
