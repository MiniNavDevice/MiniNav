if(CONFIG_AAM_SMALL_MAP)
    set(demo_clip "demo_small.h264")
else()
    set(demo_clip "demo.h264")
endif()
idf_component_register(
    SRCS "app_main.cpp" "board.cpp" "net.cpp" "aap.cpp" "video.cpp" "h264_fast.cpp" "demo.cpp" "lwip_hooks.c"
    INCLUDE_DIRS "."
    REQUIRES LovyanGFX esp_wifi esp_netif esp_event nvs_flash mbedtls esp_timer fatfs sdmmc
             esp_driver_sdmmc esp_driver_gpio esp_driver_usb_serial_jtag lwip
    EMBED_FILES ${demo_clip})

# h264_fast.cpp hooks into the prebuilt H.264 decoder. The linker redirects three of its functions;
# its row copy is a plain memcpy, so that one object is taken out of the library, its memcpy calls
# are renamed, and it is linked in place of the original.
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    idf_build_get_property(components BUILD_COMPONENTS)
    if("espressif__esp_h264" IN_LIST components)
        idf_component_get_property(h264_dir espressif__esp_h264 COMPONENT_DIR)
    else()
        idf_component_get_property(h264_dir esp_h264 COMPONENT_DIR)
    endif()
    set(h264_lib "${h264_dir}/sw/libs/${IDF_TARGET}/libtinyh264.a")
    set(h264_obj "${CMAKE_CURRENT_BINARY_DIR}/h264_slice_data.obj")
    execute_process(COMMAND ${CMAKE_AR} p "${h264_lib}" h264bsd_slice_data.c.obj
                    OUTPUT_FILE "${h264_obj}" RESULT_VARIABLE ar_failed)
    execute_process(COMMAND ${CMAKE_OBJCOPY} --redefine-sym memcpy=h264_row_copy "${h264_obj}"
                    RESULT_VARIABLE objcopy_failed)
    if(ar_failed OR objcopy_failed)
        message(FATAL_ERROR "Could not prepare ${h264_lib} for h264_fast.cpp")
    endif()
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${h264_lib}")
    set_source_files_properties("${h264_obj}" PROPERTIES EXTERNAL_OBJECT TRUE GENERATED TRUE)
    target_sources(${COMPONENT_LIB} PRIVATE "${h264_obj}")
    # Asked for by name, it is found here first, before the original in the library.
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-u h264bsdDecodeSliceDataMultiTask")
    foreach(f h264bsdAllocateDpbImage h264bsdConcealWholePicture h264bsdPredictSamples)
        target_link_libraries(${COMPONENT_LIB} INTERFACE "-u __wrap_${f}" "-Wl,--wrap=${f}")
    endforeach()
endif()
