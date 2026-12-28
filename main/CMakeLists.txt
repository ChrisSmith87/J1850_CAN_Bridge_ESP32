idf_component_register(SRCS "main.cpp" "UartHost.cpp" "DpidManager.cpp" "C5Gateway.cpp"
                            "vpw_link.c" "vpw_proto.c" "can_out.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_driver_twai esp_timer vfs)
