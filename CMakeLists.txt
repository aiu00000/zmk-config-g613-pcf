target_sources_ifdef(CONFIG_KBDMOD_PCF8575 app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src/gpio_pcf8575.c)
target_sources_ifdef(CONFIG_KBDMOD_BATTERY_AA app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src/battery_aa.c)
target_sources_ifdef(CONFIG_KBDMOD_STATUS_LEDS app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src/status_leds.c)
