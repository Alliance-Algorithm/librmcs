sdk_inc(.)
sdk_src(board.c)
set_property(GLOBAL PROPERTY LIBRMCS_USB_PID 0xAF02)
sdk_compile_definitions(LIBRMCS_USB_PID=0xAF02)

# HPM5E31 loses SYSCTL GPRs on software reset; use the retained PMIC registers.
sdk_compile_definitions(BOARD_BOOT_MAILBOX_PGPR=HPM_PGPR0)

if(LIBRMCS_BUILDING_FIRMWARE_APP)
    sdk_app_inc(app)
    sdk_app_src(app/board_app.cpp)
    sdk_compile_definitions(
        BOARD_HAS_PWMV2_WS2812=1 BOARD_HAS_PWMV2_BUZZER=1 BOARD_ENABLE_IMU_HEATER=1)
    set_property(GLOBAL PROPERTY LIBRMCS_BOARD_SUPPORTS_ETHERCAT ON)
    if(LIBRMCS_ENABLE_ETHERCAT AND NOT LIBRMCS_ULTRA_ECAT_WIRING_CONFIRMED)
        message(FATAL_ERROR "Verify Ultra EtherCAT REFCLK/RX_ER routing before enabling it.")
    endif()
    sdk_linker_global_symbols("_flash_size=0x100000")
endif()
