set(incs .)
set(srcs
    ap_main.c
    power_manager.c
    battery_monitor.c
    target_uart.c
    eeprom_tool.c
    screen.c
    can_tool.c
    can_usb_cdc.c
    swd_probe.c
    cmsis_dap.c
    dap_usb.c
    swo_capture.c
)

armino_component_register(
    SRCS "${srcs}"
    INCLUDE_DIRS "${incs}"
)
