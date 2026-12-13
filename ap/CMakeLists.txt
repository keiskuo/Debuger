set(incs .)
set(srcs
    ap_main.c
    power_manager.c
    target_uart.c
)

armino_component_register(
    SRCS "${srcs}"
    INCLUDE_DIRS "${incs}"
)
