set(incs .)
set(srcs
    ap_main.c
    power_manager.c
)

armino_component_register(
    SRCS "${srcs}"
    INCLUDE_DIRS "${incs}"
)
