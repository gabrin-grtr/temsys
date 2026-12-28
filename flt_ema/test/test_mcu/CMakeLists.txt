# test/test_mcu/CMakeLists.txt
idf_component_register(
    SRCS "test_flt_ema_mcu.c"
    PRIV_REQUIRES unity flt_ema
)

