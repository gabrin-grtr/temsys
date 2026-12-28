# test/test_mcu/CMakeLists.txt
idf_component_register(
    SRCS "test_flt_abg_mcu.c"
    PRIV_REQUIRES unity flt_abg
)

