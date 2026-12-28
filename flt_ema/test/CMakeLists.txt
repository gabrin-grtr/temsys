if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_mcu/test_flt_ema_mcu.c"
        PRIV_REQUIRES unity flt_ema
    )
endif()
