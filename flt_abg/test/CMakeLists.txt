if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_mcu/test_flt_abg_mcu.c"
        PRIV_REQUIRES unity flt_abg
    )
endif()
