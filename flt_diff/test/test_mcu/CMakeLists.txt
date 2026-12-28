if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_flt_diff_mcu.c"
        PRIV_REQUIRES unity flt_diff
    )
endif()
