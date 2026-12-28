if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_flt_median_mcu.c"
        PRIV_REQUIRES unity flt_median
    )
endif()
