if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_flt_complementary_mcu.c"
        PRIV_REQUIRES unity flt_complementary
    )
endif()
