if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_sig_utils_mcu.c"
        PRIV_REQUIRES unity sig_utils
    )
endif()
