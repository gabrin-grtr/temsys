if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_ctrl_dtc_mcu.c"
        PRIV_REQUIRES unity ctrl_dtc
    )
endif()
