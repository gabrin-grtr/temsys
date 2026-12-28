if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_ctrl_autotune_mcu.c"
        PRIV_REQUIRES unity ctrl_autotune
    )
endif()
