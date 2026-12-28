if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_att_mahony_mcu.c"
        PRIV_REQUIRES unity att_mahony
    )
endif()
