if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_obs_ekf_mcu.c"
        PRIV_REQUIRES unity obs_ekf
    )
endif()
