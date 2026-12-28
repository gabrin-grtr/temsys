if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_obs_kalman_mcu.c"
        PRIV_REQUIRES unity obs_kalman
    )
endif()
