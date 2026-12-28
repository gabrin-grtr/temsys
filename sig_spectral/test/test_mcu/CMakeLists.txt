if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "test_sig_spectral_mcu.c"
        PRIV_REQUIRES unity sig_spectral
    )
endif()
