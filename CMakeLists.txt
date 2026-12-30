if(DEFINED IDF_VER)
    idf_component_register(
        SRCS
            "sig_utils/src/sig_utils.c"
            "sig_spectral/src/sig_spectral.c"
            "flt_lpf/src/flt_lpf.c"
            "flt_ema/src/flt_ema.c"
            "flt_abg/src/flt_abg.c"
            "flt_median/src/flt_median.c"
            "flt_biquad/src/flt_biquad.c"
            "flt_notch/src/flt_notch.c"
            "flt_complementary/src/flt_complementary.c"
            "flt_diff/src/flt_diff.c"
            "obs_kalman/src/obs_kalman.c"
            "obs_ekf/src/obs_ekf.c"
            "att_madgwick/src/att_madgwick.c"
            "att_mahony/src/att_mahony.c"
            "ctrl_pid/src/ctrl_pid.c"
            "ctrl_imc/src/ctrl_imc.c"
            "ctrl_dtc/src/ctrl_dtc.c"
            "ctrl_onoff/src/ctrl_onoff.c"
            "ctrl_ramp/src/ctrl_ramp.c"
            "ctrl_leadlag/src/ctrl_leadlag.c"
            "ctrl_autotune/src/ctrl_autotune.c"
        INCLUDE_DIRS
            "core/include"
            "sig_utils/include"
            "sig_spectral/include"
            "flt_lpf/include"
            "flt_ema/include"
            "flt_abg/include"
            "flt_median/include"
            "flt_biquad/include"
            "flt_notch/include"
            "flt_complementary/include"
            "flt_diff/include"
            "obs_kalman/include"
            "obs_ekf/include"
            "att_madgwick/include"
            "att_mahony/include"
            "ctrl_pid/include"
            "ctrl_imc/include"
            "ctrl_dtc/include"
            "ctrl_onoff/include"
            "ctrl_ramp/include"
            "ctrl_leadlag/include"
            "ctrl_autotune/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(temsys VERSION 0.7.0 LANGUAGES C)

    option(BUILD_TESTING "Build host unit tests" ON)
    option(TEMSYS_BUILD_SIM "Build simulation and SIL evaluation module" ON)
    option(TEMSYS_ENABLE_DYNAMIC_ALLOC "Enable optional heap-allocated create/destroy APIs" OFF)
    option(TEMSYS_USE_DOUBLE "Use double precision instead of float" OFF)
    option(TEMSYS_ENABLE_SAFETY_CHECKS "Enable runtime safety checks (NaN/Inf, range, stale)" ON)
    option(TEMSYS_ENABLE_DIAGNOSTICS "Enable non-essential diagnostic getters" ON)
    option(TEMSYS_ENABLE_GC_SECTIONS "Enable function/data sections for dead-code elimination" ON)
    option(TEMSYS_ENABLE_LTO "Enable link-time optimization (IPO/LTO)" OFF)
    option(TEMSYS_STRICT_WARNINGS "Enable strict compiler warnings" ON)
    option(TEMSYS_ENABLE_SANITIZERS "Enable ASan and UBSan on host builds" OFF)

    option(TEMSYS_BUILD_SIG_UTILS "Build sig_utils module" ON)
    option(TEMSYS_BUILD_SIG_SPECTRAL "Build sig_spectral module" ON)
    option(TEMSYS_BUILD_FLT_LPF "Build flt_lpf module" ON)
    option(TEMSYS_BUILD_FLT_EMA "Build flt_ema module" ON)
    option(TEMSYS_BUILD_FLT_ABG "Build flt_abg module" ON)
    option(TEMSYS_BUILD_FLT_MEDIAN "Build flt_median module" ON)
    option(TEMSYS_BUILD_FLT_BIQUAD "Build flt_biquad module" ON)
    option(TEMSYS_BUILD_FLT_NOTCH "Build flt_notch module" ON)
    option(TEMSYS_BUILD_FLT_COMPLEMENTARY "Build flt_complementary module" ON)
    option(TEMSYS_BUILD_FLT_DIFF "Build flt_diff module" ON)
    option(TEMSYS_BUILD_OBS_KALMAN "Build obs_kalman module" ON)
    option(TEMSYS_BUILD_OBS_EKF "Build obs_ekf module" ON)
    option(TEMSYS_BUILD_ATT_MADGWICK "Build att_madgwick module" ON)
    option(TEMSYS_BUILD_ATT_MAHONY "Build att_mahony module" ON)
    option(TEMSYS_BUILD_CTRL_PID "Build ctrl_pid module" ON)
    option(TEMSYS_BUILD_CTRL_IMC "Build ctrl_imc module" ON)
    option(TEMSYS_BUILD_CTRL_DTC "Build ctrl_dtc module" ON)
    option(TEMSYS_BUILD_CTRL_ONOFF "Build ctrl_onoff module" ON)
    option(TEMSYS_BUILD_CTRL_RAMP "Build ctrl_ramp module" ON)
    option(TEMSYS_BUILD_CTRL_LEADLAG "Build ctrl_leadlag module" ON)
    option(TEMSYS_BUILD_CTRL_AUTOTUNE "Build ctrl_autotune module" ON)

    if(TEMSYS_STRICT_WARNINGS)
        if(MSVC)
            add_compile_options(/W4 /WX)
        elseif(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            add_compile_options(-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Wstrict-prototypes)
        endif()
    endif()

    if(TEMSYS_ENABLE_GC_SECTIONS)
        if(MSVC)
            add_compile_options(/Gy)
            add_link_options(/OPT:REF)
        elseif(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            add_compile_options(-ffunction-sections -fdata-sections)
            if(APPLE)
                add_link_options(-Wl,-dead_strip)
            else()
                add_link_options(-Wl,--gc-sections)
            endif()
        endif()
    endif()

    if(TEMSYS_ENABLE_LTO)
        set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)
    endif()

    if(TEMSYS_ENABLE_SANITIZERS)
        if(MSVC)
            message(WARNING "TEMSYS_ENABLE_SANITIZERS is not supported directly on MSVC and will be ignored.")
        elseif(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g)
            add_link_options(-fsanitize=address,undefined)
        endif()
    endif()

    if(TEMSYS_BUILD_SIM)
        set(CMAKE_POSITION_INDEPENDENT_CODE ON)
    endif()

    if(BUILD_TESTING)
        enable_testing()
    endif()

    add_subdirectory(core)

    add_library(temsys_all INTERFACE)
    add_library(temsys::all ALIAS temsys_all)
    target_link_libraries(temsys_all INTERFACE temsys::core)

    if(TEMSYS_BUILD_SIG_UTILS)
        add_subdirectory(sig_utils)
        target_link_libraries(temsys_all INTERFACE sig_utils)
    endif()
    if(TEMSYS_BUILD_SIG_SPECTRAL)
        add_subdirectory(sig_spectral)
        target_link_libraries(temsys_all INTERFACE sig_spectral)
    endif()
    if(TEMSYS_BUILD_FLT_LPF)
        add_subdirectory(flt_lpf)
        target_link_libraries(temsys_all INTERFACE flt_lpf)
    endif()
    if(TEMSYS_BUILD_FLT_EMA)
        add_subdirectory(flt_ema)
        target_link_libraries(temsys_all INTERFACE flt_ema)
    endif()
    if(TEMSYS_BUILD_FLT_ABG)
        add_subdirectory(flt_abg)
        target_link_libraries(temsys_all INTERFACE flt_abg)
    endif()
    if(TEMSYS_BUILD_FLT_MEDIAN)
        add_subdirectory(flt_median)
        target_link_libraries(temsys_all INTERFACE flt_median)
    endif()
    if(TEMSYS_BUILD_FLT_BIQUAD)
        add_subdirectory(flt_biquad)
        target_link_libraries(temsys_all INTERFACE flt_biquad)
    endif()
    if(TEMSYS_BUILD_FLT_NOTCH)
        add_subdirectory(flt_notch)
        target_link_libraries(temsys_all INTERFACE flt_notch)
    endif()
    if(TEMSYS_BUILD_FLT_COMPLEMENTARY)
        add_subdirectory(flt_complementary)
        target_link_libraries(temsys_all INTERFACE flt_complementary)
    endif()
    if(TEMSYS_BUILD_FLT_DIFF)
        add_subdirectory(flt_diff)
        target_link_libraries(temsys_all INTERFACE flt_diff)
    endif()
    if(TEMSYS_BUILD_OBS_KALMAN)
        add_subdirectory(obs_kalman)
        target_link_libraries(temsys_all INTERFACE obs_kalman)
    endif()
    if(TEMSYS_BUILD_OBS_EKF)
        add_subdirectory(obs_ekf)
        target_link_libraries(temsys_all INTERFACE obs_ekf)
    endif()
    if(TEMSYS_BUILD_ATT_MADGWICK)
        add_subdirectory(att_madgwick)
        target_link_libraries(temsys_all INTERFACE att_madgwick)
    endif()
    if(TEMSYS_BUILD_ATT_MAHONY)
        add_subdirectory(att_mahony)
        target_link_libraries(temsys_all INTERFACE att_mahony)
    endif()
    if(TEMSYS_BUILD_CTRL_PID)
        add_subdirectory(ctrl_pid)
        target_link_libraries(temsys_all INTERFACE ctrl_pid)
    endif()
    if(TEMSYS_BUILD_CTRL_IMC)
        add_subdirectory(ctrl_imc)
        target_link_libraries(temsys_all INTERFACE ctrl_imc)
    endif()
    if(TEMSYS_BUILD_CTRL_DTC)
        add_subdirectory(ctrl_dtc)
        target_link_libraries(temsys_all INTERFACE ctrl_dtc)
    endif()
    if(TEMSYS_BUILD_CTRL_ONOFF)
        add_subdirectory(ctrl_onoff)
        target_link_libraries(temsys_all INTERFACE ctrl_onoff)
    endif()
    if(TEMSYS_BUILD_CTRL_RAMP)
        add_subdirectory(ctrl_ramp)
        target_link_libraries(temsys_all INTERFACE ctrl_ramp)
    endif()
    if(TEMSYS_BUILD_CTRL_LEADLAG)
        add_subdirectory(ctrl_leadlag)
        target_link_libraries(temsys_all INTERFACE ctrl_leadlag)
    endif()
    if(TEMSYS_BUILD_CTRL_AUTOTUNE)
        add_subdirectory(ctrl_autotune)
        target_link_libraries(temsys_all INTERFACE ctrl_autotune)
    endif()
    if(TEMSYS_BUILD_SIM)
        add_subdirectory(sim)
    endif()
endif()
