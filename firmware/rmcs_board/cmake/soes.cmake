include(FetchContent)

# Integrate only the polling slave stack; the ESC HAL belongs to the app.
FetchContent_Declare(librmcs_soes
    URL https://codeload.github.com/OpenEtherCATsociety/SOES/tar.gz/6ef7b9415e936c061ad30626ca00004bdde2ac62
    URL_HASH SHA256=da67ea126244b92072f423631cc4c4d6891d1880bb70d065b24acf5230423ac6
    SOURCE_SUBDIR librmcs-unused
)
FetchContent_MakeAvailable(librmcs_soes)

set(soes_dir "${librmcs_soes_SOURCE_DIR}/soes")
target_include_directories(app SYSTEM PRIVATE "${soes_dir}" "${soes_dir}/include/sys/gcc")
target_include_directories(app PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src/ecat")

# The PDI HAL bounds the write readback. Keep SOES's final state refresh and
# remove its two unbounded retries without modifying the fetched sources.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${soes_dir}/esc.c")
file(READ "${soes_dir}/esc.c" soes_esc)
set(sm_state "enabled")
foreach(unexpected_bit IN ITEMS 1 0)
    set(wait_loop "   /* Read back wait until ${sm_state} */
   do
   {
      ESC_SMreadpdi (n);
   } while ((sm->ActPDI & ESCREG_SMENABLE_BIT) == ${unexpected_bit});")
    string(REPLACE "${wait_loop}" "   ESC_SMreadpdi (n);" patched_esc "${soes_esc}")
    if(patched_esc STREQUAL soes_esc)
        message(FATAL_ERROR "SOES ${sm_state} readback changed; update the bounded PDI integration")
    endif()
    set(soes_esc "${patched_esc}")
    set(sm_state "disabled")
endforeach()
set(soes_esc_source "${CMAKE_CURRENT_BINARY_DIR}/soes/esc.c")
file(CONFIGURE OUTPUT "${soes_esc_source}" CONTENT "${soes_esc}" @ONLY)
sdk_app_src("${soes_dir}/ecat_slv.c" "${soes_esc_source}" "${soes_dir}/esc_coe.c")
