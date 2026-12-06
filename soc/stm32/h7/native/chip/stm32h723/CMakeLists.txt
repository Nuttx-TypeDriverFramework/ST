if("${NUTTX_HARDWARE_CMSIS_PART_DEFINE}" STREQUAL "STM32H723xx")
  set(_h723_variant_sources
    "${CMAKE_CURRENT_LIST_DIR}/stm32h723_clock.c"
    "${CMAKE_CURRENT_LIST_DIR}/stm32h723_soc.c")
  target_sources(arch PRIVATE ${_h723_variant_sources})
  set_source_files_properties(${_h723_variant_sources}
    TARGET_DIRECTORY arch PROPERTIES
    COMPILE_OPTIONS "-ffunction-sections;-fdata-sections;-Wall;-Wextra;-Werror")
endif()
