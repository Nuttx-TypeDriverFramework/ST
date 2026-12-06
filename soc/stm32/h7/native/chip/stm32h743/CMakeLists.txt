if("${NUTTX_HARDWARE_CMSIS_PART_DEFINE}" STREQUAL "STM32H743xx")
  set(_h743_variant_sources
    "${CMAKE_CURRENT_LIST_DIR}/stm32h743_clock.c"
    "${CMAKE_CURRENT_LIST_DIR}/stm32h743_soc.c")
  target_sources(arch PRIVATE ${_h743_variant_sources})
  set_source_files_properties(${_h743_variant_sources}
    TARGET_DIRECTORY arch PROPERTIES
    COMPILE_OPTIONS "-ffunction-sections;-fdata-sections;-Wall;-Wextra;-Werror")
endif()
