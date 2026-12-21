# Both firmware targets use the same FLASH map. Older GNU linkers cannot parse
# Cube's READONLY annotation. Keep the vendor file untouched.
set(BICYCLE_LD "${BICYCLE_ROOT}/STM32F103xx_FLASH.ld")
if(CMAKE_C_COMPILER_ID STREQUAL "GNU" AND CMAKE_C_COMPILER_VERSION VERSION_LESS 11)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${BICYCLE_LD}")
    file(READ "${BICYCLE_LD}" original_layout)
    string(REPLACE " (READONLY) :" " :" legacy_layout "${original_layout}")
    set(BICYCLE_LD "${CMAKE_CURRENT_BINARY_DIR}/STM32F103xx_FLASH.ld")
    file(WRITE "${BICYCLE_LD}" "${legacy_layout}")
endif()
