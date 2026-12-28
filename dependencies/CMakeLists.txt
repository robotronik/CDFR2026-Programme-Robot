# libi2c: prebuilt static library, per architecture.
add_library(i2c_lib STATIC IMPORTED GLOBAL)
if(CMAKE_CROSSCOMPILING)
    set_target_properties(i2c_lib PROPERTIES
        IMPORTED_LOCATION "${CMAKE_CURRENT_SOURCE_DIR}/aarch64-linux-gnu/libi2c.a"
    )
else()
    set_target_properties(i2c_lib PROPERTIES
        IMPORTED_LOCATION "${CMAKE_CURRENT_SOURCE_DIR}/x86_64-linux-gnu/libi2c.a"
    )
endif()
