add_library(lidar OBJECT)

target_sources(lidar
    PRIVATE
        src/Lidar.cpp
        src/RpLidar.cpp
        src/RpProtocol.cpp
        src/lidarAnalize.cpp
)

target_include_directories(lidar
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(lidar
    PUBLIC
        defs
        i2c
        utils
        project_compiler_options
)
