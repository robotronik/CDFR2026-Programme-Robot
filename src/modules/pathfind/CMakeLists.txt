add_library(pathfind OBJECT)

target_sources(pathfind
    PRIVATE
        src/pathfind.cpp
        src/astar.cpp
)

target_include_directories(pathfind
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(pathfind
    PUBLIC
        defs
        lidar
        utils
        external_robot_interfaces
        project_compiler_options
)
