add_library(core OBJECT)

target_sources(core
    PRIVATE
        src/Robot.cpp
        src/ActuatorsControl.cpp
        src/SensorControl.cpp
        src/tableState.cpp
        src/MainActionFSM.cpp
        src/calibration.cpp
        src/manual_mode.cpp
        src/ElementalAction/CalibrationAction.cpp
        src/ElementalAction/NavHomeAction.cpp
        src/ElementalAction/WaitAction.cpp
        src/ElementalAction/WallDropAction.cpp
        src/ElementalAction/TowerDropAction.cpp
        src/ElementalAction/TakeStoneAction.cpp
        src/ElementalAction/GateDropAction.cpp
        src/Strategy/ExempleStrategy.cpp
        src/navigation/driveControl.cpp
        src/navigation/navigation.cpp
)

target_include_directories(core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(core
    PUBLIC
        defs
        pathfind
        i2c
        lidar
        mat
        vision
        utils
        external_robot_interfaces
        project_compiler_options
)
