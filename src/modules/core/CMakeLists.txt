add_library(core OBJECT)

target_sources(core
    PRIVATE
        src/Robot.cpp
        src/Lidar.cpp
        src/ActuatorsControl.cpp
        src/SensorControl.cpp
        src/tableState.cpp
        src/MainActionFSM.cpp
        src/calibration.cpp
        src/manual_mode.cpp
        src/ElementalAction/CalibrationAction.cpp
        src/ElementalAction/NavHomeAction.cpp
        src/ElementalAction/WaitAction.cpp
        src/ElementalAction/TakeStoneAction.cpp
        src/ElementalAction/BuildAction.cpp
        src/Strategy/ExampleStrategy.cpp
        src/navigation/driveControl.cpp
        src/navigation/navigation.cpp
        src/pathfind/Pathfind.cpp
        src/pathfind/PathfindScene.cpp
        src/pathfind/PathfindTakePose.cpp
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
