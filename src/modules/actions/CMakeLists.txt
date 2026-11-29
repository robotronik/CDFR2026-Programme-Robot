add_library(actions OBJECT)

target_sources(actions
    PRIVATE
        src/ElementalAction/CalibrationAction.cpp
        src/ElementalAction/NavHomeAction.cpp
        src/ElementalAction/WaitAction.cpp
        src/ElementalAction/WallDropAction.cpp
        src/ElementalAction/TowerDropAction.cpp
        src/ElementalAction/TakeStoneAction.cpp
        src/ElementalAction/GateDropAction.cpp
        src/Strategy/ExempleStrategy.cpp
        src/ActuatorsControl.cpp
        src/Robot.cpp
        src/MainActionFSM.cpp
        src/SensorControl.cpp
        src/calibration.cpp
)

target_include_directories(actions
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(actions
    PUBLIC
        navigation
        db
        defs
        i2c
        lidar
        mat
        vision
        utils
        external_robot_interfaces
        project_compiler_options
)
