cmake_minimum_required(VERSION 3.8)
project(oled_animations)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(oled_animations_msgs REQUIRED)

# ── Venv: created once, rebuilt only when requirements.txt changes ────────────
set(VENV_DIR ${CMAKE_CURRENT_BINARY_DIR}/venv)

add_custom_command(
    OUTPUT ${VENV_DIR}/pyvenv.cfg
    COMMAND ${Python3_EXECUTABLE} -m venv ${VENV_DIR}
    COMMAND ${VENV_DIR}/bin/pip install -qq --upgrade pip
    COMMAND ${VENV_DIR}/bin/pip install -qq
        -r ${CMAKE_CURRENT_SOURCE_DIR}/requirements.txt
    DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/requirements.txt
    COMMENT "Building Python venv for oled_animations..."
)
add_custom_target(oled_venv ALL DEPENDS ${VENV_DIR}/pyvenv.cfg)

# ── Install venv into the package's lib directory ─────────────────────────────
install(
    DIRECTORY ${VENV_DIR}
    DESTINATION lib/${PROJECT_NAME}
    USE_SOURCE_PERMISSIONS
)

# ── Install Python library modules ────────────────────────────────────────────
install(
    DIRECTORY oled_animations/
    DESTINATION lib/${PROJECT_NAME}/oled_animations
    FILES_MATCHING PATTERN "*.py"
)
install(FILES oled_animations/venv_bootstrap.py DESTINATION lib/${PROJECT_NAME})
install(FILES oled_animations/oled_lottie.py    DESTINATION lib/${PROJECT_NAME})
install(FILES oled_animations/oled_screens.py   DESTINATION lib/${PROJECT_NAME})
install(FILES oled_animations/oled_eyes.py      DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY icons/  DESTINATION share/${PROJECT_NAME}/icons)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)

# ── Node executable ───────────────────────────────────────────────────────────
install(
    PROGRAMS oled_animations/oled_node.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME oled_node
)

# ── CLI wrapper ───────────────────────────────────────────────────────────────
install(
    PROGRAMS scripts/oled_play
    DESTINATION lib/${PROJECT_NAME}
)

# ── Launch files ──────────────────────────────────────────────────────────────
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)

# ── ament index marker ────────────────────────────────────────────────────────
install(FILES resource/${PROJECT_NAME} DESTINATION share/ament_index/resource_index/packages)
install(FILES package.xml DESTINATION share/${PROJECT_NAME})

ament_package()
