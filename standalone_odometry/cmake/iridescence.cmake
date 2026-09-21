# Iridescence viewer (optional)
# For a full build, you need the iridescence thirdparty library
# and OpenGL/glfw3 dependencies.
# This is a stub - the viewer can be disabled if IRIDESCENCE_VIEWER is OFF.

option(IRIDESCENCE_VIEWER "Build Iridescence viewer" OFF)

if(IRIDESCENCE_VIEWER)
    set(IRIDESCENCE_PATH "${PROJECT_SOURCE_DIR}/thirdparty/iridescence")
    
    find_package(OpenGL REQUIRED)
    find_package(glfw3 REQUIRED)
    find_package(glm REQUIRED)
    
    # Include iridescence headers
    include_directories(
        ${IRIDESCENCE_PATH}
        ${OPENGL_INCLUDE_DIRS}
        ${GLFW3_INCLUDE_DIRS}
        ${GLM_INCLUDE_DIRS}
    )
    
    add_library(iridescence INTERFACE)
    target_include_directories(iridescence INTERFACE ${IRIDESCENCE_PATH})
    target_link_libraries(iridescence INTERFACE ${OPENGL_LIBRARIES} glfw3 glm)
    
    set(IRIDESCENCE_FOUND TRUE)
else()
    set(IRIDESCENCE_FOUND FALSE)
endif()
