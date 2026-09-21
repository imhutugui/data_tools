option(SMALL_GICP_ONLY_HEADER "Use only header files for small GICP" ON)

set(SMALL_GICP_PATH "${PROJECT_SOURCE_DIR}/thirdparty/smallgicp")

if(NOT SMALL_GICP_ONLY_HEADER)
    add_library(small_gicp STATIC
        ${SMALL_GICP_PATH}/small_gicp/registration/registration.cpp
        ${SMALL_GICP_PATH}/small_gicp/registration/registration_helper.cpp
    )
    target_include_directories(small_gicp PUBLIC ${SMALL_GICP_PATH})
else()
    include_directories(${SMALL_GICP_PATH})
endif()
