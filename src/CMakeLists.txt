# Standalone headless kicad-pns executable target (included via KICAD_PNS_SRC_DIR).

add_executable( kicad-pns
    main.cpp
    pns_headless_iface.cpp
    pns_session.cpp
    headless_stubs.cpp
    ${CMAKE_SOURCE_DIR}/3d-viewer/3d_viewer/eda_3d_viewer_settings.cpp
)

set_target_properties( kicad-pns PROPERTIES
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
)

target_compile_definitions( kicad-pns PRIVATE
    PCBNEW
    PNS_HEADLESS_BUILD
    KICAD_HEADLESS_PNS_ONLY
)

target_include_directories( kicad-pns PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/common
    ${CMAKE_SOURCE_DIR}/pcbnew
    ${CMAKE_SOURCE_DIR}/pcbnew/router
    ${CMAKE_SOURCE_DIR}/3d-viewer
    ${CMAKE_SOURCE_DIR}/libs/kimath/include
    ${CMAKE_SOURCE_DIR}/libs/core/include
    ${CMAKE_SOURCE_DIR}/libs/kiplatform/include
    ${CMAKE_SOURCE_DIR}/thirdparty/clipper2/Clipper2Lib/include
    ${CMAKE_SOURCE_DIR}/thirdparty/nlohmann_json
    ${CMAKE_SOURCE_DIR}/thirdparty/rtree
    ${CMAKE_SOURCE_DIR}/thirdparty/dynamic_bitset
    ${CMAKE_SOURCE_DIR}/thirdparty/expected/include
    ${CMAKE_BINARY_DIR}
    $<TARGET_PROPERTY:pcbcommon,INTERFACE_INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:kicommon,INTERFACE_INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:common,INTERFACE_INCLUDE_DIRECTORIES>
)

target_link_libraries( kicad-pns PRIVATE
    pnsrouter_headless
    connectivity
    pcbcommon
    common
    kicommon
    kiplatform
    gal
    scripting
    core
    kimath
    clipper2
    markdown_lib
    nlohmann_json
    ${wxWidgets_LIBRARIES}
    ${PYTHON_LIBRARIES}
)

if( APPLE )
    set_target_properties( kicad-pns PROPERTIES
        BUILD_RPATH "${CMAKE_BINARY_DIR}/kicad/KiCad.app/Contents/Frameworks;${CMAKE_PREFIX_PATH}/lib"
    )
endif()
