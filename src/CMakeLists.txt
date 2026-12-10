# Standalone headless kicad-pns executable target (included via KICAD_PNS_SRC_DIR).

set( KICAD_PNS_DRC_SRCS
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_creepage_utils.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_annular_width.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_connection_width.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_connectivity.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_copper_clearance.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_courtyard_clearance.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_creepage.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_diff_pair_coupling.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_disallow.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_edge_clearance.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_footprint_checks.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_hole_size.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_hole_to_hole.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_matched_length.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_misc.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_physical_clearance.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_silk_clearance.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_sliver_checker.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_solder_mask.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_text_dims.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_text_mirroring.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_track_angle.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_track_segment_length.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_track_width.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_via_diameter.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/drc/drc_test_provider_zone_connections.cpp
)

set( KICAD_PNS_PCB_ENGINE_SRCS
    ${CMAKE_SOURCE_DIR}/pcbnew/cleanup_item.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/tracks_cleaner.cpp
    ${CMAKE_SOURCE_DIR}/pcbnew/zone_filler.cpp
)

add_executable( kicad-pns
    main.cpp
    pns_headless_iface.cpp
    pns_session.cpp
    pns_handles.cpp
    pns_pathfinder.cpp
    pns_render.cpp
    pns_agent_cmds.cpp
    pns_netlist_sync.cpp
    headless_stubs.cpp
    ${CMAKE_SOURCE_DIR}/3d-viewer/3d_viewer/eda_3d_viewer_settings.cpp
    ${KICAD_PNS_DRC_SRCS}
    ${KICAD_PNS_PCB_ENGINE_SRCS}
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
    ${CMAKE_PREFIX_PATH}/include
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
    ${CAIRO_LIBRARIES}
)

if( APPLE )
    set_target_properties( kicad-pns PROPERTIES
        BUILD_RPATH "${CMAKE_BINARY_DIR}/kicad/KiCad.app/Contents/Frameworks;${CMAKE_PREFIX_PATH}/lib"
    )
endif()

if( KICAD_HEADLESS_BUNDLE )
    add_executable( kicad-python kicad_python_main.c )
    target_include_directories( kicad-python PRIVATE ${PYTHON_INCLUDE_DIR} )
    target_link_libraries( kicad-python PRIVATE ${PYTHON_LIBRARIES} )
    if( APPLE )
        set_target_properties( kicad-python PROPERTIES
            BUILD_RPATH "${CMAKE_PREFIX_PATH}/lib"
        )
    endif()
endif()
