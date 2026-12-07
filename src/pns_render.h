/*
 * Built-in zoomed focus Cairo PNG renderer for headless KiCad 10.0.4 boards.
 * Uses libcairo already linked into kicad-pns (zero new external dependencies).
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#pragma once

#include "pns_handles.h"
#include "pns_pathfinder.h"

#include <layer_ids.h>
#include <math/box2.h>
#include <math/vector2d.h>

#include <string>
#include <unordered_set>
#include <vector>

class BOARD;

struct RenderViewOptions
{
    BOX2I                           bbox;                 // world bbox in nm
    int                             widthPx = 900;        // output image width
    std::string                     title;                // header title
    std::vector<PCB_LAYER_ID>       layerFilter;          // empty = all enabled copper layers
    std::unordered_set<int>         targetNetCodes;       // vivid yellow highlight
    std::unordered_set<std::string> blockerHandles;       // vivid magenta highlight + handle badge
    std::unordered_set<std::string> focusHandles;         // extra handles to badge (e.g. DRC items)
    bool                            hasRatsnestEdge = false;
    VECTOR2I                        ratsnestFrom{ 0, 0 };
    VECTOR2I                        ratsnestTo{ 0, 0 };
    std::string                     ratsnestFromLabel;
    std::string                     ratsnestToLabel;
    std::vector<RouteWaypoint>      proposedPath;
    std::vector<ViaSpot>            viaSpots;
    bool                            hasMarker = false;
    VECTOR2I                        markerPos{ 0, 0 };
    std::string                     markerLabel;
    bool                            showAllLocalHandles = false;
};

struct RenderViewResult
{
    bool        ok = false;
    std::string path;
    int         widthPx = 0;
    int         heightPx = 0;
    std::string error;
};

class PnsRenderer
{
public:
    static RenderViewResult renderPng( BOARD& board, const HandleRegistry& handles,
                                       const RenderViewOptions& opts,
                                       const std::string& outputPath );
};
