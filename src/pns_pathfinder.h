/*
 * Local 2.5D multi-layer grid A* pathfinder, weighted min-cut bottleneck
 * analyzer, and KiCad-native legal via landing-spot scanner.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#pragma once

#include "pns_handles.h"

#include <layer_ids.h>
#include <math/box2.h>
#include <math/vector2d.h>

#include <string>
#include <vector>

class BOARD;
class PNS_HEADLESS_IFACE;

namespace PNS
{
class ROUTER;
}

struct RouteWaypoint
{
    VECTOR2I     pos{ 0, 0 };
    PCB_LAYER_ID layer = F_Cu;
};

struct BlockerInfo
{
    std::string  handle;
    std::string  uuid;
    std::string  kind;          // "segment" | "arc" | "via"
    std::string  net;
    int          netCode = 0;
    PCB_LAYER_ID layer = UNDEFINED_LAYER;
    std::string  layerName;
    VECTOR2I     crossingPos{ 0, 0 };
    bool         locked = false;
    int          netSegmentCount = 0;
};

struct ViaSpot
{
    VECTOR2I pos{ 0, 0 };
    double   distMm = 0.0;
};

struct PathfinderOptions
{
    std::vector<PCB_LAYER_ID> preferLayers;   // empty = all enabled copper layers
    int                       partnerNetCode = 0; // secondary self-net ignored for diff-pair routing
    int                       trackWidthNm = 0;
    int                       clearanceNm = 0;
    int                       viaDiaNm = 0;
    int                       viaDrillNm = 0;
    double                    paddingMm = 0.0; // 0 = auto adaptive
    double                    gridStepMm = 0.0; // 0 = auto adaptive
    int                       maxCellsPerLayer = 65000;
    bool                      allowMinCut = true;
};

struct PathfinderResult
{
    bool                       found = false;          // true if either free or min-cut path found
    bool                       freePathFound = false;  // true if 0-crossing path found
    std::vector<RouteWaypoint> waypoints;
    std::vector<BlockerInfo>   blockers;
    std::vector<std::string>   minCutNets;
    BOX2I                      searchBbox;
    double                     gridStepMm = 0.0;
    int                        viaCount = 0;
    double                     pathLengthMm = 0.0;
    std::string                note;
};

class PnsPathfinder
{
public:
    static PathfinderResult analyzeAndFindPath( BOARD& board, PNS::ROUTER& router,
                                                PNS_HEADLESS_IFACE& iface,
                                                const HandleRegistry& handles,
                                                const ResolvedAnchor& from,
                                                const ResolvedAnchor& to,
                                                const PathfinderOptions& opts = {} );

    static std::vector<ViaSpot> findViaSpots( BOARD& board, PNS::ROUTER& router,
                                              PNS_HEADLESS_IFACE& iface,
                                              const VECTOR2I& centerPos, int netCode,
                                              int viaDiaNm, int viaDrillNm,
                                              double maxRadiusMm = 4.0, int topK = 5 );

    static std::vector<ViaSpot> findDiffPairViaSpots( BOARD& board, PNS::ROUTER& router,
                                                      PNS_HEADLESS_IFACE& iface,
                                                      const VECTOR2I& centerPos,
                                                      int pNetCode, int nNetCode,
                                                      int viaDiaNm, int viaDrillNm, int viaGapNm,
                                                      double maxRadiusMm = 4.0, int topK = 5 );
};
