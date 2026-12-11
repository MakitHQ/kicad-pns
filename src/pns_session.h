/*
 * High-level headless PNS routing, tuning, cleanup, zone-fill, DRC, and
 * agent-repair session over a KiCad 10.0.4 BOARD.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#pragma once

#include "pns_handles.h"
#include "pns_pathfinder.h"

#include <pcb_track_types.h>

#include <nlohmann/json.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

class BOARD;
class BOARD_ITEM;
class SETTINGS_MANAGER;

namespace PNS
{
class ITEM;
class ROUTER;
class ROUTING_SETTINGS;
}

class PNS_HEADLESS_IFACE;

class PnsSession
{
public:
    PnsSession();
    ~PnsSession();

    nlohmann::json handleCommand( const nlohmann::json& req );

private:
    struct TrackSnapshot
    {
        std::vector<std::unique_ptr<BOARD_ITEM>> tracks;
        std::unordered_map<int, int>             netTrackCounts;
    };

    struct DrcRunSummary
    {
        int                    errorCount = 0;
        int                    warningCount = 0;
        int                    unconnectedCount = 0;
        std::vector<DrcRecord> records;
    };

    struct PnsExecResult
    {
        bool                     success = false;
        bool                     completed = false;
        std::string              message;
        VECTOR2I                 endPos{ 0, 0 };
        PCB_LAYER_ID             endLayer = F_Cu;
        std::vector<std::string> createdUuids;
        std::vector<std::string> removedUuids;
        std::vector<std::string> shovedNets;
    };

    // Board lifecycle & inspection
    nlohmann::json cmdLoad( const nlohmann::json& req );
    nlohmann::json cmdSave( const nlohmann::json& req );
    nlohmann::json cmdBoardInfo( const nlohmann::json& req );
    nlohmann::json cmdMeasureNet( const nlohmann::json& req );
    nlohmann::json cmdGetDesignRules( const nlohmann::json& req );
    nlohmann::json cmdSetDesignRules( const nlohmann::json& req );
    nlohmann::json cmdSetDiffPairs( const nlohmann::json& req );
    nlohmann::json cmdGetDiffPairs( const nlohmann::json& req );

    // Snapshots (supports numeric checkpoint_id and optional semantic name)
    nlohmann::json cmdCheckpoint( const nlohmann::json& req );
    nlohmann::json cmdRollback( const nlohmann::json& req );
    nlohmann::json cmdReleaseCheckpoint( const nlohmann::json& req );
    nlohmann::json cmdListCheckpoints( const nlohmann::json& req );

    // One-shot routing, dragging, and length/skew tuning
    nlohmann::json cmdRouteTrack( const nlohmann::json& req );
    nlohmann::json cmdDragTrack( const nlohmann::json& req );
    nlohmann::json cmdTuneLength( const nlohmann::json& req );

    // Interactive step-by-step PNS session
    nlohmann::json cmdStartRoute( const nlohmann::json& req );
    nlohmann::json cmdRouteMove( const nlohmann::json& req );
    nlohmann::json cmdRouteFix( const nlohmann::json& req );
    nlohmann::json cmdRouteVia( const nlohmann::json& req );
    nlohmann::json cmdRouteFlipPosture( const nlohmann::json& req );
    nlohmann::json cmdRouteUndoSegment( const nlohmann::json& req );
    nlohmann::json cmdRouteFinish( const nlohmann::json& req );
    nlohmann::json cmdRouteCancel( const nlohmann::json& req );

    // Track cleanup, optimization, zone fill, locking, and direct edits
    nlohmann::json cmdCleanupTracks( const nlohmann::json& req );
    nlohmann::json cmdOptimizeTracks( const nlohmann::json& req );
    nlohmann::json cmdFillZones( const nlohmann::json& req );
    nlohmann::json cmdUnfillZones( const nlohmann::json& req );
    nlohmann::json cmdLockItems( const nlohmann::json& req );
    nlohmann::json cmdDeleteNetTracks( const nlohmann::json& req );
    nlohmann::json cmdDeleteItems( const nlohmann::json& req );
    nlohmann::json cmdAddTrack( const nlohmann::json& req );
    nlohmann::json cmdAddVia( const nlohmann::json& req );

    // Native KiCad authoring: footprint placement, outline update, and schematic netlist sync
    // (implemented in pns_netlist_sync.cpp)
    nlohmann::json cmdPlaceFootprints( const nlohmann::json& req );
    nlohmann::json cmdSyncNetlist( const nlohmann::json& req );

    // In-process KiCad 10 DRC
    nlohmann::json cmdRunDrc( const nlohmann::json& req );

    // High-level agent-repair commands (implemented in pns_agent_cmds.cpp)
    nlohmann::json cmdTriage( const nlohmann::json& req );
    nlohmann::json cmdInspect( const nlohmann::json& req );
    nlohmann::json cmdAutoRoute( const nlohmann::json& req );
    nlohmann::json cmdRouteDiffPair( const nlohmann::json& req );
    nlohmann::json cmdEditLocal( const nlohmann::json& req );
    nlohmann::json cmdPolish( const nlohmann::json& req );
    nlohmann::json cmdFindViaSpots( const nlohmann::json& req );
    nlohmann::json cmdRenderView( const nlohmann::json& req );

    // Shared internal helpers
    void           ensureLoaded() const;
    void           resetBoard();
    void           initRouter();
    void           resyncWorld();
    void           reinitDrcEngine( const std::string& rulesPath );
    void           applyRoutingSettings( const nlohmann::json& req );
    void           applyDiffPairsFromJson( const nlohmann::json& arr, bool merge = false );
    bool           extractTempDiffPair( const nlohmann::json& req, std::string& outPNet,
                                        std::string& outNNet ) const;
    static VIATYPE parseViaType( const std::string& viaType );
    static int     parseDragModeValue( const std::string& dragMode );
    nlohmann::json serializeWipState() const;
    nlohmann::json serializeDesignRules() const;

    TrackSnapshot  takeTrackSnapshot() const;
    void           restoreTrackSnapshot( const TrackSnapshot& snap );
    DrcRunSummary  runDrcInternal( bool includeWarnings, bool refreshHandles,
                                   bool ignoreCopperZones = false );
    PnsExecResult  executePnsWaypoints( const VECTOR2I& startPos, PCB_LAYER_ID startLayer,
                                        const std::vector<RouteWaypoint>& waypoints,
                                        int netCode, const std::string& modeStr,
                                        bool diffPair, double widthMm, double diffPairGapMm,
                                        double viaDiaMm, double viaDrillMm, bool atomic );
    bool           routeSingleOpenWithFallback( const ResolvedAnchor& from, const ResolvedAnchor& to,
                                                const std::string& modeStr, bool diffPair,
                                                const std::vector<PCB_LAYER_ID>& preferLayers,
                                                double widthMm, double diffPairGapMm,
                                                double viaDiaMm, double viaDrillMm,
                                                PnsExecResult& outExec,
                                                PathfinderResult* outPf = nullptr );

    struct Checkpoint
    {
        int64_t                                  id = 0;
        std::string                              name;
        int                                      unroutedCount = 0;
        std::vector<std::unique_ptr<BOARD_ITEM>> tracks;
    };

    // SETTINGS_MANAGER must outlive m_board because BOARD holds a raw PROJECT* into it.
    std::unique_ptr<SETTINGS_MANAGER>      m_settingsMgr;
    std::unique_ptr<BOARD>                 m_board;
    std::unique_ptr<PNS_HEADLESS_IFACE>    m_iface;
    std::unique_ptr<PNS::ROUTER>           m_router;
    std::unique_ptr<PNS::ROUTING_SETTINGS> m_settings;

    HandleRegistry m_handles;

    std::string m_boardPath;
    std::string m_projectPath;
    std::string m_rulesPath;

    bool m_interactiveRouting = false;
    bool m_zonesStale = false;

    VIATYPE        m_activeViaType = VIATYPE::THROUGH;
    nlohmann::json m_activeRoutingOpts = nlohmann::json::object();

    int64_t                                      m_nextCheckpointId = 1;
    std::unordered_map<int64_t, Checkpoint>      m_checkpoints;
    std::unordered_map<std::string, int64_t>     m_namedCheckpoints;
};
