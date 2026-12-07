/*
 * High-level headless PNS routing, tuning, cleanup, zone-fill, and DRC session
 * over a KiCad 10.0.4 BOARD.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#pragma once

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
    // Board lifecycle & inspection
    nlohmann::json cmdLoad( const nlohmann::json& req );
    nlohmann::json cmdSave( const nlohmann::json& req );
    nlohmann::json cmdBoardInfo( const nlohmann::json& req );
    nlohmann::json cmdMeasureNet( const nlohmann::json& req );
    nlohmann::json cmdGetDesignRules( const nlohmann::json& req );
    nlohmann::json cmdSetDesignRules( const nlohmann::json& req );

    // Snapshots
    nlohmann::json cmdCheckpoint( const nlohmann::json& req );
    nlohmann::json cmdRollback( const nlohmann::json& req );
    nlohmann::json cmdReleaseCheckpoint( const nlohmann::json& req );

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

    // In-process KiCad 10 DRC
    nlohmann::json cmdRunDrc( const nlohmann::json& req );

    void           ensureLoaded() const;
    void           resetBoard();
    void           initRouter();
    void           resyncWorld();
    void           reinitDrcEngine( const std::string& rulesPath );
    nlohmann::json serializeWipState() const;
    nlohmann::json serializeDesignRules() const;

    struct Checkpoint
    {
        std::vector<std::unique_ptr<BOARD_ITEM>> tracks;
    };

    // SETTINGS_MANAGER must outlive m_board because BOARD holds a raw PROJECT* into it.
    std::unique_ptr<SETTINGS_MANAGER>      m_settingsMgr;
    std::unique_ptr<BOARD>                 m_board;
    std::unique_ptr<PNS_HEADLESS_IFACE>    m_iface;
    std::unique_ptr<PNS::ROUTER>           m_router;
    std::unique_ptr<PNS::ROUTING_SETTINGS> m_settings;

    std::string m_boardPath;
    std::string m_projectPath;
    std::string m_rulesPath;

    bool m_interactiveRouting = false;

    int64_t                                 m_nextCheckpointId = 1;
    std::unordered_map<int64_t, Checkpoint> m_checkpoints;
};
