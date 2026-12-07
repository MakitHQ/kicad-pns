/*
 * High-level headless PNS routing session over a KiCad 10 BOARD.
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
    nlohmann::json cmdLoad( const nlohmann::json& req );
    nlohmann::json cmdBoardInfo( const nlohmann::json& req );
    nlohmann::json cmdCheckpoint( const nlohmann::json& req );
    nlohmann::json cmdRollback( const nlohmann::json& req );
    nlohmann::json cmdDeleteNetTracks( const nlohmann::json& req );
    nlohmann::json cmdRouteTrack( const nlohmann::json& req );
    nlohmann::json cmdDragTrack( const nlohmann::json& req );
    nlohmann::json cmdSave( const nlohmann::json& req );

    void ensureLoaded() const;
    void resetBoard();
    void initRouter();
    void resyncWorld();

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

    int64_t                                   m_nextCheckpointId = 1;
    std::unordered_map<int64_t, Checkpoint>   m_checkpoints;
};
