/*
 * Semantic short handle registry (S_i, V_i, OPEN_i, DRC_i, "U3.12") and
 * copper-island anchor resolver for headless KiCad 10.0.4 PNS sessions.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#pragma once

#include <kiid.h>
#include <layer_ids.h>
#include <math/vector2d.h>
#include <nlohmann/json.hpp>

#include <string>
#include <unordered_map>
#include <vector>

class BOARD;
class BOARD_CONNECTED_ITEM;
class PAD;
class PCB_TRACK;
class PCB_VIA;

struct ResolvedAnchor
{
    VECTOR2I                  pos{ 0, 0 };
    std::vector<PCB_LAYER_ID> layers;
    int                       netCode = 0;
    std::string               netName;
    std::string               label;      // e.g. "U3.12", "S42", "V7", "(12.50,8.20)"
    std::string               kind;       // "pad" | "track" | "via" | "zone" | "point"
    std::string               handle;     // short handle if applicable ("S42", "V7", "U3.12")
    BOARD_CONNECTED_ITEM*     item = nullptr;
};

struct OpenRecord
{
    std::string    id;        // "OPEN_0", "OPEN_1", ...
    int            netCode = 0;
    std::string    netName;
    ResolvedAnchor from;
    ResolvedAnchor to;
    double         distanceMm = 0.0;
    bool           isDiffPair = false;
    std::string    coupledNet;
};

struct DrcRecord
{
    std::string              id;          // "DRC_0", "DRC_1", ...
    int                      code = 0;
    std::string              type;
    std::string              severity;    // "error" | "warning" | "info"
    std::string              description;
    VECTOR2I                 pos{ 0, 0 };
    PCB_LAYER_ID             layer = UNDEFINED_LAYER;
    std::string              layerName;
    std::vector<std::string> itemUuids;
    std::vector<std::string> itemHandles;
    std::vector<std::string> nets;
};

class HandleRegistry
{
public:
    void clear();

    // Synchronize track/via handles with the current board.
    // Existing items keep their S_i / V_i handles; new items get fresh sequential indices.
    void syncTracksAndVias( BOARD& board );

    // Refresh OPEN_0..OPEN_k from BOARD connectivity ratsnest.
    void refreshOpens( BOARD& board );

    // Store latest DRC findings and assign DRC_0..DRC_m handles.
    void setDrcRecords( std::vector<DrcRecord> records );

    // Lookup helpers
    std::string handleForItem( const BOARD_CONNECTED_ITEM* item ) const;
    std::string handleForUuid( const std::string& uuid ) const;
    std::string uuidForHandle( const std::string& handle ) const;

    PCB_TRACK* findTrackOrViaByHandle( BOARD& board, const std::string& handleOrUuid ) const;
    PAD*       findPadByRefPin( BOARD& board, const std::string& refPin,
                                const VECTOR2I* hintPos = nullptr ) const;

    const OpenRecord* findOpen( const std::string& openId ) const;
    const DrcRecord*  findDrc( const std::string& drcId ) const;

    const std::vector<OpenRecord>& opens() const { return m_opens; }
    const std::vector<DrcRecord>&  drcs() const { return m_drcs; }

    // Resolve a flexible JSON anchor spec:
    // - "U3.12" (pad ref.number)
    // - "S42" / "V7" (track/via handle)
    // - UUID string
    // - [x_mm, y_mm] or [x_mm, y_mm, "F.Cu"]
    // - { x_mm, y_mm, layer? } or { pad: "U3.12" } or { handle: "S42" }
    ResolvedAnchor resolveAnchor( BOARD& board, const nlohmann::json& spec,
                                  int hintNetCode = 0,
                                  const VECTOR2I* towardsPos = nullptr ) const;

    // Dynamic diff-pair registrations (checked before suffix fallback).
    void setExplicitDiffPairs( const std::vector<std::pair<std::string, std::string>>& pairs );
    void clearExplicitDiffPairs();

    // Diff-pair net lookup: checks dynamic registrations first, then KiCad suffix fallback.
    std::string        findCoupledDiffPairNet( const BOARD& board, const std::string& netName ) const;
    static std::string findCoupledDiffPairNetBySuffix( const BOARD& board,
                                                       const std::string& netName );

private:
    int                                          m_nextTrackIdx = 0;
    int                                          m_nextViaIdx = 0;
    std::unordered_map<std::string, std::string> m_uuidToHandle;
    std::unordered_map<std::string, std::string> m_handleToUuid;
    std::unordered_map<std::string, std::string> m_explicitDiffPartners;

    std::vector<OpenRecord>                      m_opens;
    std::unordered_map<std::string, size_t>      m_openIndex;

    std::vector<DrcRecord>                       m_drcs;
    std::unordered_map<std::string, size_t>      m_drcIndex;
};
