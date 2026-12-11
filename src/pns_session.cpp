/*
 * High-level headless PNS routing, tuning, cleanup, zone-fill, and DRC session
 * implementation (KiCad 10.0.4).
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include "pns_session.h"
#include "pns_headless_iface.h"

#include <pns_algo_base.h>
#include <pns_arc.h>
#include <pns_dp_meander_placer.h>
#include <pns_item.h>
#include <pns_itemset.h>
#include <pns_line.h>
#include <pns_meander.h>
#include <pns_meander_placer.h>
#include <pns_meander_placer_base.h>
#include <pns_meander_skew_placer.h>
#include <pns_node.h>
#include <pns_optimizer.h>
#include <pns_placement_algo.h>
#include <pns_router.h>
#include <pns_routing_settings.h>
#include <pns_segment.h>
#include <pns_sizes_settings.h>
#include <pns_solid.h>
#include <pns_via.h>

#include <base_units.h>
#include <board.h>
#include <commit.h>
#include <board_design_settings.h>
#include <build_version.h>
#include <cleanup_item.h>
#include <connectivity/connectivity_algo.h>
#include <connectivity/connectivity_data.h>
#include <drc/drc_engine.h>
#include <drc/drc_item.h>
#include <drc/drc_rule.h>
#include <eda_units.h>
#include <footprint.h>
#include <geometry/direction45.h>
#include <geometry/shape_poly_set.h>
#include <netclass.h>
#include <netinfo.h>
#include <pad.h>
#include <padstack.h>
#include <pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <project.h>
#include <project/net_settings.h>
#include <ratsnest/ratsnest_data.h>
#include <richio.h>
#include <settings/settings_manager.h>
#include <tracks_cleaner.h>
#include <widgets/report_severity.h>
#include <zone.h>
#include <zone_filler.h>

#include <wx/filename.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>
#include <stdexcept>
#include <unordered_set>

using json = nlohmann::json;

namespace
{

inline int nmFromMm( double mm )
{
    return pcbIUScale.mmToIU( mm );
}

inline double mmFromNm( int64_t nm )
{
    return static_cast<double>( nm ) / 1e6;
}

PCB_LAYER_ID parseLayer( const BOARD& board, const json& val )
{
    if( val.is_number_integer() )
        return static_cast<PCB_LAYER_ID>( val.get<int>() );

    if( val.is_string() )
    {
        std::string  name = val.get<std::string>();
        PCB_LAYER_ID id = board.GetLayerID( wxString::FromUTF8( name ) );

        if( id == UNDEFINED_LAYER )
            throw std::runtime_error( "Unknown layer: " + name );

        return id;
    }

    throw std::runtime_error( "Layer must be a string (e.g. \"F.Cu\") or integer layer id" );
}

std::string layerName( const BOARD& board, PCB_LAYER_ID layer )
{
    if( layer == UNDEFINED_LAYER || layer < 0 )
        return "";
    return board.GetLayerName( layer ).ToStdString();
}

PNS::PNS_MODE parseRoutingMode( const std::string& mode )
{
    if( mode == "shove" )
        return PNS::RM_Shove;
    if( mode == "walkaround" )
        return PNS::RM_Walkaround;
    if( mode == "highlight" || mode == "mark_obstacles" )
        return PNS::RM_MarkObstacles;

    throw std::runtime_error( "Unknown routing mode: " + mode
                              + " (expected walkaround | shove | highlight)" );
}

DIRECTION_45::CORNER_MODE parseCornerMode( const std::string& mode )
{
    if( mode == "mitered_45" )
        return DIRECTION_45::MITERED_45;
    if( mode == "mitered_90" )
        return DIRECTION_45::MITERED_90;
    if( mode == "rounded_45" )
        return DIRECTION_45::ROUNDED_45;
    if( mode == "rounded_90" )
        return DIRECTION_45::ROUNDED_90;

    throw std::runtime_error( "Unknown corner_mode: " + mode );
}

int parseDragMode( const std::string& mode )
{
    if( mode == "any" )
        return PNS::DM_ANY;
    if( mode == "segment" )
        return PNS::DM_SEGMENT;
    if( mode == "corner" )
        return PNS::DM_CORNER;
    if( mode == "via" )
        return PNS::DM_VIA;
    if( mode == "free_angle" )
        return PNS::DM_FREE_ANGLE;
    if( mode == "arc" )
        return PNS::DM_ARC;
    if( mode == "component" )
        return PNS::DM_COMPONENT;

    throw std::runtime_error( "Unknown drag_mode: " + mode );
}

PNS::PNS_OPTIMIZATION_EFFORT parseOptimizerEffort( const std::string& effort )
{
    if( effort == "low" || effort == "fast" )
        return PNS::OE_LOW;
    if( effort == "medium" || effort == "balanced" )
        return PNS::OE_MEDIUM;
    if( effort == "full" || effort == "high" )
        return PNS::OE_FULL;

    throw std::runtime_error( "Unknown optimizer_effort: " + effort );
}

std::string severityToString( SEVERITY sev )
{
    switch( sev )
    {
    case RPT_SEVERITY_ERROR:     return "error";
    case RPT_SEVERITY_WARNING:   return "warning";
    case RPT_SEVERITY_INFO:      return "info";
    case RPT_SEVERITY_EXCLUSION: return "exclusion";
    case RPT_SEVERITY_IGNORE:    return "ignore";
    default:                     return "unknown";
    }
}

PNS::ITEM* pickSingleItem( PNS::ROUTER& router, const VECTOR2I& pos, PNS::NET_HANDLE preferredNet,
                           int pnsLayer, bool preferCopperTrackOrVia = false,
                           bool segmentsOnly = false )
{
    const int     slop = nmFromMm( 0.1 );
    PNS::ITEM_SET items = router.QueryHoverItems( pos, slop );
    PNS::ITEM*    best = nullptr;
    int           bestScore = -1;

    for( PNS::ITEM* item : items.Items() )
    {
        if( !item || !item->Layers().Overlaps( pnsLayer ) )
            continue;

        if( item->OfKind( PNS::ITEM::HOLE_T ) )
            continue;

        if( segmentsOnly && !item->OfKind( PNS::ITEM::SEGMENT_T | PNS::ITEM::ARC_T ) )
            continue;

        if( preferredNet && item->Net() != preferredNet )
            continue;

        int score = 0;

        if( preferCopperTrackOrVia )
        {
            if( item->OfKind( PNS::ITEM::VIA_T ) )
                score = 40;
            else if( item->OfKind( PNS::ITEM::SEGMENT_T | PNS::ITEM::ARC_T ) )
                score = 35;
            else if( item->OfKind( PNS::ITEM::SOLID_T ) )
                score = 10;
        }
        else
        {
            if( item->OfKind( PNS::ITEM::SOLID_T ) )
                score = 40;
            else if( item->OfKind( PNS::ITEM::VIA_T ) )
                score = 35;
            else if( item->OfKind( PNS::ITEM::SEGMENT_T | PNS::ITEM::ARC_T ) )
                score = 30;
        }

        if( preferredNet && item->Net() == preferredNet )
            score += 20;

        if( score > bestScore )
        {
            bestScore = score;
            best = item;
        }
    }

    return best;
}

VECTOR2I snapToItem( PNS::ITEM* item, const VECTOR2I& pos )
{
    if( !item )
        return pos;

    if( item->OfKind( PNS::ITEM::SOLID_T ) )
        return static_cast<PNS::SOLID*>( item )->Pos();

    if( item->OfKind( PNS::ITEM::VIA_T ) )
        return static_cast<PNS::VIA*>( item )->Pos();

    if( item->OfKind( PNS::ITEM::SEGMENT_T ) )
    {
        const SEG& seg = static_cast<PNS::SEGMENT*>( item )->Seg();
        int        snapTol = nmFromMm( 0.1 );

        if( ( seg.A - pos ).EuclideanNorm() <= snapTol )
            return seg.A;
        if( ( seg.B - pos ).EuclideanNorm() <= snapTol )
            return seg.B;

        return seg.NearestPoint( pos );
    }

    return pos;
}

std::vector<VECTOR2I> buildStepPoints( const VECTOR2I& from, const VECTOR2I& to )
{
    std::vector<VECTOR2I> out;
    VECTOR2I              delta = to - from;
    double                dist = delta.EuclideanNorm();
    const double          maxStep = static_cast<double>( nmFromMm( 2.0 ) );

    if( dist <= maxStep || dist < 1.0 )
    {
        out.push_back( to );
        return out;
    }

    int steps = std::min( 64, std::max( 2, static_cast<int>( std::ceil( dist / maxStep ) ) ) );

    for( int i = 1; i < steps; ++i )
    {
        double t = static_cast<double>( i ) / static_cast<double>( steps );
        out.emplace_back( from.x + static_cast<int>( std::llround( delta.x * t ) ),
                          from.y + static_cast<int>( std::llround( delta.y * t ) ) );
    }

    out.push_back( to );
    return out;
}

std::string padAttrToString( PAD_ATTRIB attr )
{
    switch( attr )
    {
    case PAD_ATTRIB::PTH:  return "thru_hole";
    case PAD_ATTRIB::SMD:  return "smd";
    case PAD_ATTRIB::CONN: return "connect";
    case PAD_ATTRIB::NPTH: return "np_thru_hole";
    default:               return "unknown";
    }
}

std::unordered_set<int> resolveNetFilter( const BOARD& board, const json& netsArr )
{
    std::unordered_set<int> codes;
    if( !netsArr.is_array() )
        return codes;

    for( const json& n : netsArr )
    {
        if( n.is_number_integer() )
        {
            codes.insert( n.get<int>() );
        }
        else if( n.is_string() )
        {
            NETINFO_ITEM* net = board.FindNet( wxString::FromUTF8( n.get<std::string>() ) );
            if( net )
                codes.insert( net->GetNetCode() );
        }
    }
    return codes;
}

std::string tuningStatusToString( PNS::MEANDER_PLACER_BASE::TUNING_STATUS st )
{
    switch( st )
    {
    case PNS::MEANDER_PLACER_BASE::TUNED:     return "tuned";
    case PNS::MEANDER_PLACER_BASE::TOO_SHORT: return "too_short";
    case PNS::MEANDER_PLACER_BASE::TOO_LONG:  return "too_long";
    default:                                  return "unknown";
    }
}

} // namespace

PnsSession::PnsSession() = default;

PnsSession::~PnsSession()
{
    resetBoard();
}

void PnsSession::resetBoard()
{
    m_interactiveRouting = false;
    m_zonesStale = false;
    m_checkpoints.clear();
    m_namedCheckpoints.clear();
    m_handles.clear();
    m_router.reset();
    m_iface.reset();
    m_settings.reset();

    if( m_board )
    {
        m_board->ClearProject();
        m_board.reset();
    }

    m_settingsMgr.reset();
    m_boardPath.clear();
    m_projectPath.clear();
    m_rulesPath.clear();
}

void PnsSession::ensureLoaded() const
{
    if( !m_board || !m_router )
        throw std::runtime_error( "No board loaded. Call 'load' first." );
}

void PnsSession::reinitDrcEngine( const std::string& rulesPath )
{
    auto drcEngine = std::make_shared<DRC_ENGINE>( m_board.get(), &m_board->GetDesignSettings() );

    if( !rulesPath.empty() )
    {
        wxFileName druFn( wxString::FromUTF8( rulesPath ) );
        if( druFn.FileExists() )
            drcEngine->InitEngine( druFn );
        else
            drcEngine->InitEngine( wxFileName() );
    }
    else
    {
        drcEngine->InitEngine( wxFileName() );
    }

    m_board->GetDesignSettings().m_DRCEngine = drcEngine;
}

void PnsSession::initRouter()
{
    m_interactiveRouting = false;
    m_iface = std::make_unique<PNS_HEADLESS_IFACE>();
    m_router = std::make_unique<PNS::ROUTER>();
    m_settings = std::make_unique<PNS::ROUTING_SETTINGS>( nullptr, std::string() );

    m_board->BuildConnectivity();

    m_iface->SetBoard( m_board.get() );
    m_router->SetInterface( m_iface.get() );
    m_router->ClearWorld();
    m_router->SyncWorld();
    m_router->LoadSettings( m_settings.get() );

    m_settings->SetMode( PNS::RM_Walkaround );
    m_settings->SetRemoveLoops( true );
    m_settings->SetShoveVias( true );
    m_settings->SetOptimizerEffort( PNS::OE_MEDIUM );
}

VIATYPE PnsSession::parseViaType( const std::string& viaType )
{
    if( viaType.empty() || viaType == "through" )
        return VIATYPE::THROUGH;
    if( viaType == "blind" || viaType == "blind_buried" )
        return VIATYPE::BLIND;
    if( viaType == "buried" )
        return VIATYPE::BURIED;
    if( viaType == "microvia" )
        return VIATYPE::MICROVIA;

    throw std::runtime_error( "Unknown via_type: " + viaType
                              + " (expected through | blind | buried | microvia)" );
}

int PnsSession::parseDragModeValue( const std::string& dragMode )
{
    return parseDragMode( dragMode );
}

void PnsSession::applyRoutingSettings( const json& req )
{
    if( !m_settings )
        return;

    m_settings->SetFreeAngleMode( req.value( "free_angle", false ) );
    m_settings->SetShoveVias( req.value( "shove_vias", true ) );
    m_settings->SetRemoveLoops( req.value( "remove_loops", true ) );
    m_settings->SetJumpOverObstacles( req.value( "jump_over_obstacles", false ) );
    bool smooth = req.contains( "smooth_dragged_segments" )
                          ? req.value( "smooth_dragged_segments", true )
                          : req.value( "smooth", true );
    m_settings->SetSmoothDraggedSegments( smooth );
    m_settings->SetOptimizeEntireDraggedTrack( req.value( "optimize_entire_dragged_track", false ) );
    m_settings->SetAutoPosture( req.value( "auto_posture", true ) );
    m_settings->SetSmartPads( req.value( "smart_pads", true ) );
    m_settings->SetAllowDRCViolations( req.value( "allow_drc_violations", false ) );
    m_settings->SetSnapToTracks( req.value( "snap_to_tracks", true ) );
    m_settings->SetSnapToPads( req.value( "snap_to_pads", true ) );

    if( req.contains( "corner_mode" ) && req["corner_mode"].is_string() )
        m_settings->SetCornerMode( parseCornerMode( req["corner_mode"].get<std::string>() ) );
    else
        m_settings->SetCornerMode( DIRECTION_45::MITERED_45 );

    if( req.contains( "optimizer_effort" ) && req["optimizer_effort"].is_string() )
        m_settings->SetOptimizerEffort( parseOptimizerEffort( req["optimizer_effort"].get<std::string>() ) );
    else if( req.contains( "effort" ) && req["effort"].is_string() )
        m_settings->SetOptimizerEffort( parseOptimizerEffort( req["effort"].get<std::string>() ) );
    else
        m_settings->SetOptimizerEffort( PNS::OE_MEDIUM );

    if( m_router )
        m_router->SetOrthoMode( req.value( "ortho_mode", false ) );
}

void PnsSession::applyDiffPairsFromJson( const json& arr, bool merge )
{
    if( !arr.is_array() )
        throw std::runtime_error( "'diff_pairs' must be an array of [p_net, n_net] or {p, n} entries" );

    std::vector<std::pair<std::string, std::string>> pairs;
    if( merge && m_iface )
        pairs = m_iface->ExplicitDiffPairs();

    auto upsertPair = [&]( const std::string& pNet, const std::string& nNet ) {
        if( pNet.empty() || nNet.empty() || pNet == nNet )
            return;
        pairs.erase(
                std::remove_if( pairs.begin(), pairs.end(),
                                [&]( const auto& existing ) {
                                    return existing.first == pNet || existing.second == pNet
                                           || existing.first == nNet || existing.second == nNet;
                                } ),
                pairs.end() );
        pairs.emplace_back( pNet, nNet );
    };

    for( const json& entry : arr )
    {
        if( entry.is_array() && entry.size() == 2 && entry[0].is_string() && entry[1].is_string() )
        {
            upsertPair( entry[0].get<std::string>(), entry[1].get<std::string>() );
        }
        else if( entry.is_object() )
        {
            std::string pNet;
            std::string nNet;
            if( entry.contains( "p" ) && entry["p"].is_string() )
                pNet = entry["p"].get<std::string>();
            else if( entry.contains( "p_net" ) && entry["p_net"].is_string() )
                pNet = entry["p_net"].get<std::string>();
            if( entry.contains( "n" ) && entry["n"].is_string() )
                nNet = entry["n"].get<std::string>();
            else if( entry.contains( "n_net" ) && entry["n_net"].is_string() )
                nNet = entry["n_net"].get<std::string>();
            if( pNet.empty() || nNet.empty() )
                throw std::runtime_error( "Each diff_pairs object requires 'p'/'n' (or 'p_net'/'n_net') strings" );
            upsertPair( pNet, nNet );
        }
        else
        {
            throw std::runtime_error( "Each diff_pairs entry must be [p_net, n_net] or {p, n}" );
        }
    }

    if( m_iface )
        m_iface->SetExplicitDiffPairs( pairs );
    m_handles.setExplicitDiffPairs( pairs );
}

bool PnsSession::extractTempDiffPair( const json& req, std::string& outPNet,
                                      std::string& outNNet ) const
{
    const json* spec = nullptr;
    if( req.contains( "diff_pair_nets" ) && req["diff_pair_nets"].is_array() )
        spec = &req["diff_pair_nets"];
    else if( req.contains( "diff_pair" ) && req["diff_pair"].is_array() )
        spec = &req["diff_pair"];

    if( !spec )
        return false;

    if( spec->size() != 2 || !( *spec )[0].is_string() || !( *spec )[1].is_string() )
        throw std::runtime_error( "'diff_pair_nets' must be a 2-element string array [p_net, n_net]" );

    outPNet = ( *spec )[0].get<std::string>();
    outNNet = ( *spec )[1].get<std::string>();
    if( outPNet.empty() || outNNet.empty() || outPNet == outNNet )
        throw std::runtime_error( "'diff_pair_nets' must name two distinct non-empty nets" );

    return true;
}

json PnsSession::cmdSetDiffPairs( const json& req )
{
    ensureLoaded();

    bool merge = req.value( "merge", false );
    if( req.contains( "diff_pairs" ) )
        applyDiffPairsFromJson( req["diff_pairs"], merge );
    else if( !merge )
    {
        if( m_iface )
            m_iface->ClearExplicitDiffPairs();
        m_handles.clearExplicitDiffPairs();
    }

    if( m_router && m_router->GetRuleResolver() )
        m_router->GetRuleResolver()->ClearCaches();
    m_handles.refreshOpens( *m_board );

    json outPairs = json::array();
    if( m_iface )
    {
        for( const auto& [pNet, nNet] : m_iface->ExplicitDiffPairs() )
            outPairs.push_back( { pNet, nNet } );
    }

    return json{
        { "ok", true },
        { "count", static_cast<int>( outPairs.size() ) },
        { "diff_pairs", outPairs }
    };
}

json PnsSession::cmdGetDiffPairs( const json& )
{
    ensureLoaded();

    json outPairs = json::array();
    if( m_iface )
    {
        for( const auto& [pNet, nNet] : m_iface->ExplicitDiffPairs() )
            outPairs.push_back( { pNet, nNet } );
    }

    return json{
        { "ok", true },
        { "count", static_cast<int>( outPairs.size() ) },
        { "diff_pairs", outPairs }
    };
}

void PnsSession::resyncWorld()
{
    if( m_router )
    {
        if( m_router->GetRuleResolver() )
        {
            m_router->GetRuleResolver()->ClearCaches();
            m_router->GetRuleResolver()->ClearTemporaryCaches();
        }
        m_router->ClearWorld();
        m_router->SyncWorld();
    }
}

json PnsSession::serializeDesignRules() const
{
    const BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    json                         out{
        { "min_clearance_mm", mmFromNm( bds.m_MinClearance ) },
        { "min_track_width_mm", mmFromNm( bds.m_TrackMinWidth ) },
        { "min_via_diameter_mm", mmFromNm( bds.m_ViasMinSize ) },
        { "min_through_drill_mm", mmFromNm( bds.m_MinThroughDrill ) },
        { "min_via_annular_width_mm", mmFromNm( bds.m_ViasMinAnnularWidth ) },
        { "min_microvia_diameter_mm", mmFromNm( bds.m_MicroViasMinSize ) },
        { "min_microvia_drill_mm", mmFromNm( bds.m_MicroViasMinDrill ) },
        { "copper_edge_clearance_mm", mmFromNm( bds.m_CopperEdgeClearance ) },
        { "hole_clearance_mm", mmFromNm( bds.m_HoleClearance ) },
        { "hole_to_hole_mm", mmFromNm( bds.m_HoleToHoleMin ) }
    };

    if( bds.m_NetSettings )
    {
        if( auto def = bds.m_NetSettings->GetDefaultNetclass() )
        {
            out["default_netclass"] = {
                { "clearance_mm", mmFromNm( def->GetClearance() ) },
                { "track_width_mm", mmFromNm( def->GetTrackWidth() ) },
                { "via_diameter_mm", mmFromNm( def->GetViaDiameter() ) },
                { "via_drill_mm", mmFromNm( def->GetViaDrill() ) },
                { "diff_pair_width_mm", mmFromNm( def->GetDiffPairWidth() ) },
                { "diff_pair_gap_mm", mmFromNm( def->GetDiffPairGap() ) }
            };
        }
    }

    return out;
}

json PnsSession::serializeWipState() const
{
    json segs = json::array();
    json head = nullptr;
    std::string curLayerName;
    bool placingVia = false;

    if( m_router && m_router->RoutingInProgress() )
    {
        placingVia = m_router->IsPlacingVia();
        PCB_LAYER_ID curLayer = m_iface->GetBoardLayerFromPNSLayer( m_router->GetCurrentLayer() );
        curLayerName = layerName( *m_board, curLayer );

        if( PNS::PLACEMENT_ALGO* placer = m_router->Placer() )
        {
            VECTOR2I endPt = placer->CurrentEnd();
            head = json{ mmFromNm( endPt.x ), mmFromNm( endPt.y ) };

            const PNS::ITEM_SET traces = placer->Traces();
            for( const PNS::ITEM* item : traces.CItems() )
            {
                if( !item )
                    continue;
                if( item->OfKind( PNS::ITEM::LINE_T ) )
                {
                    const PNS::LINE* line = static_cast<const PNS::LINE*>( item );
                    std::string      lname = layerName( *m_board, m_iface->GetBoardLayerFromPNSLayer( line->Layer() ) );
                    const SHAPE_LINE_CHAIN& chain = line->CLine();
                    for( int i = 0; i < chain.SegmentCount(); ++i )
                    {
                        const SEG& s = chain.CSegment( i );
                        segs.push_back( {
                            { "kind", "segment" },
                            { "x1_mm", mmFromNm( s.A.x ) },
                            { "y1_mm", mmFromNm( s.A.y ) },
                            { "x2_mm", mmFromNm( s.B.x ) },
                            { "y2_mm", mmFromNm( s.B.y ) },
                            { "width_mm", mmFromNm( line->Width() ) },
                            { "layer", lname }
                        } );
                    }
                }
                else if( item->OfKind( PNS::ITEM::SEGMENT_T ) )
                {
                    const PNS::SEGMENT* seg = static_cast<const PNS::SEGMENT*>( item );
                    const SEG&          s = seg->Seg();
                    std::string         lname = layerName( *m_board, m_iface->GetBoardLayerFromPNSLayer( seg->Layer() ) );
                    segs.push_back( {
                        { "kind", "segment" },
                        { "x1_mm", mmFromNm( s.A.x ) },
                        { "y1_mm", mmFromNm( s.A.y ) },
                        { "x2_mm", mmFromNm( s.B.x ) },
                        { "y2_mm", mmFromNm( s.B.y ) },
                        { "width_mm", mmFromNm( seg->Width() ) },
                        { "layer", lname }
                    } );
                }
                else if( item->OfKind( PNS::ITEM::VIA_T ) )
                {
                    const PNS::VIA* via = static_cast<const PNS::VIA*>( item );
                    segs.push_back( {
                        { "kind", "via" },
                        { "x_mm", mmFromNm( via->Pos().x ) },
                        { "y_mm", mmFromNm( via->Pos().y ) },
                        { "diameter_mm", mmFromNm( via->Diameter( 0 ) ) },
                        { "drill_mm", mmFromNm( via->Drill() ) }
                    } );
                }
            }
        }
    }

    return json{
        { "routing", m_interactiveRouting && m_router && m_router->RoutingInProgress() },
        { "head_mm", head },
        { "layer", curLayerName },
        { "placing_via", placingVia },
        { "wip_segments", segs }
    };
}

json PnsSession::handleCommand( const json& req )
{
    if( !req.is_object() || !req.contains( "cmd" ) || !req["cmd"].is_string() )
        return json{ { "ok", false }, { "error", "Request must be a JSON object with string 'cmd'" } };

    const std::string cmd = req["cmd"].get<std::string>();

    try
    {
        json res;
        if( cmd == "ping" )
            res = json{ { "ok", true }, { "pong", true }, { "kicad_version", GetSemanticVersion().ToStdString() } };
        else if( cmd == "load" )
            res = cmdLoad( req );
        else if( cmd == "save" )
            res = cmdSave( req );
        else if( cmd == "board_info" )
            res = cmdBoardInfo( req );
        else if( cmd == "measure_net" )
            res = cmdMeasureNet( req );
        else if( cmd == "get_design_rules" )
            res = cmdGetDesignRules( req );
        else if( cmd == "set_design_rules" )
            res = cmdSetDesignRules( req );
        else if( cmd == "set_diff_pairs" )
            res = cmdSetDiffPairs( req );
        else if( cmd == "get_diff_pairs" )
            res = cmdGetDiffPairs( req );
        else if( cmd == "checkpoint" )
            res = cmdCheckpoint( req );
        else if( cmd == "rollback" )
            res = cmdRollback( req );
        else if( cmd == "release_checkpoint" )
            res = cmdReleaseCheckpoint( req );
        else if( cmd == "list_checkpoints" )
            res = cmdListCheckpoints( req );
        else if( cmd == "triage" )
            res = cmdTriage( req );
        else if( cmd == "inspect" )
            res = cmdInspect( req );
        else if( cmd == "auto_route" || cmd == "swap_route" )
            res = cmdAutoRoute( req );
        else if( cmd == "route_diff_pair" )
            res = cmdRouteDiffPair( req );
        else if( cmd == "edit_local" )
            res = cmdEditLocal( req );
        else if( cmd == "polish" )
            res = cmdPolish( req );
        else if( cmd == "find_via_spots" )
            res = cmdFindViaSpots( req );
        else if( cmd == "render_view" )
            res = cmdRenderView( req );
        else if( cmd == "route_track" )
            res = cmdRouteTrack( req );
        else if( cmd == "drag_track" )
            res = cmdDragTrack( req );
        else if( cmd == "tune_length" )
            res = cmdTuneLength( req );
        else if( cmd == "start_route" )
            res = cmdStartRoute( req );
        else if( cmd == "route_move" )
            res = cmdRouteMove( req );
        else if( cmd == "route_fix" )
            res = cmdRouteFix( req );
        else if( cmd == "route_via" )
            res = cmdRouteVia( req );
        else if( cmd == "route_flip_posture" )
            res = cmdRouteFlipPosture( req );
        else if( cmd == "route_undo_segment" )
            res = cmdRouteUndoSegment( req );
        else if( cmd == "route_finish" )
            res = cmdRouteFinish( req );
        else if( cmd == "route_cancel" )
            res = cmdRouteCancel( req );
        else if( cmd == "cleanup_tracks" )
            res = cmdCleanupTracks( req );
        else if( cmd == "optimize_tracks" )
            res = cmdOptimizeTracks( req );
        else if( cmd == "fill_zones" )
            res = cmdFillZones( req );
        else if( cmd == "unfill_zones" )
            res = cmdUnfillZones( req );
        else if( cmd == "lock_items" )
            res = cmdLockItems( req );
        else if( cmd == "delete_net_tracks" )
            res = cmdDeleteNetTracks( req );
        else if( cmd == "delete_items" )
            res = cmdDeleteItems( req );
        else if( cmd == "add_track" )
            res = cmdAddTrack( req );
        else if( cmd == "add_via" )
            res = cmdAddVia( req );
        else if( cmd == "place_footprints" )
            res = cmdPlaceFootprints( req );
        else if( cmd == "sync_netlist" )
            res = cmdSyncNetlist( req );
        else if( cmd == "run_drc" )
            res = cmdRunDrc( req );
        else
            res = json{ { "ok", false }, { "error", "Unknown command: " + cmd } };

        if( req.contains( "id" ) )
            res["id"] = req["id"];

        return res;
    }
    catch( const IO_ERROR& ioe )
    {
        json res{ { "ok", false }, { "error", ioe.What().ToStdString() } };
        if( req.contains( "id" ) )
            res["id"] = req["id"];
        return res;
    }
    catch( const std::exception& e )
    {
        json res{ { "ok", false }, { "error", e.what() } };
        if( req.contains( "id" ) )
            res["id"] = req["id"];
        return res;
    }
}

json PnsSession::cmdLoad( const json& req )
{
    if( !req.contains( "board" ) || !req["board"].is_string() )
        throw std::runtime_error( "'load' requires string field 'board'" );

    resetBoard();

    m_boardPath = req["board"].get<std::string>();
    wxFileName boardFn( wxString::FromUTF8( m_boardPath ) );

    if( !boardFn.FileExists() )
        throw std::runtime_error( "Board file does not exist: " + m_boardPath );

    wxFileName proFn = boardFn;
    proFn.SetExt( wxT( "kicad_pro" ) );
    if( req.contains( "project" ) && req["project"].is_string() && !req["project"].get<std::string>().empty() )
        proFn = wxFileName( wxString::FromUTF8( req["project"].get<std::string>() ) );

    wxFileName druFn = boardFn;
    druFn.SetExt( wxT( "kicad_dru" ) );
    if( req.contains( "rules" ) && req["rules"].is_string() && !req["rules"].get<std::string>().empty() )
        druFn = wxFileName( wxString::FromUTF8( req["rules"].get<std::string>() ) );

    m_settingsMgr = std::make_unique<SETTINGS_MANAGER>();
    bool projectLoaded = false;

    if( proFn.FileExists() )
    {
        m_settingsMgr->LoadProject( proFn.GetFullPath() );
        m_projectPath = proFn.GetFullPath().ToStdString();
        projectLoaded = true;
    }

    PCB_IO_KICAD_SEXPR io;
    m_board.reset( io.LoadBoard( boardFn.GetFullPath(), nullptr, nullptr ) );

    if( !m_board )
        throw std::runtime_error( "Failed to load board: " + m_boardPath );

    m_board->SetFileName( boardFn.GetFullPath() );

    if( projectLoaded )
        m_board->SetProject( &m_settingsMgr->Prj() );

    bool rulesLoaded = druFn.FileExists();
    if( rulesLoaded )
        m_rulesPath = druFn.GetFullPath().ToStdString();

    reinitDrcEngine( m_rulesPath );
    m_board->BuildListOfNets();
    m_board->SynchronizeNetsAndNetClasses( false );
    initRouter();
    m_handles.clear();
    if( req.contains( "diff_pairs" ) && req["diff_pairs"].is_array() )
        applyDiffPairsFromJson( req["diff_pairs"], false );
    m_handles.syncTracksAndVias( *m_board );
    m_handles.refreshOpens( *m_board );

    return json{
        { "ok", true },
        { "board", m_boardPath },
        { "project_loaded", projectLoaded },
        { "rules_loaded", rulesLoaded },
        { "copper_layers", m_board->GetCopperLayerCount() },
        { "net_count", m_board->GetNetCount() },
        { "footprint_count", static_cast<int>( m_board->Footprints().size() ) },
        { "zone_count", static_cast<int>( m_board->Zones().size() ) },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "diff_pair_count", static_cast<int>( m_iface->ExplicitDiffPairs().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdSave( const json& req )
{
    ensureLoaded();

    std::string outPath = req.value( "output", m_boardPath );
    if( outPath.empty() )
        throw std::runtime_error( "'save' requires 'output' path" );

    PCB_IO_KICAD_SEXPR io;
    io.SaveBoard( wxString::FromUTF8( outPath ), m_board.get() );

    return json{
        { "ok", true },
        { "output", outPath },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdBoardInfo( const json& req )
{
    ensureLoaded();

    bool includePads = req.value( "include_pads", true );
    bool includeTracks = req.value( "include_tracks", true );
    bool includeRatsnest = req.value( "include_ratsnest", true );
    bool includeFootprints = req.value( "include_footprints", false );
    bool includeZones = req.value( "include_zones", false );
    bool includeOutline = req.value( "include_outline", false );
    bool includeRules = req.value( "include_rules", false );

    json layers = json::array();
    LSET enabledCopper = m_board->GetEnabledLayers() & LSET::AllCuMask();

    for( PCB_LAYER_ID lid : enabledCopper.Seq() )
    {
        layers.push_back( {
            { "id", static_cast<int>( lid ) },
            { "name", layerName( *m_board, lid ) },
            { "pns_layer", m_iface->GetPNSLayerFromBoardLayer( lid ) }
        } );
    }

    json nets = json::array();
    for( const auto& [code, netItem] : m_board->GetNetInfo().NetsByNetcode() )
    {
        if( !netItem )
            continue;
        nets.push_back( {
            { "code", code },
            { "name", netItem->GetNetname().ToStdString() },
            { "netclass", netItem->GetNetClass() ? netItem->GetNetClass()->GetName().ToStdString() : "" }
        } );
    }

    BOX2I bbox = m_board->GetBoardEdgesBoundingBox();
    if( bbox.GetWidth() == 0 && bbox.GetHeight() == 0 )
        bbox = m_board->GetBoundingBox();

    json result{
        { "ok", true },
        { "board", m_boardPath },
        { "copper_layers", m_board->GetCopperLayerCount() },
        { "board_bbox_mm", {
            { "min_x", mmFromNm( bbox.GetLeft() ) },
            { "min_y", mmFromNm( bbox.GetTop() ) },
            { "max_x", mmFromNm( bbox.GetRight() ) },
            { "max_y", mmFromNm( bbox.GetBottom() ) }
        } },
        { "layers", layers },
        { "nets", nets },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };

    if( includeRules )
        result["design_rules"] = serializeDesignRules();

    if( includeFootprints )
    {
        json fps = json::array();
        for( FOOTPRINT* fp : m_board->Footprints() )
        {
            VECTOR2I pos = fp->GetPosition();
            BOX2I    fb = fp->GetBoundingBox( false );
            fps.push_back( {
                { "ref", fp->GetReference().ToStdString() },
                { "value", fp->GetValue().ToStdString() },
                { "x_mm", mmFromNm( pos.x ) },
                { "y_mm", mmFromNm( pos.y ) },
                { "orientation_deg", fp->GetOrientation().AsDegrees() },
                { "layer", layerName( *m_board, fp->GetLayer() ) },
                { "pad_count", static_cast<int>( fp->Pads().size() ) },
                { "bbox_mm", {
                    { "min_x", mmFromNm( fb.GetLeft() ) },
                    { "min_y", mmFromNm( fb.GetTop() ) },
                    { "max_x", mmFromNm( fb.GetRight() ) },
                    { "max_y", mmFromNm( fb.GetBottom() ) }
                } }
            } );
        }
        result["footprints"] = fps;
    }

    if( includePads )
    {
        json pads = json::array();
        for( FOOTPRINT* fp : m_board->Footprints() )
        {
            std::string ref = fp->GetReference().ToStdString();
            for( PAD* pad : fp->Pads() )
            {
                VECTOR2I pos = pad->GetPosition();
                json     padLayers = json::array();
                LSET     cuSet = pad->GetLayerSet() & enabledCopper;
                LSEQ     cuSeq = cuSet.Seq();
                for( PCB_LAYER_ID lid : cuSeq )
                    padLayers.push_back( layerName( *m_board, lid ) );
                PCB_LAYER_ID sizeLayer = cuSeq.empty() ? F_Cu : cuSeq.front();
                VECTOR2I     sz = pad->GetSize( sizeLayer );

                pads.push_back( {
                    { "ref", ref },
                    { "pad", pad->GetNumber().ToStdString() },
                    { "x_mm", mmFromNm( pos.x ) },
                    { "y_mm", mmFromNm( pos.y ) },
                    { "w_mm", mmFromNm( sz.x ) },
                    { "h_mm", mmFromNm( sz.y ) },
                    { "net_code", pad->GetNetCode() },
                    { "net", pad->GetNetname().ToStdString() },
                    { "type", padAttrToString( pad->GetAttribute() ) },
                    { "layers", padLayers }
                } );
            }
        }
        result["pads"] = pads;
    }

    if( includeTracks )
    {
        json tracks = json::array();
        json vias = json::array();

        for( PCB_TRACK* item : m_board->Tracks() )
        {
            if( item->Type() == PCB_VIA_T )
            {
                PCB_VIA* via = static_cast<PCB_VIA*>( item );
                VECTOR2I pos = via->GetPosition();
                vias.push_back( {
                    { "uuid", via->m_Uuid.AsStdString() },
                    { "x_mm", mmFromNm( pos.x ) },
                    { "y_mm", mmFromNm( pos.y ) },
                    { "diameter_mm", mmFromNm( via->GetWidth( F_Cu ) ) },
                    { "drill_mm", mmFromNm( via->GetDrillValue() ) },
                    { "top_layer", layerName( *m_board, via->TopLayer() ) },
                    { "bottom_layer", layerName( *m_board, via->BottomLayer() ) },
                    { "net_code", via->GetNetCode() },
                    { "net", via->GetNetname().ToStdString() },
                    { "locked", via->IsLocked() }
                } );
            }
            else if( item->Type() == PCB_ARC_T )
            {
                PCB_ARC* arc = static_cast<PCB_ARC*>( item );
                tracks.push_back( {
                    { "kind", "arc" },
                    { "uuid", arc->m_Uuid.AsStdString() },
                    { "x1_mm", mmFromNm( arc->GetStart().x ) },
                    { "y1_mm", mmFromNm( arc->GetStart().y ) },
                    { "mid_x_mm", mmFromNm( arc->GetMid().x ) },
                    { "mid_y_mm", mmFromNm( arc->GetMid().y ) },
                    { "x2_mm", mmFromNm( arc->GetEnd().x ) },
                    { "y2_mm", mmFromNm( arc->GetEnd().y ) },
                    { "width_mm", mmFromNm( arc->GetWidth() ) },
                    { "layer", layerName( *m_board, arc->GetLayer() ) },
                    { "net_code", arc->GetNetCode() },
                    { "net", arc->GetNetname().ToStdString() },
                    { "locked", arc->IsLocked() }
                } );
            }
            else
            {
                tracks.push_back( {
                    { "kind", "segment" },
                    { "uuid", item->m_Uuid.AsStdString() },
                    { "x1_mm", mmFromNm( item->GetStart().x ) },
                    { "y1_mm", mmFromNm( item->GetStart().y ) },
                    { "x2_mm", mmFromNm( item->GetEnd().x ) },
                    { "y2_mm", mmFromNm( item->GetEnd().y ) },
                    { "width_mm", mmFromNm( item->GetWidth() ) },
                    { "layer", layerName( *m_board, item->GetLayer() ) },
                    { "net_code", item->GetNetCode() },
                    { "net", item->GetNetname().ToStdString() },
                    { "locked", item->IsLocked() }
                } );
            }
        }

        result["tracks"] = tracks;
        result["vias"] = vias;
    }

    if( includeZones )
    {
        json zones = json::array();
        for( ZONE* z : m_board->Zones() )
        {
            json zLayers = json::array();
            LSET cuSet = z->GetLayerSet() & enabledCopper;
            for( PCB_LAYER_ID lid : cuSet.Seq() )
                zLayers.push_back( layerName( *m_board, lid ) );

            json outlinePts = json::array();
            if( const SHAPE_POLY_SET* poly = z->Outline() )
            {
                if( poly->OutlineCount() > 0 )
                {
                    const SHAPE_LINE_CHAIN& lc = poly->COutline( 0 );
                    for( int i = 0; i < lc.PointCount(); ++i )
                        outlinePts.push_back( { mmFromNm( lc.CPoint( i ).x ), mmFromNm( lc.CPoint( i ).y ) } );
                }
            }

            zones.push_back( {
                { "uuid", z->m_Uuid.AsStdString() },
                { "net_code", z->GetNetCode() },
                { "net", z->GetNetname().ToStdString() },
                { "layers", zLayers },
                { "is_rule_area", z->GetIsRuleArea() },
                { "is_filled", z->IsFilled() },
                { "no_tracks", z->GetDoNotAllowTracks() },
                { "no_vias", z->GetDoNotAllowVias() },
                { "no_fills", z->GetDoNotAllowZoneFills() },
                { "outline_mm", outlinePts }
            } );
        }
        result["zones"] = zones;
    }

    if( includeOutline )
    {
        json outline = json::array();
        SHAPE_POLY_SET boardOutline;
        if( m_board->GetBoardPolygonOutlines( boardOutline, false ) && boardOutline.OutlineCount() > 0 )
        {
            for( int oi = 0; oi < boardOutline.OutlineCount(); ++oi )
            {
                json                    ring = json::array();
                const SHAPE_LINE_CHAIN& lc = boardOutline.COutline( oi );
                for( int i = 0; i < lc.PointCount(); ++i )
                    ring.push_back( { mmFromNm( lc.CPoint( i ).x ), mmFromNm( lc.CPoint( i ).y ) } );
                outline.push_back( ring );
            }
        }
        result["board_outline_mm"] = outline;
    }

    if( includeRatsnest )
    {
        json ratsnest = json::array();
        auto conn = m_board->GetConnectivity();

        for( const auto& [code, netItem] : m_board->GetNetInfo().NetsByNetcode() )
        {
            if( code <= 0 || !netItem )
                continue;

            RN_NET* rn = conn->GetRatsnestForNet( code );
            if( !rn )
                continue;

            for( const CN_EDGE& edge : rn->GetEdges() )
            {
                VECTOR2I a = edge.GetSourcePos();
                VECTOR2I b = edge.GetTargetPos();
                double   lenMm = mmFromNm( static_cast<int64_t>( std::llround( ( b - a ).EuclideanNorm() ) ) );
                ratsnest.push_back( {
                    { "net_code", code },
                    { "net", netItem->GetNetname().ToStdString() },
                    { "x1_mm", mmFromNm( a.x ) },
                    { "y1_mm", mmFromNm( a.y ) },
                    { "x2_mm", mmFromNm( b.x ) },
                    { "y2_mm", mmFromNm( b.y ) },
                    { "length_mm", lenMm }
                } );
            }
        }
        result["ratsnest"] = ratsnest;
    }

    return result;
}

json PnsSession::cmdMeasureNet( const json& req )
{
    ensureLoaded();

    std::unordered_set<int> filterCodes;
    bool                    filterActive = false;

    if( req.contains( "net" ) )
    {
        filterActive = true;
        if( req["net"].is_number_integer() )
            filterCodes.insert( req["net"].get<int>() );
        else if( req["net"].is_string() )
        {
            NETINFO_ITEM* n = m_board->FindNet( wxString::FromUTF8( req["net"].get<std::string>() ) );
            if( !n )
                throw std::runtime_error( "Unknown net: " + req["net"].get<std::string>() );
            filterCodes.insert( n->GetNetCode() );
        }
    }
    else if( req.contains( "nets" ) && req["nets"].is_array() )
    {
        filterActive = true;
        filterCodes = resolveNetFilter( *m_board, req["nets"] );
    }

    struct NetStats
    {
        std::string                   name;
        double                        lengthMm = 0.0;
        int                           segments = 0;
        int                           arcs = 0;
        int                           vias = 0;
        std::map<std::string, double> lengthByLayer;
    };

    std::map<int, NetStats> stats;

    for( const auto& [code, netItem] : m_board->GetNetInfo().NetsByNetcode() )
    {
        if( code <= 0 || !netItem )
            continue;
        if( filterActive && !filterCodes.count( code ) )
            continue;
        stats[code].name = netItem->GetNetname().ToStdString();
    }

    for( PCB_TRACK* item : m_board->Tracks() )
    {
        int code = item->GetNetCode();
        if( code <= 0 )
            continue;
        if( filterActive && !filterCodes.count( code ) )
            continue;

        NetStats& st = stats[code];
        if( st.name.empty() )
            st.name = item->GetNetname().ToStdString();

        if( item->Type() == PCB_VIA_T )
        {
            st.vias += 1;
        }
        else if( item->Type() == PCB_ARC_T )
        {
            PCB_ARC* arc = static_cast<PCB_ARC*>( item );
            double   len = mmFromNm( static_cast<int64_t>( std::llround( arc->GetLength() ) ) );
            st.arcs += 1;
            st.lengthMm += len;
            st.lengthByLayer[layerName( *m_board, arc->GetLayer() )] += len;
        }
        else
        {
            double len = mmFromNm( static_cast<int64_t>( std::llround( item->GetLength() ) ) );
            st.segments += 1;
            st.lengthMm += len;
            st.lengthByLayer[layerName( *m_board, item->GetLayer() )] += len;
        }
    }

    json netsOut = json::array();
    for( const auto& [code, st] : stats )
    {
        netsOut.push_back( {
            { "net_code", code },
            { "net", st.name },
            { "length_mm", st.lengthMm },
            { "segments", st.segments },
            { "arcs", st.arcs },
            { "vias", st.vias },
            { "length_by_layer_mm", st.lengthByLayer }
        } );
    }

    json out{ { "ok", true }, { "nets", netsOut } };

    if( req.contains( "diff_pair" ) && req["diff_pair"].is_array() && req["diff_pair"].size() == 2 )
    {
        NETINFO_ITEM* np = m_board->FindNet( wxString::FromUTF8( req["diff_pair"][0].get<std::string>() ) );
        NETINFO_ITEM* nn = m_board->FindNet( wxString::FromUTF8( req["diff_pair"][1].get<std::string>() ) );
        double        lp = ( np && stats.count( np->GetNetCode() ) ) ? stats[np->GetNetCode()].lengthMm : 0.0;
        double        ln = ( nn && stats.count( nn->GetNetCode() ) ) ? stats[nn->GetNetCode()].lengthMm : 0.0;
        out["diff_pair_skew_mm"] = lp - ln;
        out["diff_pair_abs_skew_mm"] = std::abs( lp - ln );
    }

    return out;
}

json PnsSession::cmdGetDesignRules( const json& )
{
    ensureLoaded();
    return json{
        { "ok", true },
        { "rules", serializeDesignRules() }
    };
}

json PnsSession::cmdSetDesignRules( const json& req )
{
    ensureLoaded();

    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();

    if( req.contains( "min_clearance_mm" ) )
        bds.m_MinClearance = nmFromMm( req["min_clearance_mm"].get<double>() );
    if( req.contains( "min_track_width_mm" ) )
        bds.m_TrackMinWidth = nmFromMm( req["min_track_width_mm"].get<double>() );
    if( req.contains( "min_via_diameter_mm" ) )
        bds.m_ViasMinSize = nmFromMm( req["min_via_diameter_mm"].get<double>() );
    if( req.contains( "min_through_drill_mm" ) )
        bds.m_MinThroughDrill = nmFromMm( req["min_through_drill_mm"].get<double>() );
    if( req.contains( "min_via_annular_width_mm" ) )
        bds.m_ViasMinAnnularWidth = nmFromMm( req["min_via_annular_width_mm"].get<double>() );
    if( req.contains( "copper_edge_clearance_mm" ) )
        bds.m_CopperEdgeClearance = nmFromMm( req["copper_edge_clearance_mm"].get<double>() );
    if( req.contains( "hole_clearance_mm" ) )
        bds.m_HoleClearance = nmFromMm( req["hole_clearance_mm"].get<double>() );
    if( req.contains( "hole_to_hole_mm" ) )
        bds.m_HoleToHoleMin = nmFromMm( req["hole_to_hole_mm"].get<double>() );

    if( bds.m_NetSettings )
    {
        if( auto def = bds.m_NetSettings->GetDefaultNetclass() )
        {
            if( req.contains( "clearance_mm" ) )
                def->SetClearance( nmFromMm( req["clearance_mm"].get<double>() ) );
            if( req.contains( "track_width_mm" ) )
                def->SetTrackWidth( nmFromMm( req["track_width_mm"].get<double>() ) );
            if( req.contains( "via_diameter_mm" ) )
                def->SetViaDiameter( nmFromMm( req["via_diameter_mm"].get<double>() ) );
            if( req.contains( "via_drill_mm" ) )
                def->SetViaDrill( nmFromMm( req["via_drill_mm"].get<double>() ) );
            if( req.contains( "diff_pair_width_mm" ) )
                def->SetDiffPairWidth( nmFromMm( req["diff_pair_width_mm"].get<double>() ) );
            if( req.contains( "diff_pair_gap_mm" ) )
                def->SetDiffPairGap( nmFromMm( req["diff_pair_gap_mm"].get<double>() ) );
        }
    }

    reinitDrcEngine( m_rulesPath );
    m_board->SynchronizeNetsAndNetClasses( false );
    resyncWorld();

    return json{
        { "ok", true },
        { "rules", serializeDesignRules() }
    };
}

json PnsSession::cmdCheckpoint( const json& req )
{
    ensureLoaded();

    Checkpoint ckpt;
    ckpt.tracks.reserve( m_board->Tracks().size() );

    for( PCB_TRACK* item : m_board->Tracks() )
        ckpt.tracks.emplace_back( static_cast<BOARD_ITEM*>( item->Clone() ) );

    int64_t id = m_nextCheckpointId++;
    ckpt.id = id;
    ckpt.unroutedCount = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );

    std::string name = req.value( "name", std::string() );
    if( !name.empty() )
    {
        auto prev = m_namedCheckpoints.find( name );
        if( prev != m_namedCheckpoints.end() )
            m_checkpoints.erase( prev->second );
        ckpt.name = name;
        m_namedCheckpoints[name] = id;
    }

    m_checkpoints.emplace( id, std::move( ckpt ) );

    json res{
        { "ok", true },
        { "checkpoint_id", id },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
    if( !name.empty() )
        res["name"] = name;
    return res;
}

json PnsSession::cmdRollback( const json& req )
{
    ensureLoaded();

    int64_t id = -1;
    if( req.contains( "checkpoint_id" ) && req["checkpoint_id"].is_number_integer() )
    {
        id = req["checkpoint_id"].get<int64_t>();
    }
    else if( req.contains( "name" ) && req["name"].is_string() )
    {
        std::string name = req["name"].get<std::string>();
        auto        nit = m_namedCheckpoints.find( name );
        if( nit == m_namedCheckpoints.end() )
            throw std::runtime_error( "Unknown checkpoint name: '" + name + "'" );
        id = nit->second;
    }
    else
    {
        throw std::runtime_error( "'rollback' requires integer 'checkpoint_id' or string 'name'" );
    }

    auto it = m_checkpoints.find( id );

    if( it == m_checkpoints.end() )
        throw std::runtime_error( "Unknown checkpoint_id: " + std::to_string( id ) );

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();
    m_interactiveRouting = false;

    std::vector<BOARD_ITEM*> current;
    current.reserve( m_board->Tracks().size() );
    for( PCB_TRACK* item : m_board->Tracks() )
        current.push_back( item );

    for( BOARD_ITEM* item : current )
    {
        m_board->Remove( item );
        delete item;
    }

    for( const std::unique_ptr<BOARD_ITEM>& saved : it->second.tracks )
        m_board->Add( static_cast<BOARD_ITEM*>( saved->Clone() ), ADD_MODE::APPEND );

    m_board->SynchronizeNetsAndNetClasses( false );
    m_board->BuildConnectivity();
    resyncWorld();
    m_handles.syncTracksAndVias( *m_board );
    m_handles.refreshOpens( *m_board );

    std::string ckptName = it->second.name;
    if( req.value( "release", false ) )
    {
        if( !ckptName.empty() )
            m_namedCheckpoints.erase( ckptName );
        m_checkpoints.erase( it );
    }

    json res{
        { "ok", true },
        { "checkpoint_id", id },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
    if( !ckptName.empty() )
        res["name"] = ckptName;
    return res;
}

json PnsSession::cmdReleaseCheckpoint( const json& req )
{
    ensureLoaded();

    int64_t id = -1;
    if( req.contains( "checkpoint_id" ) && req["checkpoint_id"].is_number_integer() )
    {
        id = req["checkpoint_id"].get<int64_t>();
    }
    else if( req.contains( "name" ) && req["name"].is_string() )
    {
        std::string name = req["name"].get<std::string>();
        auto        nit = m_namedCheckpoints.find( name );
        if( nit != m_namedCheckpoints.end() )
            id = nit->second;
    }
    else
    {
        throw std::runtime_error( "'release_checkpoint' requires integer 'checkpoint_id' or string 'name'" );
    }

    bool erased = false;
    auto it = m_checkpoints.find( id );
    if( it != m_checkpoints.end() )
    {
        if( !it->second.name.empty() )
            m_namedCheckpoints.erase( it->second.name );
        m_checkpoints.erase( it );
        erased = true;
    }
    return json{ { "ok", true }, { "checkpoint_id", id }, { "released", erased } };
}

json PnsSession::cmdRouteTrack( const json& req )
{
    ensureLoaded();

    if( !req.contains( "start" ) || !req["start"].is_array() || req["start"].size() != 2 )
        throw std::runtime_error( "'route_track' requires 'start': [x_mm, y_mm]" );

    if( !req.contains( "points" ) || !req["points"].is_array() || req["points"].empty() )
        throw std::runtime_error( "'route_track' requires non-empty 'points' array" );

    PCB_LAYER_ID  startLayer = req.contains( "layer" ) ? parseLayer( *m_board, req["layer"] ) : F_Cu;
    PNS::PNS_MODE mode = parseRoutingMode( req.value( "mode", std::string( "walkaround" ) ) );
    std::string   tempPNet, tempNNet;
    bool          hasTempPair = extractTempDiffPair( req, tempPNet, tempNNet );
    bool          diffPair = ( req.contains( "diff_pair" ) && req["diff_pair"].is_boolean() )
                                     ? req["diff_pair"].get<bool>()
                                     : hasTempPair;
    bool          forceFinish = req.value( "force_finish", true );
    bool          atomic = req.value( "atomic", true );

    struct ScopedTempPairGuard
    {
        PNS_HEADLESS_IFACE* iface;
        bool                active;
        ~ScopedTempPairGuard()
        {
            if( active && iface )
                iface->ClearTempDiffPair();
        }
    } tempPairGuard{ m_iface.get(), hasTempPair };
    if( hasTempPair && m_iface )
        m_iface->SetTempDiffPair( tempPNet, tempNNet );

    VECTOR2I startPos( nmFromMm( req["start"][0].get<double>() ),
                       nmFromMm( req["start"][1].get<double>() ) );

    struct Waypoint
    {
        VECTOR2I     pos;
        PCB_LAYER_ID layer;
    };

    std::vector<Waypoint> waypoints;
    PCB_LAYER_ID          prevLayer = startLayer;

    for( const json& pt : req["points"] )
    {
        if( pt.is_array() && pt.size() >= 2 )
        {
            PCB_LAYER_ID layer = ( pt.size() >= 3 && !pt[2].is_null() )
                                         ? parseLayer( *m_board, pt[2] )
                                         : prevLayer;
            waypoints.push_back( {
                VECTOR2I( nmFromMm( pt[0].get<double>() ), nmFromMm( pt[1].get<double>() ) ),
                layer
            } );
            prevLayer = layer;
        }
        else if( pt.is_object() && pt.contains( "x" ) && pt.contains( "y" ) )
        {
            PCB_LAYER_ID layer = pt.contains( "layer" )
                                         ? parseLayer( *m_board, pt["layer"] )
                                         : prevLayer;
            waypoints.push_back( {
                VECTOR2I( nmFromMm( pt["x"].get<double>() ), nmFromMm( pt["y"].get<double>() ) ),
                layer
            } );
            prevLayer = layer;
        }
        else
        {
            throw std::runtime_error( "Each point must be [x, y], [x, y, layer], or {x, y, layer?}" );
        }
    }

    std::vector<std::unique_ptr<BOARD_ITEM>> atomicBackup;
    if( atomic )
    {
        atomicBackup.reserve( m_board->Tracks().size() );
        for( PCB_TRACK* item : m_board->Tracks() )
            atomicBackup.emplace_back( static_cast<BOARD_ITEM*>( item->Clone() ) );
    }

    auto restoreAtomic = [&]() {
        if( !atomic )
            return;

        std::vector<BOARD_ITEM*> current;
        current.reserve( m_board->Tracks().size() );
        for( PCB_TRACK* item : m_board->Tracks() )
            current.push_back( item );

        for( BOARD_ITEM* item : current )
        {
            m_board->Remove( item );
            delete item;
        }

        for( const std::unique_ptr<BOARD_ITEM>& saved : atomicBackup )
            m_board->Add( static_cast<BOARD_ITEM*>( saved->Clone() ), ADD_MODE::APPEND );

        m_board->BuildConnectivity();
        resyncWorld();
    };

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();
    m_interactiveRouting = false;

    resyncWorld();
    m_iface->ClearLastCommitIds();

    m_settings->SetMode( mode );
    applyRoutingSettings( req );
    VIATYPE viaType = parseViaType( req.value( "via_type", std::string( "through" ) ) );

    m_router->SetMode( diffPair ? PNS::PNS_MODE_ROUTE_DIFF_PAIR : PNS::PNS_MODE_ROUTE_SINGLE );

    int             pnsStartLayer = m_iface->GetPNSLayerFromBoardLayer( startLayer );
    PNS::NET_HANDLE explicitNet = nullptr;

    if( req.contains( "net" ) && req["net"].is_string() )
    {
        NETINFO_ITEM* net = m_board->FindNet( wxString::FromUTF8( req["net"].get<std::string>() ) );
        if( !net )
            throw std::runtime_error( "Unknown net: " + req["net"].get<std::string>() );
        explicitNet = net;
    }

    PNS::ITEM* startItem = pickSingleItem( *m_router, startPos, explicitNet, pnsStartLayer );
    VECTOR2I   startSnap = startItem ? snapToItem( startItem, startPos ) : startPos;

    PNS::SIZES_SETTINGS    sizes( m_router->Sizes() );
    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    m_iface->SetStartLayerFromPCBNew( startLayer );
    bds.m_TempOverrideTrackWidth = false;
    m_iface->ImportSizes( sizes, startItem, explicitNet, VECTOR2D( startSnap ) );

    if( req.contains( "width_mm" ) && req["width_mm"].is_number() )
    {
        int w = nmFromMm( req["width_mm"].get<double>() );
        if( diffPair )
        {
            sizes.SetDiffPairWidth( w );
            sizes.SetDiffPairWidthSource( wxS( "kicad-pns" ) );
        }
        else
        {
            sizes.SetTrackWidth( w );
            sizes.SetTrackWidthIsExplicit( true );
            sizes.SetWidthSource( wxS( "kicad-pns" ) );
        }
    }

    if( diffPair && req.contains( "diff_pair_gap_mm" ) && req["diff_pair_gap_mm"].is_number() )
    {
        sizes.SetDiffPairGap( nmFromMm( req["diff_pair_gap_mm"].get<double>() ) );
        sizes.SetDiffPairGapSource( wxS( "kicad-pns" ) );
        sizes.SetDiffPairViaGapSameAsTraceGap( true );
    }

    if( req.contains( "via_diameter_mm" ) && req["via_diameter_mm"].is_number() )
        sizes.SetViaDiameter( nmFromMm( req["via_diameter_mm"].get<double>() ) );

    if( req.contains( "via_drill_mm" ) && req["via_drill_mm"].is_number() )
        sizes.SetViaDrill( nmFromMm( req["via_drill_mm"].get<double>() ) );

    sizes.ClearLayerPairs();
    sizes.AddLayerPair( m_iface->GetPNSLayerFromBoardLayer( F_Cu ),
                        m_iface->GetPNSLayerFromBoardLayer( B_Cu ) );
    m_router->UpdateSizes( sizes );

    if( !m_router->StartRouting( startSnap, startItem, pnsStartLayer ) )
    {
        std::string reason = m_router->FailureReason().ToStdString();
        m_router->StopRouting();
        return json{
            { "ok", true },
            { "success", false },
            { "completed", false },
            { "message", reason.empty() ? "StartRouting failed" : reason }
        };
    }

    PNS::NET_HANDLE net = startItem ? startItem->Net() : explicitNet;
    PCB_LAYER_ID    curLayer = startLayer;
    VECTOR2I        reached = startSnap;
    bool            done = false;
    bool            ok = true;
    std::string     message;
    const int       tol = nmFromMm( 0.005 );

    for( size_t i = 0; i < waypoints.size() && !done && ok; ++i )
    {
        const Waypoint& wp = waypoints[i];
        bool            last = ( i + 1 == waypoints.size() );

        if( wp.layer != curLayer )
        {
            PNS::SIZES_SETTINGS vs( m_router->Sizes() );

            if( !req.contains( "via_diameter_mm" ) )
                vs.SetViaDiameter( bds.GetCurrentViaSize() );
            if( !req.contains( "via_drill_mm" ) )
                vs.SetViaDrill( bds.GetCurrentViaDrill() );

            vs.SetViaType( viaType );
            vs.ClearLayerPairs();
            int pnsFromL = m_iface->GetPNSLayerFromBoardLayer( curLayer );
            int pnsToL = m_iface->GetPNSLayerFromBoardLayer( wp.layer );
            vs.AddLayerPair( std::min( pnsFromL, pnsToL ), std::max( pnsFromL, pnsToL ) );
            m_router->UpdateSizes( vs );

            if( !m_router->IsPlacingVia() )
                m_router->ToggleViaPlacement();

            m_router->Move( reached, nullptr );

            bool viaDone = m_router->FixRoute( reached, nullptr, false, false );
            if( viaDone )
            {
                done = true;
                break;
            }
            if( !m_router->Placer() || !m_router->Placer()->CurrentNode( false )
                || ( m_router->Placer()->CurrentEnd() - reached ).EuclideanNorm() > tol )
            {
                ok = false;
                message = "Could not place via at waypoint " + std::to_string( i );
                break;
            }

            m_router->SwitchLayer( m_iface->GetPNSLayerFromBoardLayer( wp.layer ) );
            curLayer = wp.layer;
        }

        PNS::ITEM* endItem = last
                                     ? pickSingleItem( *m_router, wp.pos, net, m_router->GetCurrentLayer() )
                                     : nullptr;
        if( endItem == startItem )
            endItem = nullptr;

        VECTOR2I endSnap = endItem ? snapToItem( endItem, wp.pos ) : wp.pos;

        for( const VECTOR2I& q : buildStepPoints( reached, endSnap ) )
            m_router->Move( q, q == endSnap ? endItem : nullptr );

        done = m_router->FixRoute( endSnap, endItem, last && forceFinish, false );

        if( done )
        {
            reached = endSnap;
            break;
        }

        if( m_router->Placer() )
            reached = m_router->Placer()->CurrentEnd();

        if( ( reached - endSnap ).EuclideanNorm() > tol )
        {
            ok = false;
            std::string reason = m_router->FailureReason().ToStdString();
            message = reason.empty()
                              ? ( "Could not reach waypoint " + std::to_string( i ) )
                              : reason;
            break;
        }
    }

    bool completed = done;

    if( ok )
    {
        if( !done && forceFinish )
            completed = m_router->Finish();

        m_router->CommitRouting();
    }

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();

    if( !ok && atomic )
    {
        restoreAtomic();
    }
    else
    {
        m_board->BuildConnectivity();
        resyncWorld();
    }

    json created = json::array();
    for( const KIID& id : m_iface->LastAddedIds() )
        created.push_back( id.AsStdString() );

    json removed = json::array();
    for( const KIID& id : m_iface->LastRemovedIds() )
        removed.push_back( id.AsStdString() );

    return json{
        { "ok", true },
        { "success", ok },
        { "completed", completed },
        { "message", message },
        { "end_mm", { mmFromNm( reached.x ), mmFromNm( reached.y ) } },
        { "end_layer", layerName( *m_board, curLayer ) },
        { "created_count", static_cast<int>( created.size() ) },
        { "removed_count", static_cast<int>( removed.size() ) },
        { "created_ids", created },
        { "removed_ids", removed },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdDragTrack( const json& req )
{
    ensureLoaded();

    if( !req.contains( "start" ) || !req["start"].is_array() || req["start"].size() != 2 )
        throw std::runtime_error( "'drag_track' requires 'start': [x_mm, y_mm]" );
    if( !req.contains( "target" ) || !req["target"].is_array() || req["target"].size() != 2 )
        throw std::runtime_error( "'drag_track' requires 'target': [x_mm, y_mm]" );

    PCB_LAYER_ID  layer = req.contains( "layer" ) ? parseLayer( *m_board, req["layer"] ) : F_Cu;
    PNS::PNS_MODE mode = parseRoutingMode( req.value( "mode", std::string( "shove" ) ) );
    int           dragMode = parseDragMode( req.value( "drag_mode", std::string( "any" ) ) );

    VECTOR2I startPos( nmFromMm( req["start"][0].get<double>() ),
                       nmFromMm( req["start"][1].get<double>() ) );
    VECTOR2I targetPos( nmFromMm( req["target"][0].get<double>() ),
                        nmFromMm( req["target"][1].get<double>() ) );

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();
    m_interactiveRouting = false;

    resyncWorld();
    m_iface->ClearLastCommitIds();

    m_settings->SetMode( mode );
    applyRoutingSettings( req );

    int        pnsLayer = m_iface->GetPNSLayerFromBoardLayer( layer );
    PNS::ITEM* item = pickSingleItem( *m_router, startPos, nullptr, pnsLayer, true );

    if( !item )
    {
        return json{
            { "ok", true },
            { "success", false },
            { "message", "No draggable item found near start position" }
        };
    }

    if( !m_router->StartDragging( startPos, item, dragMode ) )
    {
        std::string reason = m_router->FailureReason().ToStdString();
        m_router->StopRouting();
        return json{
            { "ok", true },
            { "success", false },
            { "message", reason.empty() ? "StartDragging failed" : reason }
        };
    }

    for( const VECTOR2I& q : buildStepPoints( startPos, targetPos ) )
        m_router->Move( q, nullptr );

    bool fixed = m_router->FixRoute( targetPos, nullptr, true, false );
    if( fixed )
        m_router->CommitRouting();

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();

    m_board->BuildConnectivity();
    resyncWorld();

    return json{
        { "ok", true },
        { "success", fixed },
        { "message", fixed ? "" : m_router->FailureReason().ToStdString() },
        { "created_count", static_cast<int>( m_iface->LastAddedIds().size() ) },
        { "removed_count", static_cast<int>( m_iface->LastRemovedIds().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdTuneLength( const json& req )
{
    ensureLoaded();

    std::string  modeStr = req.value( "mode", std::string( "single" ) );
    PCB_LAYER_ID layer = req.contains( "layer" ) ? parseLayer( *m_board, req["layer"] ) : F_Cu;

    VECTOR2I startPos{ 0, 0 };
    VECTOR2I endPos{ 0, 0 };

    if( req.contains( "handle" ) && req["handle"].is_string() )
    {
        m_handles.syncTracksAndVias( *m_board );
        PCB_TRACK* tr = m_handles.findTrackOrViaByHandle( *m_board, req["handle"].get<std::string>() );
        if( !tr || tr->Type() == PCB_VIA_T )
            throw std::runtime_error( "Track segment not found for handle: '" + req["handle"].get<std::string>() + "'" );
        if( !req.contains( "layer" ) )
            layer = tr->GetLayer();
        startPos = tr->GetStart();
        endPos = tr->GetEnd();
        if( req.contains( "start" ) && req["start"].is_array() && req["start"].size() == 2 )
            startPos = VECTOR2I( nmFromMm( req["start"][0].get<double>() ),
                                 nmFromMm( req["start"][1].get<double>() ) );
        if( req.contains( "end" ) && req["end"].is_array() && req["end"].size() == 2 )
            endPos = VECTOR2I( nmFromMm( req["end"][0].get<double>() ),
                               nmFromMm( req["end"][1].get<double>() ) );
    }
    else if( req.contains( "start" ) && req["start"].is_array() && req["start"].size() == 2
             && req.contains( "end" ) && req["end"].is_array() && req["end"].size() == 2 )
    {
        startPos = VECTOR2I( nmFromMm( req["start"][0].get<double>() ),
                             nmFromMm( req["start"][1].get<double>() ) );
        endPos = VECTOR2I( nmFromMm( req["end"][0].get<double>() ),
                           nmFromMm( req["end"][1].get<double>() ) );
    }
    else if( req.contains( "net" ) && req["net"].is_string() )
    {
        NETINFO_ITEM* netInfo = m_board->FindNet( wxString::FromUTF8( req["net"].get<std::string>() ) );
        if( !netInfo )
            throw std::runtime_error( "Unknown net for tune_length: '" + req["net"].get<std::string>() + "'" );
        int        netCode = netInfo->GetNetCode();
        bool       hasLayerFilter = req.contains( "layer" );
        PCB_TRACK* bestSeg = nullptr;
        double     bestLen = -1.0;
        for( PCB_TRACK* tr : m_board->Tracks() )
        {
            if( tr->GetNetCode() != netCode || tr->Type() != PCB_TRACE_T )
                continue;
            if( hasLayerFilter && tr->GetLayer() != layer )
                continue;
            double len = tr->GetLength();
            if( len > bestLen )
            {
                bestLen = len;
                bestSeg = tr;
            }
        }
        if( !bestSeg )
            throw std::runtime_error( "No routed track segment found on net '" + req["net"].get<std::string>() + "' for tune_length" );
        layer = bestSeg->GetLayer();
        startPos = bestSeg->GetStart();
        endPos = bestSeg->GetEnd();
    }
    else
    {
        throw std::runtime_error( "'tune_length' requires 'handle', 'net', or both 'start' and 'end'" );
    }

    PNS::ROUTER_MODE routerMode = PNS::PNS_MODE_TUNE_SINGLE;
    if( modeStr == "single" )
        routerMode = PNS::PNS_MODE_TUNE_SINGLE;
    else if( modeStr == "diff_pair" )
        routerMode = PNS::PNS_MODE_TUNE_DIFF_PAIR;
    else if( modeStr == "diff_pair_skew" )
        routerMode = PNS::PNS_MODE_TUNE_DIFF_PAIR_SKEW;
    else
        throw std::runtime_error( "Unknown tune_length mode: " + modeStr
                                  + " (expected single | diff_pair | diff_pair_skew)" );

    std::string tempPNet, tempNNet;
    bool        hasTempPair = extractTempDiffPair( req, tempPNet, tempNNet );
    struct ScopedTempPairGuard
    {
        PNS_HEADLESS_IFACE* iface;
        bool                active;
        ~ScopedTempPairGuard()
        {
            if( active && iface )
                iface->ClearTempDiffPair();
        }
    } tempPairGuard{ m_iface.get(), hasTempPair };
    if( hasTempPair && m_iface )
        m_iface->SetTempDiffPair( tempPNet, tempNNet );

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();
    m_interactiveRouting = false;

    resyncWorld();
    m_iface->ClearLastCommitIds();

    int        pnsLayer = m_iface->GetPNSLayerFromBoardLayer( layer );
    PNS::ITEM* startItem = pickSingleItem( *m_router, startPos, nullptr, pnsLayer, true, true );

    if( !startItem )
    {
        return json{
            { "ok", true },
            { "success", false },
            { "message", "No track segment found near start position for length tuning" }
        };
    }

    VECTOR2I startSnap = snapToItem( startItem, startPos );

    PNS::SIZES_SETTINGS sizes( m_router->Sizes() );
    m_iface->SetStartLayerFromPCBNew( layer );
    m_iface->ImportSizes( sizes, startItem, startItem->Net(), VECTOR2D( startSnap ) );
    if( req.contains( "diff_pair_gap_mm" ) && req["diff_pair_gap_mm"].is_number() )
        sizes.SetDiffPairGap( nmFromMm( req["diff_pair_gap_mm"].get<double>() ) );
    m_router->UpdateSizes( sizes );

    m_router->SetMode( routerMode );

    if( !m_router->StartRouting( startSnap, startItem, pnsLayer ) )
    {
        std::string reason = m_router->FailureReason().ToStdString();
        m_router->StopRouting();
        return json{
            { "ok", true },
            { "success", false },
            { "message", reason.empty() ? "StartRouting for meander tuning failed" : reason }
        };
    }

    PNS::MEANDER_PLACER_BASE* placer = dynamic_cast<PNS::MEANDER_PLACER_BASE*>( m_router->Placer() );
    if( !placer )
    {
        m_router->StopRouting();
        throw std::runtime_error( "Internal error: router did not create a MEANDER_PLACER_BASE" );
    }

    PNS::MEANDER_SETTINGS ms = placer->MeanderSettings();
    ms.m_overrideCustomRules = true;
    bool useTimeDomain = ( req.contains( "target_delay_ps" ) && req["target_delay_ps"].is_number() )
                         || ( req.contains( "target_skew_ps" ) && req["target_skew_ps"].is_number() );
    ms.m_isTimeDomain = useTimeDomain;
    ms.m_keepEndpoints = req.value( "keep_endpoints", true );

    if( BOARD_ITEM* parent = startItem->Parent() )
    {
        if( auto* connItem = dynamic_cast<BOARD_CONNECTED_ITEM*>( parent ) )
            ms.m_netClass = connItem->GetEffectiveNetClass();
    }
    if( !ms.m_netClass && m_board->GetDesignSettings().m_NetSettings )
        ms.m_netClass = m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass().get();

    if( routerMode == PNS::PNS_MODE_TUNE_DIFF_PAIR_SKEW )
    {
        if( useTimeDomain )
        {
            double targetSkewPs = req.value( "target_skew_ps", 0.0 );
            ms.SetTargetSkewDelay( static_cast<int>( std::llround( targetSkewPs * pcbIUScale.IU_PER_PS ) ) );
        }
        else
        {
            double targetSkew = req.value( "target_skew_mm", 0.0 );
            ms.SetTargetSkew( nmFromMm( targetSkew ) );
        }
    }
    else
    {
        if( useTimeDomain )
        {
            long long int targetDelayIu = static_cast<long long int>(
                    std::llround( req["target_delay_ps"].get<double>() * pcbIUScale.IU_PER_PS ) );
            ms.SetTargetLengthDelay( targetDelayIu );
        }
        else
        {
            if( !req.contains( "target_length_mm" ) || !req["target_length_mm"].is_number() )
            {
                m_router->StopRouting();
                throw std::runtime_error( "'tune_length' requires numeric 'target_length_mm' or 'target_delay_ps'" );
            }
            ms.SetTargetLength( static_cast<long long int>( std::llround( req["target_length_mm"].get<double>() * 1e6 ) ) );
        }
    }

    if( req.contains( "min_amplitude_mm" ) )
        ms.m_minAmplitude = nmFromMm( req["min_amplitude_mm"].get<double>() );
    if( req.contains( "max_amplitude_mm" ) )
        ms.m_maxAmplitude = nmFromMm( req["max_amplitude_mm"].get<double>() );
    if( req.contains( "spacing_mm" ) )
        ms.m_spacing = nmFromMm( req["spacing_mm"].get<double>() );
    if( req.contains( "step_mm" ) )
        ms.m_step = nmFromMm( req["step_mm"].get<double>() );
    if( req.contains( "corner_radius_pct" ) )
        ms.m_cornerRadiusPercentage = req["corner_radius_pct"].get<int>();
    if( req.contains( "single_sided" ) )
        ms.m_singleSided = req["single_sided"].get<bool>();
    if( req.contains( "meander_style" ) && req["meander_style"].is_string() )
    {
        std::string style = req["meander_style"].get<std::string>();
        if( style == "round" )
            ms.m_cornerStyle = PNS::MEANDER_STYLE_ROUND;
        else if( style == "chamfer" )
            ms.m_cornerStyle = PNS::MEANDER_STYLE_CHAMFER;
        else
            throw std::runtime_error( "Unknown meander_style: " + style + " (expected round | chamfer)" );
    }
    if( req.contains( "initial_side" ) && req["initial_side"].is_string() )
    {
        std::string side = req["initial_side"].get<std::string>();
        if( side == "left" )
            ms.m_initialSide = PNS::MEANDER_SIDE_LEFT;
        else if( side == "right" )
            ms.m_initialSide = PNS::MEANDER_SIDE_RIGHT;
        else
            ms.m_initialSide = PNS::MEANDER_SIDE_DEFAULT;
    }
    if( req.contains( "tolerance_mm" ) )
        ms.m_lengthTolerance = nmFromMm( req["tolerance_mm"].get<double>() );
    else if( req.contains( "tolerance_ps" ) && useTimeDomain )
        ms.m_lengthTolerance = static_cast<int>( std::llround( req["tolerance_ps"].get<double>() * pcbIUScale.IU_PER_PS ) );

    placer->UpdateSettings( ms );

    for( const VECTOR2I& q : buildStepPoints( startSnap, endPos ) )
        m_router->Move( q, nullptr );

    PNS::MEANDER_PLACER_BASE::TUNING_STATUS status = placer->TuningStatus();
    long long int                           tunedLengthNm = placer->TuningLengthResult();
    int64_t                                 tunedDelayIu = placer->TuningDelayResult();

    bool fixed = m_router->FixRoute( endPos, nullptr, true, false );
    m_router->CommitRouting();

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();

    m_board->BuildConnectivity();
    resyncWorld();

    return json{
        { "ok", true },
        { "success", fixed || !m_iface->LastAddedIds().empty() },
        { "mode", modeStr },
        { "time_domain", useTimeDomain },
        { "tuning_status", tuningStatusToString( status ) },
        { "tuned_length_mm", mmFromNm( tunedLengthNm ) },
        { "tuned_delay_ps", static_cast<double>( tunedDelayIu ) / pcbIUScale.IU_PER_PS },
        { "created_count", static_cast<int>( m_iface->LastAddedIds().size() ) },
        { "removed_count", static_cast<int>( m_iface->LastRemovedIds().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

// ---------------------------------------------------------------------------
// Interactive step-by-step PNS routing commands
// ---------------------------------------------------------------------------

json PnsSession::cmdStartRoute( const json& req )
{
    ensureLoaded();

    PCB_LAYER_ID  startLayer = req.contains( "layer" ) ? parseLayer( *m_board, req["layer"] ) : F_Cu;
    PNS::PNS_MODE mode = parseRoutingMode( req.value( "mode", std::string( "shove" ) ) );
    std::string   tempPNet, tempNNet;
    bool          hasTempPair = extractTempDiffPair( req, tempPNet, tempNNet );
    bool          diffPair = ( req.contains( "diff_pair" ) && req["diff_pair"].is_boolean() )
                                     ? req["diff_pair"].get<bool>()
                                     : hasTempPair;
    m_activeViaType = parseViaType( req.value( "via_type", std::string( "through" ) ) );
    if( m_iface )
    {
        if( hasTempPair )
            m_iface->SetTempDiffPair( tempPNet, tempNNet );
        else
            m_iface->ClearTempDiffPair();
    }

    VECTOR2I        startPos{ 0, 0 };
    PNS::NET_HANDLE explicitNet = nullptr;
    int             explicitNetCode = 0;
    if( req.contains( "net" ) && req["net"].is_string() )
    {
        NETINFO_ITEM* net = m_board->FindNet( wxString::FromUTF8( req["net"].get<std::string>() ) );
        if( !net )
            throw std::runtime_error( "Unknown net: " + req["net"].get<std::string>() );
        explicitNet = net;
        explicitNetCode = net->GetNetCode();
    }

    if( req.contains( "start" ) && req["start"].is_array() && req["start"].size() == 2 )
    {
        startPos = VECTOR2I( nmFromMm( req["start"][0].get<double>() ),
                             nmFromMm( req["start"][1].get<double>() ) );
    }
    else if( req.contains( "anchor" ) && req["anchor"].is_string() )
    {
        m_handles.syncTracksAndVias( *m_board );
        ResolvedAnchor resolved = m_handles.resolveAnchor( *m_board, req["anchor"], explicitNetCode );
        startPos = resolved.pos;
        if( !req.contains( "layer" ) && !resolved.layers.empty() )
            startLayer = resolved.layers.front();
        if( !explicitNet && resolved.netCode > 0 )
            explicitNet = m_board->FindNet( resolved.netCode );
    }
    else
    {
        throw std::runtime_error( "'start_route' requires 'start': [x_mm, y_mm] or 'anchor'" );
    }

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();

    resyncWorld();
    m_iface->ClearLastCommitIds();

    m_settings->SetMode( mode );
    applyRoutingSettings( req );

    m_router->SetMode( diffPair ? PNS::PNS_MODE_ROUTE_DIFF_PAIR : PNS::PNS_MODE_ROUTE_SINGLE );

    int pnsLayer = m_iface->GetPNSLayerFromBoardLayer( startLayer );

    PNS::ITEM* startItem = pickSingleItem( *m_router, startPos, explicitNet, pnsLayer );
    VECTOR2I   startSnap = startItem ? snapToItem( startItem, startPos ) : startPos;

    PNS::SIZES_SETTINGS    sizes( m_router->Sizes() );
    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    m_iface->SetStartLayerFromPCBNew( startLayer );
    bds.m_TempOverrideTrackWidth = false;
    m_iface->ImportSizes( sizes, startItem, explicitNet, VECTOR2D( startSnap ) );

    if( req.contains( "width_mm" ) && req["width_mm"].is_number() )
    {
        int w = nmFromMm( req["width_mm"].get<double>() );
        if( diffPair )
            sizes.SetDiffPairWidth( w );
        else
        {
            sizes.SetTrackWidth( w );
            sizes.SetTrackWidthIsExplicit( true );
        }
    }
    if( diffPair && req.contains( "diff_pair_gap_mm" ) && req["diff_pair_gap_mm"].is_number() )
    {
        sizes.SetDiffPairGap( nmFromMm( req["diff_pair_gap_mm"].get<double>() ) );
        sizes.SetDiffPairViaGapSameAsTraceGap( true );
    }
    if( req.contains( "via_diameter_mm" ) && req["via_diameter_mm"].is_number() )
        sizes.SetViaDiameter( nmFromMm( req["via_diameter_mm"].get<double>() ) );
    if( req.contains( "via_drill_mm" ) && req["via_drill_mm"].is_number() )
        sizes.SetViaDrill( nmFromMm( req["via_drill_mm"].get<double>() ) );

    sizes.ClearLayerPairs();
    sizes.AddLayerPair( m_iface->GetPNSLayerFromBoardLayer( F_Cu ),
                        m_iface->GetPNSLayerFromBoardLayer( B_Cu ) );
    m_router->UpdateSizes( sizes );

    if( !m_router->StartRouting( startSnap, startItem, pnsLayer ) )
    {
        std::string reason = m_router->FailureReason().ToStdString();
        m_router->StopRouting();
        m_interactiveRouting = false;
        if( m_iface )
            m_iface->ClearTempDiffPair();
        return json{
            { "ok", true },
            { "started", false },
            { "message", reason.empty() ? "StartRouting failed" : reason }
        };
    }

    m_interactiveRouting = true;
    json out = serializeWipState();
    out["ok"] = true;
    out["started"] = true;
    out["start_mm"] = { mmFromNm( startSnap.x ), mmFromNm( startSnap.y ) };
    return out;
}

json PnsSession::cmdRouteMove( const json& req )
{
    ensureLoaded();
    if( !m_interactiveRouting || !m_router->RoutingInProgress() )
        throw std::runtime_error( "No active routing session. Call 'start_route' first." );
    if( !req.contains( "point" ) || !req["point"].is_array() || req["point"].size() != 2 )
        throw std::runtime_error( "'route_move' requires 'point': [x_mm, y_mm]" );

    VECTOR2I target( nmFromMm( req["point"][0].get<double>() ),
                     nmFromMm( req["point"][1].get<double>() ) );

    PNS::NET_HANDLE curNet = nullptr;
    const auto      nets = m_router->GetCurrentNets();
    if( !nets.empty() )
        curNet = nets.front();

    PNS::ITEM* endItem = req.value( "snap", true )
                                 ? pickSingleItem( *m_router, target, curNet, m_router->GetCurrentLayer() )
                                 : nullptr;
    VECTOR2I   snapPt = endItem ? snapToItem( endItem, target ) : target;

    bool moved = m_router->Move( snapPt, endItem );
    json out = serializeWipState();
    out["ok"] = true;
    out["moved"] = moved;
    return out;
}

json PnsSession::cmdRouteFix( const json& req )
{
    ensureLoaded();
    if( !m_interactiveRouting || !m_router->RoutingInProgress() )
        throw std::runtime_error( "No active routing session. Call 'start_route' first." );
    if( !req.contains( "point" ) || !req["point"].is_array() || req["point"].size() != 2 )
        throw std::runtime_error( "'route_fix' requires 'point': [x_mm, y_mm]" );

    VECTOR2I target( nmFromMm( req["point"][0].get<double>() ),
                     nmFromMm( req["point"][1].get<double>() ) );
    bool     forceFinish = req.value( "force_finish", false );

    PNS::NET_HANDLE curNet = nullptr;
    const auto      nets = m_router->GetCurrentNets();
    if( !nets.empty() )
        curNet = nets.front();

    PNS::ITEM* endItem = req.value( "snap", true )
                                 ? pickSingleItem( *m_router, target, curNet, m_router->GetCurrentLayer() )
                                 : nullptr;
    VECTOR2I   snapPt = endItem ? snapToItem( endItem, target ) : target;

    m_router->Move( snapPt, endItem );
    bool done = m_router->FixRoute( snapPt, endItem, forceFinish, false );

    if( done )
    {
        m_router->CommitRouting();
        m_router->StopRouting();
        m_interactiveRouting = false;
        m_board->BuildConnectivity();
        resyncWorld();
    }

    json out = serializeWipState();
    out["ok"] = true;
    out["completed"] = done;
    out["unrouted_count"] = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
    return out;
}

json PnsSession::cmdRouteVia( const json& req )
{
    ensureLoaded();
    if( !m_interactiveRouting || !m_router->RoutingInProgress() )
        throw std::runtime_error( "No active routing session. Call 'start_route' first." );

    PCB_LAYER_ID curLayer = m_iface->GetBoardLayerFromPNSLayer( m_router->GetCurrentLayer() );
    PCB_LAYER_ID targetLayer = req.contains( "target_layer" )
                                       ? parseLayer( *m_board, req["target_layer"] )
                                       : ( curLayer == F_Cu ? B_Cu : F_Cu );

    PNS::SIZES_SETTINGS    vs( m_router->Sizes() );
    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    if( req.contains( "via_diameter_mm" ) )
        vs.SetViaDiameter( nmFromMm( req["via_diameter_mm"].get<double>() ) );
    else if( vs.ViaDiameter() <= 0 )
        vs.SetViaDiameter( bds.GetCurrentViaSize() );

    if( req.contains( "via_drill_mm" ) )
        vs.SetViaDrill( nmFromMm( req["via_drill_mm"].get<double>() ) );
    else if( vs.ViaDrill() <= 0 )
        vs.SetViaDrill( bds.GetCurrentViaDrill() );

    VIATYPE viaType = req.contains( "via_type" ) && req["via_type"].is_string()
                              ? parseViaType( req["via_type"].get<std::string>() )
                              : m_activeViaType;
    vs.SetViaType( viaType );
    vs.ClearLayerPairs();
    vs.AddLayerPair( m_iface->GetPNSLayerFromBoardLayer( curLayer ),
                     m_iface->GetPNSLayerFromBoardLayer( targetLayer ) );
    m_router->UpdateSizes( vs );

    if( !m_router->IsPlacingVia() )
        m_router->ToggleViaPlacement();

    VECTOR2I pt = m_router->Placer() ? m_router->Placer()->CurrentEnd() : VECTOR2I( 0, 0 );
    if( req.contains( "point" ) && req["point"].is_array() && req["point"].size() == 2 )
        pt = VECTOR2I( nmFromMm( req["point"][0].get<double>() ), nmFromMm( req["point"][1].get<double>() ) );

    m_router->Move( pt, nullptr );
    if( req.value( "place_immediately", true ) )
    {
        m_router->FixRoute( pt, nullptr, false, false );
        m_router->SwitchLayer( m_iface->GetPNSLayerFromBoardLayer( targetLayer ) );
    }

    json out = serializeWipState();
    out["ok"] = true;
    return out;
}

json PnsSession::cmdRouteFlipPosture( const json& )
{
    ensureLoaded();
    if( !m_interactiveRouting || !m_router->RoutingInProgress() )
        throw std::runtime_error( "No active routing session. Call 'start_route' first." );

    m_router->FlipPosture();
    json out = serializeWipState();
    out["ok"] = true;
    return out;
}

json PnsSession::cmdRouteUndoSegment( const json& )
{
    ensureLoaded();
    if( !m_interactiveRouting || !m_router->RoutingInProgress() )
        throw std::runtime_error( "No active routing session. Call 'start_route' first." );

    VECTOR2I beforeStart = m_router->Placer() ? m_router->Placer()->CurrentStart() : VECTOR2I( 0, 0 );
    std::optional<VECTOR2I> pt = m_router->UndoLastSegment();
    VECTOR2I afterStart = m_router->Placer() ? m_router->Placer()->CurrentStart() : VECTOR2I( 0, 0 );
    json                    out = serializeWipState();
    out["ok"] = true;
    out["undone"] = pt.has_value() || ( afterStart != beforeStart );
    out["start_mm"] = { mmFromNm( afterStart.x ), mmFromNm( afterStart.y ) };
    return out;
}

json PnsSession::cmdRouteFinish( const json& req )
{
    ensureLoaded();
    if( !m_interactiveRouting || !m_router->RoutingInProgress() )
        throw std::runtime_error( "No active routing session. Call 'start_route' first." );

    bool autoFinish = req.value( "auto_finish", true );
    bool finished = autoFinish ? m_router->Finish() : false;
    m_router->CommitRouting();
    m_router->StopRouting();
    m_interactiveRouting = false;
    if( m_iface )
        m_iface->ClearTempDiffPair();

    m_board->BuildConnectivity();
    resyncWorld();

    return json{
        { "ok", true },
        { "finished", finished },
        { "created_count", static_cast<int>( m_iface->LastAddedIds().size() ) },
        { "removed_count", static_cast<int>( m_iface->LastRemovedIds().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdRouteCancel( const json& )
{
    ensureLoaded();
    if( m_router->RoutingInProgress() )
        m_router->StopRouting();
    m_interactiveRouting = false;
    if( m_iface )
        m_iface->ClearTempDiffPair();
    resyncWorld();
    return json{ { "ok", true }, { "cancelled", true } };
}

// ---------------------------------------------------------------------------
// Cleanup, Optimization, Zone Filling, Locking, Direct Editing
// ---------------------------------------------------------------------------

json PnsSession::cmdCleanupTracks( const json& req )
{
    ensureLoaded();

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();
    m_interactiveRouting = false;

    bool cleanVias = req.value( "clean_vias", true );
    bool removeMisconnected = req.value( "remove_misconnected", true );
    bool mergeSegments = req.value( "merge_segments", true );
    bool deleteUnconnected = req.value( "delete_unconnected", true );
    bool deleteTracksInPads = req.value( "delete_tracks_in_pads", true );
    bool deleteDanglingVias = req.value( "delete_dangling_vias", true );

    size_t        beforeCount = m_board->Tracks().size();
    int           unroutedInitial = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
    TrackSnapshot initialSnap = takeTrackSnapshot();

    class HEADLESS_COMMIT : public COMMIT
    {
    public:
        void Push( const wxString& = wxEmptyString, int = 0 ) override
        {
            for( const COMMIT_LINE& e : m_entries )
            {
                if( ( e.m_type & CHT_TYPE ) == CHT_REMOVE )
                    delete e.m_item;
                delete e.m_copy;
            }
            clear();
        }
        void Revert() override
        {
            for( const COMMIT_LINE& e : m_entries )
                delete e.m_copy;
            clear();
        }
    protected:
        EDA_ITEM* undoLevelItem( EDA_ITEM* aItem ) const override { return aItem; }
        EDA_ITEM* makeImage( EDA_ITEM* ) const override { return nullptr; }
    };

    HEADLESS_COMMIT commit;
    TRACKS_CLEANER  cleaner( m_board.get(), commit );

    if( req.contains( "nets" ) && req["nets"].is_array() )
    {
        std::unordered_set<int> filter = resolveNetFilter( *m_board, req["nets"] );
        cleaner.SetFilter( [filter]( BOARD_CONNECTED_ITEM* item ) {
            return item && filter.count( item->GetNetCode() ) > 0;
        } );
    }

    std::vector<std::shared_ptr<CLEANUP_ITEM>> items;
    cleaner.CleanupBoard( false, &items, cleanVias, removeMisconnected, mergeSegments,
                          deleteUnconnected, deleteTracksInPads, deleteDanglingVias, nullptr );
    commit.Push( wxT( "Cleanup tracks" ) );

    m_board->BuildConnectivity();
    resyncWorld();

    int cleanupActions = static_cast<int>( items.size() );
    int unroutedAfter = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
    if( unroutedAfter > unroutedInitial )
    {
        restoreTrackSnapshot( initialSnap );
        cleanupActions = 0;
        unroutedAfter = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
    }

    return json{
        { "ok", true },
        { "before_track_count", static_cast<int>( beforeCount ) },
        { "after_track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "cleanup_actions", cleanupActions },
        { "unrouted_count", unroutedAfter }
    };
}

json PnsSession::cmdOptimizeTracks( const json& req )
{
    ensureLoaded();

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();
    m_interactiveRouting = false;

    int                     passes = std::max( 1, req.value( "passes", 2 ) );
    bool                    filterActive = req.contains( "nets" ) && req["nets"].is_array();
    std::unordered_set<int> filter = filterActive ? resolveNetFilter( *m_board, req["nets"] )
                                                  : std::unordered_set<int>{};

    int effort = PNS::OPTIMIZER::MERGE_SEGMENTS | PNS::OPTIMIZER::MERGE_OBTUSE;
    bool smartPads = req.value( "smart_pads", true );
    if( smartPads )
        effort |= PNS::OPTIMIZER::SMART_PADS;

    int           unroutedInitial = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
    TrackSnapshot initialSnap = takeTrackSnapshot();
    int           totalReplaced = 0;

    for( int pass = 0; pass < passes; ++pass )
    {
        resyncWorld();
        PNS::NODE* world = m_router->GetWorld();
        if( !world )
            break;

        int                              replacedThisPass = 0;
        std::unordered_set<BOARD_ITEM*>  visitedOrDeleted;

        std::vector<PCB_TRACK*> tracksSnapshot;
        tracksSnapshot.reserve( m_board->Tracks().size() );
        for( PCB_TRACK* tr : m_board->Tracks() )
        {
            if( tr->Type() == PCB_TRACE_T && !tr->IsLocked() )
            {
                if( !filterActive || filter.count( tr->GetNetCode() ) )
                    tracksSnapshot.push_back( tr );
            }
        }

        for( PCB_TRACK* tr : tracksSnapshot )
        {
            if( visitedOrDeleted.count( tr ) )
                continue;

            PNS::ITEM* pnsItem = world->FindItemByParent( tr );
            if( !pnsItem || !pnsItem->OfKind( PNS::ITEM::SEGMENT_T ) )
            {
                visitedOrDeleted.insert( tr );
                continue;
            }

            PNS::SEGMENT* seg = static_cast<PNS::SEGMENT*>( pnsItem );
            PNS::LINE     origLine = world->AssembleLine( seg );

            std::vector<BOARD_ITEM*> toDelete;
            for( int liIdx = 0; liIdx < origLine.LinkCount(); ++liIdx )
            {
                PNS::LINKED_ITEM* li = origLine.GetLink( liIdx );
                if( li && li->Parent() )
                {
                    visitedOrDeleted.insert( li->Parent() );
                    toDelete.push_back( li->Parent() );
                }
            }
            visitedOrDeleted.insert( tr );

            if( origLine.SegmentCount() < 2 )
                continue;

            // Remove the line from a branched world before optimizing so it does not collide with itself.
            // Note: PNS::NODE owns its branched children, so release via world->KillChildren().
            PNS::NODE* branch = world->Branch();
            branch->Remove( origLine );

            PNS::LINE optLine( origLine );
            bool      optimized = PNS::OPTIMIZER::Optimize( &optLine, effort, branch );
            world->KillChildren();

            if( !optimized )
                continue;

            const SHAPE_LINE_CHAIN& newChain = optLine.CLine();
            const SHAPE_LINE_CHAIN& oldChain = origLine.CLine();
            if( newChain.PointCount() < 2 || oldChain.PointCount() < 2 )
                continue;
            // Preserve exact start/end connection coordinates when not using SMART_PADS,
            // and never collapse an entire line to a single point.
            if( !smartPads
                && ( newChain.CPoint( 0 ) != oldChain.CPoint( 0 )
                     || newChain.CLastPoint() != oldChain.CLastPoint() ) )
                continue;
            bool                    sameChain = ( newChain.PointCount() == oldChain.PointCount() );
            for( int pi = 0; sameChain && pi < newChain.PointCount(); ++pi )
            {
                if( newChain.CPoint( pi ) != oldChain.CPoint( pi ) )
                    sameChain = false;
            }
            if( sameChain )
                continue;

            // Replace old board segments with optimized chain
            NETINFO_ITEM* net = tr->GetNet();
            int           width = tr->GetWidth();
            PCB_LAYER_ID  layer = tr->GetLayer();

            for( BOARD_ITEM* item : toDelete )
            {
                m_board->Remove( item );
                delete item;
            }

            const SHAPE_LINE_CHAIN& chain = optLine.CLine();
            for( int i = 0; i < chain.SegmentCount(); ++i )
            {
                const SEG& s = chain.CSegment( i );
                if( s.A == s.B )
                    continue;
                PCB_TRACK* nt = new PCB_TRACK( m_board.get() );
                nt->SetStart( s.A );
                nt->SetEnd( s.B );
                nt->SetWidth( width );
                nt->SetLayer( layer );
                nt->SetNet( net );
                m_board->Add( nt, ADD_MODE::APPEND );
            }

            ++replacedThisPass;
            ++totalReplaced;
            // Rebuild world after modifying board items so subsequent lookups stay valid
            resyncWorld();
            world = m_router->GetWorld();
        }

        if( replacedThisPass == 0 )
            break;
    }

    m_board->SynchronizeNetsAndNetClasses( false );
    m_board->BuildConnectivity();
    resyncWorld();

    // Connectivity regression guard: never allow track optimization to break existing connections.
    int unroutedAfter = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
    if( unroutedAfter > unroutedInitial )
    {
        restoreTrackSnapshot( initialSnap );
        totalReplaced = 0;
        if( smartPads )
        {
            // Retry safely without SMART_PADS (preserving exact endpoints)
            json retryReq = req;
            retryReq["smart_pads"] = false;
            return cmdOptimizeTracks( retryReq );
        }
    }

    return json{
        { "ok", true },
        { "lines_optimized", totalReplaced },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdFillZones( const json& req )
{
    ensureLoaded();

    bool                    filterActive = req.contains( "nets" ) && req["nets"].is_array();
    std::unordered_set<int> filter = filterActive ? resolveNetFilter( *m_board, req["nets"] )
                                                  : std::unordered_set<int>{};

    std::vector<ZONE*> zones;
    for( ZONE* z : m_board->Zones() )
    {
        if( z->GetIsRuleArea() )
            continue;
        if( filterActive && !filter.count( z->GetNetCode() ) )
            continue;
        zones.push_back( z );
    }

    m_board->SynchronizeNetsAndNetClasses( false );
    reinitDrcEngine( m_rulesPath );
    ZONE_FILLER filler( m_board.get(), nullptr );
    bool        ok = zones.empty() ? true : filler.Fill( zones );
    m_zonesStale = false;

    m_board->BuildConnectivity();
    resyncWorld();

    return json{
        { "ok", true },
        { "success", ok },
        { "filled_zones", static_cast<int>( zones.size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdUnfillZones( const json& req )
{
    ensureLoaded();

    bool                    filterActive = req.contains( "nets" ) && req["nets"].is_array();
    std::unordered_set<int> filter = filterActive ? resolveNetFilter( *m_board, req["nets"] )
                                                  : std::unordered_set<int>{};

    int count = 0;
    for( ZONE* z : m_board->Zones() )
    {
        if( z->GetIsRuleArea() )
            continue;
        if( filterActive && !filter.count( z->GetNetCode() ) )
            continue;
        z->UnFill();
        ++count;
    }

    m_board->BuildConnectivity();
    resyncWorld();

    return json{
        { "ok", true },
        { "unfilled_zones", count },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdLockItems( const json& req )
{
    ensureLoaded();

    bool locked = req.value( "locked", true );
    bool all = req.value( "all", false );

    std::unordered_set<int>         netFilter;
    std::unordered_set<std::string> uuidFilter;

    if( req.contains( "nets" ) && req["nets"].is_array() )
        netFilter = resolveNetFilter( *m_board, req["nets"] );

    if( req.contains( "uuids" ) && req["uuids"].is_array() )
    {
        for( const json& u : req["uuids"] )
        {
            if( u.is_string() )
                uuidFilter.insert( u.get<std::string>() );
        }
    }

    int count = 0;
    for( PCB_TRACK* item : m_board->Tracks() )
    {
        bool match = all || netFilter.count( item->GetNetCode() ) > 0
                     || uuidFilter.count( item->m_Uuid.AsStdString() ) > 0;
        if( match )
        {
            item->SetLocked( locked );
            ++count;
        }
    }

    resyncWorld();

    return json{
        { "ok", true },
        { "locked", locked },
        { "affected_count", count }
    };
}

json PnsSession::cmdDeleteNetTracks( const json& req )
{
    ensureLoaded();

    std::unordered_set<int> targetNetCodes;
    bool                    deleteAll = req.value( "all", false );
    bool                    includeLocked = req.value( "include_locked", true );

    if( !deleteAll )
    {
        if( !req.contains( "nets" ) || !req["nets"].is_array() )
            throw std::runtime_error( "'delete_net_tracks' requires array 'nets' or 'all': true" );

        targetNetCodes = resolveNetFilter( *m_board, req["nets"] );
    }

    std::vector<BOARD_ITEM*> toRemove;
    for( PCB_TRACK* item : m_board->Tracks() )
    {
        if( !includeLocked && item->IsLocked() )
            continue;
        if( deleteAll || targetNetCodes.count( item->GetNetCode() ) )
            toRemove.push_back( item );
    }

    for( BOARD_ITEM* item : toRemove )
    {
        m_board->Remove( item );
        delete item;
    }

    m_board->BuildConnectivity();
    resyncWorld();

    return json{
        { "ok", true },
        { "removed_count", static_cast<int>( toRemove.size() ) },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdDeleteItems( const json& req )
{
    ensureLoaded();

    std::vector<BOARD_ITEM*> toRemove;

    if( req.contains( "uuids" ) && req["uuids"].is_array() )
    {
        std::unordered_set<std::string> ids;
        for( const json& u : req["uuids"] )
            if( u.is_string() )
                ids.insert( u.get<std::string>() );

        for( PCB_TRACK* item : m_board->Tracks() )
        {
            if( ids.count( item->m_Uuid.AsStdString() ) )
                toRemove.push_back( item );
        }
    }
    else if( req.contains( "point" ) && req["point"].is_array() && req["point"].size() == 2 )
    {
        VECTOR2I     pos( nmFromMm( req["point"][0].get<double>() ),
                          nmFromMm( req["point"][1].get<double>() ) );
        int          radius = nmFromMm( req.value( "radius_mm", 0.25 ) );
        bool         hasLayer = req.contains( "layer" );
        PCB_LAYER_ID layer = hasLayer ? parseLayer( *m_board, req["layer"] ) : UNDEFINED_LAYER;

        for( PCB_TRACK* item : m_board->Tracks() )
        {
            if( hasLayer && !item->IsOnLayer( layer ) )
                continue;
            if( item->HitTest( pos, radius ) )
                toRemove.push_back( item );
        }
    }
    else
    {
        throw std::runtime_error( "'delete_items' requires 'uuids' array or 'point': [x_mm, y_mm]" );
    }

    for( BOARD_ITEM* item : toRemove )
    {
        m_board->Remove( item );
        delete item;
    }

    m_board->BuildConnectivity();
    resyncWorld();

    return json{
        { "ok", true },
        { "removed_count", static_cast<int>( toRemove.size() ) },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdAddTrack( const json& req )
{
    ensureLoaded();

    if( !req.contains( "start" ) || !req["start"].is_array() || req["start"].size() != 2 )
        throw std::runtime_error( "'add_track' requires 'start': [x_mm, y_mm]" );
    if( !req.contains( "end" ) || !req["end"].is_array() || req["end"].size() != 2 )
        throw std::runtime_error( "'add_track' requires 'end': [x_mm, y_mm]" );

    PCB_LAYER_ID layer = req.contains( "layer" ) ? parseLayer( *m_board, req["layer"] ) : F_Cu;
    double       widthMm = req.value( "width_mm", mmFromNm( m_board->GetDesignSettings().GetCurrentTrackWidth() ) );

    NETINFO_ITEM* net = nullptr;
    if( req.contains( "net" ) && req["net"].is_string() )
    {
        net = m_board->FindNet( wxString::FromUTF8( req["net"].get<std::string>() ) );
        if( !net )
            throw std::runtime_error( "Unknown net: " + req["net"].get<std::string>() );
    }

    PCB_TRACK* tr = new PCB_TRACK( m_board.get() );
    tr->SetStart( VECTOR2I( nmFromMm( req["start"][0].get<double>() ),
                            nmFromMm( req["start"][1].get<double>() ) ) );
    tr->SetEnd( VECTOR2I( nmFromMm( req["end"][0].get<double>() ),
                          nmFromMm( req["end"][1].get<double>() ) ) );
    tr->SetWidth( nmFromMm( widthMm ) );
    tr->SetLayer( layer );
    if( net )
        tr->SetNet( net );
    if( req.value( "locked", false ) )
        tr->SetLocked( true );

    std::string id = tr->m_Uuid.AsStdString();
    m_board->Add( tr, ADD_MODE::APPEND );
    m_board->BuildConnectivity();
    resyncWorld();

    return json{
        { "ok", true },
        { "uuid", id },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdAddVia( const json& req )
{
    ensureLoaded();

    if( !req.contains( "pos" ) || !req["pos"].is_array() || req["pos"].size() != 2 )
        throw std::runtime_error( "'add_via' requires 'pos': [x_mm, y_mm]" );

    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    double                 diaMm = req.value( "diameter_mm", mmFromNm( bds.GetCurrentViaSize() ) );
    double                 drillMm = req.value( "drill_mm", mmFromNm( bds.GetCurrentViaDrill() ) );
    PCB_LAYER_ID           topLayer = req.contains( "top_layer" ) ? parseLayer( *m_board, req["top_layer"] ) : F_Cu;
    PCB_LAYER_ID           botLayer = req.contains( "bottom_layer" ) ? parseLayer( *m_board, req["bottom_layer"] ) : B_Cu;

    NETINFO_ITEM* net = nullptr;
    if( req.contains( "net" ) && req["net"].is_string() )
    {
        net = m_board->FindNet( wxString::FromUTF8( req["net"].get<std::string>() ) );
        if( !net )
            throw std::runtime_error( "Unknown net: " + req["net"].get<std::string>() );
    }

    PCB_VIA* via = new PCB_VIA( m_board.get() );
    via->SetPosition( VECTOR2I( nmFromMm( req["pos"][0].get<double>() ),
                                nmFromMm( req["pos"][1].get<double>() ) ) );
    via->SetViaType( parseViaType( req.value( "via_type", std::string( "through" ) ) ) );
    via->SetLayerPair( topLayer, botLayer );
    via->SetWidth( PADSTACK::ALL_LAYERS, nmFromMm( diaMm ) );
    via->SetDrill( nmFromMm( drillMm ) );
    if( net )
        via->SetNet( net );
    if( req.value( "locked", false ) )
        via->SetLocked( true );

    std::string id = via->m_Uuid.AsStdString();
    m_board->Add( via, ADD_MODE::APPEND );
    m_board->BuildConnectivity();
    resyncWorld();

    return json{
        { "ok", true },
        { "uuid", id },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

// ---------------------------------------------------------------------------
// In-process KiCad 10 native DRC (all 25 geometric & electrical providers)
// ---------------------------------------------------------------------------

json PnsSession::cmdRunDrc( const json& req )
{
    ensureLoaded();

    if( req.value( "fill_zones", false ) )
    {
        std::vector<ZONE*> zones;
        for( ZONE* z : m_board->Zones() )
            if( !z->GetIsRuleArea() )
                zones.push_back( z );
        if( !zones.empty() )
        {
            ZONE_FILLER filler( m_board.get(), nullptr );
            filler.Fill( zones );
            m_board->BuildConnectivity();
        }
    }

    std::string rulesPath = req.value( "rules", m_rulesPath );
    bool        reportAllTrackErrors = req.value( "report_all_track_errors", true );
    bool        includeWarnings = req.value( "include_warnings", true );
    bool        testFootprints = req.value( "test_footprints", false );

    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    auto                   engine = std::make_shared<DRC_ENGINE>( m_board.get(), &bds );

    if( !rulesPath.empty() )
    {
        wxFileName fn( wxString::FromUTF8( rulesPath ) );
        engine->InitEngine( fn.FileExists() ? fn : wxFileName() );
    }
    else
    {
        engine->InitEngine( wxFileName() );
    }

    std::mutex mu;
    json       violations = json::array();
    json       unconnected = json::array();
    int        errorCount = 0;
    int        warningCount = 0;

    engine->SetViolationHandler(
            [&]( const std::shared_ptr<DRC_ITEM>& item, const VECTOR2I& pos, int layer,
                 const std::function<void( PCB_MARKER* )>& ) {
                if( !item )
                    return;

                SEVERITY sev = RPT_SEVERITY_UNDEFINED;
                if( DRC_RULE* rule = item->GetViolatingRule() )
                    sev = rule->m_Severity;
                if( sev == RPT_SEVERITY_UNDEFINED )
                    sev = bds.GetSeverity( item->GetErrorCode() );

                if( sev == RPT_SEVERITY_IGNORE || sev == RPT_SEVERITY_EXCLUSION )
                    return;

                if( !includeWarnings && sev == RPT_SEVERITY_WARNING )
                    return;

                json itemIds = json::array();
                for( const KIID& id : item->GetIDs() )
                {
                    if( id != niluuid )
                        itemIds.push_back( id.AsStdString() );
                }

                json entry{
                    { "code", item->GetErrorCode() },
                    { "type", item->GetSettingsKey().ToStdString() },
                    { "severity", severityToString( sev ) },
                    { "description", item->GetErrorMessage( false ).ToStdString() },
                    { "x_mm", mmFromNm( pos.x ) },
                    { "y_mm", mmFromNm( pos.y ) },
                    { "layer", layer >= 0 ? layerName( *m_board, static_cast<PCB_LAYER_ID>( layer ) ) : "" },
                    { "items", itemIds }
                };

                std::lock_guard<std::mutex> lock( mu );
                if( item->GetErrorCode() == DRCE_UNCONNECTED_ITEMS )
                {
                    unconnected.push_back( std::move( entry ) );
                }
                else
                {
                    if( sev == RPT_SEVERITY_ERROR )
                        ++errorCount;
                    else if( sev == RPT_SEVERITY_WARNING )
                        ++warningCount;
                    violations.push_back( std::move( entry ) );
                }
            } );

    engine->RunTests( EDA_UNITS::MM, reportAllTrackErrors, testFootprints, nullptr );
    engine->ClearViolationHandler();

    return json{
        { "ok", true },
        { "error_count", errorCount },
        { "warning_count", warningCount },
        { "unconnected_count", static_cast<int>( unconnected.size() ) },
        { "violations", violations },
        { "unconnected_items", unconnected }
    };
}
