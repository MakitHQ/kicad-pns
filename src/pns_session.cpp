/*
 * High-level headless PNS routing session implementation (KiCad 10.0.4).
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include "pns_session.h"
#include "pns_headless_iface.h"

#include <pns_algo_base.h>
#include <pns_arc.h>
#include <pns_item.h>
#include <pns_itemset.h>
#include <pns_line.h>
#include <pns_node.h>
#include <pns_placement_algo.h>
#include <pns_router.h>
#include <pns_routing_settings.h>
#include <pns_segment.h>
#include <pns_sizes_settings.h>
#include <pns_solid.h>
#include <pns_via.h>

#include <base_units.h>
#include <board.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_algo.h>
#include <connectivity/connectivity_data.h>
#include <drc/drc_engine.h>
#include <footprint.h>
#include <geometry/direction45.h>
#include <netclass.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.h>
#include <pcb_track.h>
#include <project.h>
#include <project/net_settings.h>
#include <ratsnest/ratsnest_data.h>
#include <richio.h>
#include <settings/settings_manager.h>

#include <wx/filename.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

using json = nlohmann::json;

namespace
{

inline int nmFromMm( double mm )
{
    return pcbIUScale.mmToIU( mm );
}

inline double mmFromNm( int nm )
{
    return pcbIUScale.IUTomm( nm );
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

    throw std::runtime_error( "Unknown drag_mode: " + mode );
}

PNS::ITEM* pickSingleItem( PNS::ROUTER& router, const VECTOR2I& pos, PNS::NET_HANDLE preferredNet,
                           int pnsLayer, bool preferCopperTrackOrVia = false )
{
    // Small search slop so slightly rounded mm coordinates still catch pads/vias/tracks.
    const int        slop = nmFromMm( 0.05 );
    PNS::ITEM_SET    items = router.QueryHoverItems( pos, slop );
    PNS::ITEM*       best = nullptr;
    int              bestScore = -1;

    for( PNS::ITEM* item : items.Items() )
    {
        if( !item || !item->Layers().Overlaps( pnsLayer ) )
            continue;

        if( item->OfKind( PNS::ITEM::HOLE_T ) )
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
    case PAD_ATTRIB::PTH:           return "thru_hole";
    case PAD_ATTRIB::SMD:           return "smd";
    case PAD_ATTRIB::CONN:          return "connect";
    case PAD_ATTRIB::NPTH:          return "np_thru_hole";
    default:                        return "unknown";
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
    m_checkpoints.clear();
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

void PnsSession::initRouter()
{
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

json PnsSession::handleCommand( const json& req )
{
    if( !req.is_object() || !req.contains( "cmd" ) || !req["cmd"].is_string() )
        return json{ { "ok", false }, { "error", "Request must be a JSON object with string 'cmd'" } };

    const std::string cmd = req["cmd"].get<std::string>();

    try
    {
        json res;
        if( cmd == "ping" )
            res = json{ { "ok", true }, { "pong", true } };
        else if( cmd == "load" )
            res = cmdLoad( req );
        else if( cmd == "board_info" )
            res = cmdBoardInfo( req );
        else if( cmd == "checkpoint" )
            res = cmdCheckpoint( req );
        else if( cmd == "rollback" )
            res = cmdRollback( req );
        else if( cmd == "delete_net_tracks" )
            res = cmdDeleteNetTracks( req );
        else if( cmd == "route_track" )
            res = cmdRouteTrack( req );
        else if( cmd == "drag_track" )
            res = cmdDragTrack( req );
        else if( cmd == "save" )
            res = cmdSave( req );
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

    auto drcEngine = std::make_shared<DRC_ENGINE>( m_board.get(), &m_board->GetDesignSettings() );
    bool rulesLoaded = false;

    if( druFn.FileExists() )
    {
        drcEngine->InitEngine( druFn );
        m_rulesPath = druFn.GetFullPath().ToStdString();
        rulesLoaded = true;
    }
    else
    {
        drcEngine->InitEngine( wxFileName() );
    }

    m_board->GetDesignSettings().m_DRCEngine = drcEngine;
    m_board->BuildListOfNets();
    initRouter();

    return json{
        { "ok", true },
        { "board", m_boardPath },
        { "project_loaded", projectLoaded },
        { "rules_loaded", rulesLoaded },
        { "copper_layers", m_board->GetCopperLayerCount() },
        { "net_count", m_board->GetNetCount() },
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
            { "name", netItem->GetNetname().ToStdString() }
        } );
    }

    json result{
        { "ok", true },
        { "board", m_boardPath },
        { "copper_layers", m_board->GetCopperLayerCount() },
        { "layers", layers },
        { "nets", nets },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };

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
                    { "net", via->GetNetname().ToStdString() }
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
                    { "net", arc->GetNetname().ToStdString() }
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
                    { "net", item->GetNetname().ToStdString() }
                } );
            }
        }

        result["tracks"] = tracks;
        result["vias"] = vias;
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
                ratsnest.push_back( {
                    { "net_code", code },
                    { "net", netItem->GetNetname().ToStdString() },
                    { "x1_mm", mmFromNm( a.x ) },
                    { "y1_mm", mmFromNm( a.y ) },
                    { "x2_mm", mmFromNm( b.x ) },
                    { "y2_mm", mmFromNm( b.y ) }
                } );
            }
        }
        result["ratsnest"] = ratsnest;
    }

    return result;
}

json PnsSession::cmdCheckpoint( const json& )
{
    ensureLoaded();

    Checkpoint ckpt;
    ckpt.tracks.reserve( m_board->Tracks().size() );

    for( PCB_TRACK* item : m_board->Tracks() )
        ckpt.tracks.emplace_back( static_cast<BOARD_ITEM*>( item->Clone() ) );

    int64_t id = m_nextCheckpointId++;
    m_checkpoints.emplace( id, std::move( ckpt ) );

    return json{
        { "ok", true },
        { "checkpoint_id", id },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) }
    };
}

json PnsSession::cmdRollback( const json& req )
{
    ensureLoaded();

    if( !req.contains( "checkpoint_id" ) || !req["checkpoint_id"].is_number_integer() )
        throw std::runtime_error( "'rollback' requires integer 'checkpoint_id'" );

    int64_t id = req["checkpoint_id"].get<int64_t>();
    auto    it = m_checkpoints.find( id );

    if( it == m_checkpoints.end() )
        throw std::runtime_error( "Unknown checkpoint_id: " + std::to_string( id ) );

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();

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

    m_board->BuildConnectivity();
    resyncWorld();

    if( req.value( "release", false ) )
        m_checkpoints.erase( it );

    return json{
        { "ok", true },
        { "checkpoint_id", id },
        { "track_count", static_cast<int>( m_board->Tracks().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}

json PnsSession::cmdDeleteNetTracks( const json& req )
{
    ensureLoaded();

    std::unordered_set<int> targetNetCodes;
    bool                    deleteAll = req.value( "all", false );

    if( !deleteAll )
    {
        if( !req.contains( "nets" ) || !req["nets"].is_array() )
            throw std::runtime_error( "'delete_net_tracks' requires array 'nets' or 'all': true" );

        for( const json& n : req["nets"] )
        {
            if( n.is_number_integer() )
            {
                targetNetCodes.insert( n.get<int>() );
            }
            else if( n.is_string() )
            {
                NETINFO_ITEM* net = m_board->FindNet( wxString::FromUTF8( n.get<std::string>() ) );
                if( net )
                    targetNetCodes.insert( net->GetNetCode() );
            }
        }
    }

    std::vector<BOARD_ITEM*> toRemove;
    for( PCB_TRACK* item : m_board->Tracks() )
    {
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

json PnsSession::cmdRouteTrack( const json& req )
{
    ensureLoaded();

    if( !req.contains( "start" ) || !req["start"].is_array() || req["start"].size() != 2 )
        throw std::runtime_error( "'route_track' requires 'start': [x_mm, y_mm]" );

    if( !req.contains( "points" ) || !req["points"].is_array() || req["points"].empty() )
        throw std::runtime_error( "'route_track' requires non-empty 'points' array" );

    PCB_LAYER_ID startLayer = req.contains( "layer" ) ? parseLayer( *m_board, req["layer"] ) : F_Cu;
    PNS::PNS_MODE mode = parseRoutingMode( req.value( "mode", std::string( "walkaround" ) ) );
    bool          diffPair = req.value( "diff_pair", false );
    bool          forceFinish = req.value( "force_finish", true );
    bool          freeAngle = req.value( "free_angle", false );
    bool          atomic = req.value( "atomic", true );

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

    // Optional rollback snapshot if atomic and a multi-leg route fails mid-way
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

    resyncWorld();
    m_iface->ClearLastCommitIds();

    m_settings->SetMode( mode );
    m_settings->SetFreeAngleMode( freeAngle );
    m_settings->SetShoveVias( req.value( "shove_vias", true ) );
    m_settings->SetRemoveLoops( req.value( "remove_loops", true ) );

    if( req.contains( "corner_mode" ) && req["corner_mode"].is_string() )
        m_settings->SetCornerMode( parseCornerMode( req["corner_mode"].get<std::string>() ) );

    m_router->SetMode( diffPair ? PNS::PNS_MODE_ROUTE_DIFF_PAIR : PNS::PNS_MODE_ROUTE_SINGLE );

    int              pnsStartLayer = m_iface->GetPNSLayerFromBoardLayer( startLayer );
    PNS::NET_HANDLE  explicitNet = nullptr;

    if( req.contains( "net" ) && req["net"].is_string() )
    {
        NETINFO_ITEM* net = m_board->FindNet( wxString::FromUTF8( req["net"].get<std::string>() ) );
        if( !net )
            throw std::runtime_error( "Unknown net: " + req["net"].get<std::string>() );
        explicitNet = net;
    }

    PNS::ITEM* startItem = pickSingleItem( *m_router, startPos, explicitNet, pnsStartLayer );
    VECTOR2I   startSnap = startItem ? snapToItem( startItem, startPos ) : startPos;

    PNS::SIZES_SETTINGS sizes( m_router->Sizes() );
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

            vs.SetViaType( VIATYPE::THROUGH );
            vs.ClearLayerPairs();
            vs.AddLayerPair( m_iface->GetPNSLayerFromBoardLayer( curLayer ),
                             m_iface->GetPNSLayerFromBoardLayer( wp.layer ) );
            m_router->UpdateSizes( vs );

            if( !m_router->IsPlacingVia() )
                m_router->ToggleViaPlacement();

            m_router->Move( reached, nullptr );

            if( !m_router->FixRoute( reached, nullptr, false, false )
                && m_router->Placer()
                && ( m_router->Placer()->CurrentEnd() - reached ).EuclideanNorm() > tol )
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

    resyncWorld();
    m_iface->ClearLastCommitIds();

    m_settings->SetMode( mode );
    m_settings->SetShoveVias( req.value( "shove_vias", true ) );
    m_settings->SetSmoothDraggedSegments( req.value( "smooth", true ) );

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
