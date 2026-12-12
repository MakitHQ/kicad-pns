/*
 * High-level agent-repair commands for headless KiCad 10.0.4 PNS:
 *   triage, inspect, auto_route (with atomic swap_route & guard_regression),
 *   edit_local (handle-aware drag / move_via / ripup / lock / unlock),
 *   polish, find_via_spots, render_view, list_checkpoints.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include "pns_session.h"
#include "pns_headless_iface.h"
#include "pns_handles.h"
#include "pns_pathfinder.h"
#include "pns_render.h"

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
#include <connectivity/connectivity_data.h>
#include <drc/drc_engine.h>
#include <drc/drc_item.h>
#include <drc/drc_rule.h>
#include <eda_units.h>
#include <footprint.h>
#include <geometry/seg.h>
#include <geometry/shape.h>
#include <netclass.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <project/net_settings.h>
#include <ratsnest/ratsnest_data.h>
#include <widgets/report_severity.h>
#include <zone.h>

#include <wx/filename.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <unistd.h>
#include <unordered_map>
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

inline double round3( double v )
{
    return std::round( v * 1000.0 ) / 1000.0;
}

std::string layerNameOf( const BOARD& board, PCB_LAYER_ID layer )
{
    if( layer == UNDEFINED_LAYER || layer < 0 )
        return "";
    return board.GetLayerName( layer ).ToStdString();
}

PCB_LAYER_ID parseLayerId( const BOARD& board, const json& val )
{
    if( val.is_number_integer() )
        return static_cast<PCB_LAYER_ID>( val.get<int>() );
    if( val.is_string() )
    {
        PCB_LAYER_ID id = board.GetLayerID( wxString::FromUTF8( val.get<std::string>() ) );
        if( id == UNDEFINED_LAYER )
            throw std::runtime_error( "Unknown layer: " + val.get<std::string>() );
        return id;
    }
    throw std::runtime_error( "Layer must be a string (e.g. \"F.Cu\") or integer layer id" );
}

std::vector<PCB_LAYER_ID> parseLayerList( const BOARD& board, const json& arr )
{
    std::vector<PCB_LAYER_ID> out;
    if( !arr.is_array() )
        return out;
    for( const json& el : arr )
        out.push_back( parseLayerId( board, el ) );
    return out;
}

PNS::PNS_MODE parseMode( const std::string& mode )
{
    if( mode == "shove" )
        return PNS::RM_Shove;
    if( mode == "walkaround" )
        return PNS::RM_Walkaround;
    if( mode == "highlight" || mode == "mark_obstacles" )
        return PNS::RM_MarkObstacles;
    throw std::runtime_error( "Unknown routing mode: '" + mode + "' (expected shove | walkaround | highlight)" );
}

std::string sevToString( SEVERITY sev )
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

PNS::ITEM* pickItemForPns( PNS::ROUTER& router, const VECTOR2I& pos, PNS::NET_HANDLE preferredNet,
                           int pnsLayer, bool preferTrackOrVia = false, int slopNm = 0 )
{
    const int     slop = slopNm > 0 ? slopNm : nmFromMm( 0.15 );
    PNS::ITEM_SET items = router.QueryHoverItems( pos, slop );
    PNS::ITEM*    best = nullptr;
    int           bestScore = -1;
    double        bestDistSq = 1e30;

    for( PNS::ITEM* item : items.Items() )
    {
        if( !item || !item->Layers().Overlaps( pnsLayer ) )
            continue;
        if( item->OfKind( PNS::ITEM::HOLE_T ) )
            continue;
        if( preferredNet && item->Net() != preferredNet )
            continue;

        int score = 0;
        if( preferTrackOrVia )
        {
            if( item->OfKind( PNS::ITEM::VIA_T ) )
                score = 45;
            else if( item->OfKind( PNS::ITEM::SEGMENT_T | PNS::ITEM::ARC_T ) )
                score = 40;
            else if( item->OfKind( PNS::ITEM::SOLID_T ) )
                score = 15;
        }
        else
        {
            if( item->OfKind( PNS::ITEM::SOLID_T ) )
                score = 45;
            else if( item->OfKind( PNS::ITEM::VIA_T ) )
                score = 40;
            else if( item->OfKind( PNS::ITEM::SEGMENT_T | PNS::ITEM::ARC_T ) )
                score = 35;
        }

        if( preferredNet && item->Net() == preferredNet )
            score += 20;

        VECTOR2I anchorPos = item->Anchor( 0 );
        double   dx = static_cast<double>( anchorPos.x - pos.x );
        double   dy = static_cast<double>( anchorPos.y - pos.y );
        double   distSq = dx * dx + dy * dy;

        if( score > bestScore || ( score == bestScore && distSq < bestDistSq ) )
        {
            bestScore = score;
            bestDistSq = distSq;
            best = item;
        }
    }
    return best;
}

VECTOR2I snapPosToPnsItem( PNS::ITEM* item, const VECTOR2I& pos )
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
        int        tol = nmFromMm( 0.15 );
        if( ( seg.A - pos ).EuclideanNorm() <= tol )
            return seg.A;
        if( ( seg.B - pos ).EuclideanNorm() <= tol )
            return seg.B;
        return seg.NearestPoint( pos );
    }
    return pos;
}

std::vector<VECTOR2I> stepPoints( const VECTOR2I& from, const VECTOR2I& to )
{
    std::vector<VECTOR2I> out;
    VECTOR2I              delta = to - from;
    double                dist = delta.EuclideanNorm();
    const double          maxStep = static_cast<double>( nmFromMm( 1.5 ) );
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

int openCountForNet( BOARD& board, int netCode )
{
    if( netCode <= 0 )
        return static_cast<int>( board.GetConnectivity()->GetUnconnectedCount( false ) );
    RN_NET* rn = board.GetConnectivity()->GetRatsnestForNet( netCode );
    return rn ? static_cast<int>( rn->GetEdges().size() ) : 0;
}

json serializeAnchor( const BOARD& board, const ResolvedAnchor& a, bool detailed )
{
    json layers = json::array();
    for( PCB_LAYER_ID lid : a.layers )
        layers.push_back( layerNameOf( board, lid ) );

    json out{
        { "label", a.label },
        { "kind", a.kind },
        { "pos_mm", { round3( mmFromNm( a.pos.x ) ), round3( mmFromNm( a.pos.y ) ) } },
        { "layers", layers }
    };
    if( detailed )
    {
        out["handle"] = a.handle;
        out["net"] = a.netName;
    }
    return out;
}

json serializeOpen( const BOARD& board, const OpenRecord& o, bool detailed )
{
    json out{
        { "open_id", o.id },
        { "net", o.netName },
        { "from", o.from.label },
        { "to", o.to.label },
        { "distance_mm", round3( o.distanceMm ) }
    };
    if( o.isDiffPair )
        out["diff_pair_with"] = o.coupledNet;

    if( detailed )
    {
        out["from_detail"] = serializeAnchor( board, o.from, true );
        out["to_detail"] = serializeAnchor( board, o.to, true );
    }
    else
    {
        out["from_mm"] = { round3( mmFromNm( o.from.pos.x ) ), round3( mmFromNm( o.from.pos.y ) ) };
        out["to_mm"] = { round3( mmFromNm( o.to.pos.x ) ), round3( mmFromNm( o.to.pos.y ) ) };
        if( !o.from.layers.empty() )
            out["from_layer"] = layerNameOf( board, o.from.layers.front() );
        if( !o.to.layers.empty() )
            out["to_layer"] = layerNameOf( board, o.to.layers.front() );
    }
    return out;
}

json serializeBlocker( const BlockerInfo& b, bool detailed )
{
    json out{
        { "handle", b.handle },
        { "kind", b.kind },
        { "net", b.net },
        { "layer", b.layerName },
        { "crossing_mm", { round3( mmFromNm( b.crossingPos.x ) ), round3( mmFromNm( b.crossingPos.y ) ) } },
        { "locked", b.locked },
        { "net_segments", b.netSegmentCount }
    };
    if( detailed )
        out["uuid"] = b.uuid;
    return out;
}

json serializeWaypoints( const BOARD& board, const std::vector<RouteWaypoint>& wps )
{
    json arr = json::array();
    for( const RouteWaypoint& w : wps )
    {
        arr.push_back( { round3( mmFromNm( w.pos.x ) ), round3( mmFromNm( w.pos.y ) ),
                         layerNameOf( board, w.layer ) } );
    }
    return arr;
}

double totalTrackLengthMm( BOARD& board )
{
    double sum = 0.0;
    for( PCB_TRACK* tr : board.Tracks() )
    {
        if( tr->Type() == PCB_VIA_T )
            continue;
        sum += mmFromNm( static_cast<int64_t>( std::llround( tr->GetLength() ) ) );
    }
    return sum;
}

std::string makeTempPngPath()
{
    char tmpl[] = "/tmp/kicad-pns-view-XXXXXX.png";
    int  fd = mkstemps( tmpl, 4 );
    if( fd >= 0 )
        close( fd );
    return std::string( tmpl );
}

BOX2I parseBboxMm( const json& arr )
{
    if( !arr.is_array() || arr.size() != 4 )
        throw std::runtime_error( "'bbox_mm' must be [min_x_mm, min_y_mm, max_x_mm, max_y_mm]" );
    double x0 = arr[0].get<double>();
    double y0 = arr[1].get<double>();
    double x1 = arr[2].get<double>();
    double y1 = arr[3].get<double>();
    if( x1 < x0 )
        std::swap( x0, x1 );
    if( y1 < y0 )
        std::swap( y0, y1 );
    VECTOR2I org( nmFromMm( x0 ), nmFromMm( y0 ) );
    VECTOR2I sz( nmFromMm( x1 - x0 ), nmFromMm( y1 - y0 ) );
    return BOX2I( org, sz );
}

} // namespace

// ---------------------------------------------------------------------------
// Shared internal helpers on PnsSession
// ---------------------------------------------------------------------------

PnsSession::TrackSnapshot PnsSession::takeTrackSnapshot() const
{
    TrackSnapshot snap;
    snap.tracks.reserve( m_board->Tracks().size() );
    for( PCB_TRACK* item : m_board->Tracks() )
    {
        snap.tracks.emplace_back( static_cast<BOARD_ITEM*>( item->Clone() ) );
        if( item->GetNetCode() > 0 )
            snap.netTrackCounts[item->GetNetCode()]++;
    }
    return snap;
}

void PnsSession::restoreTrackSnapshot( const TrackSnapshot& snap )
{
    if( m_router && m_router->RoutingInProgress() )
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

    for( const std::unique_ptr<BOARD_ITEM>& saved : snap.tracks )
        m_board->Add( static_cast<BOARD_ITEM*>( saved->Clone() ), ADD_MODE::APPEND );

    m_board->SynchronizeNetsAndNetClasses( false );
    m_board->BuildConnectivity();
    resyncWorld();
    m_handles.syncTracksAndVias( *m_board );
    m_handles.refreshOpens( *m_board );
}

PnsSession::DrcRunSummary PnsSession::runDrcInternal( bool includeWarnings, bool refreshHandles,
                                                      bool ignoreCopperZones )
{
    DrcRunSummary summary;
    m_handles.syncTracksAndVias( *m_board );

    // Map UUID -> (handle, netName) for pads and tracks/vias, and collect copper zone UUIDs
    std::unordered_map<std::string, std::pair<std::string, std::string>> uuidInfo;
    std::unordered_set<std::string>                                      copperZoneUuids;
    for( PCB_TRACK* tr : m_board->Tracks() )
    {
        std::string u = tr->m_Uuid.AsStdString();
        uuidInfo[u] = { m_handles.handleForUuid( u ), tr->GetNetname().ToStdString() };
    }
    for( FOOTPRINT* fp : m_board->Footprints() )
    {
        std::string ref = fp->GetReference().ToStdString();
        for( PAD* pad : fp->Pads() )
        {
            std::string u = pad->m_Uuid.AsStdString();
            uuidInfo[u] = { ref + "." + pad->GetNumber().ToStdString(), pad->GetNetname().ToStdString() };
        }
    }
    for( ZONE* z : m_board->Zones() )
    {
        if( !z->GetIsRuleArea() )
            copperZoneUuids.insert( z->m_Uuid.AsStdString() );
    }

    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    auto                   engine = std::make_shared<DRC_ENGINE>( m_board.get(), &bds );

    if( !m_rulesPath.empty() )
    {
        wxFileName fn( wxString::FromUTF8( m_rulesPath ) );
        engine->InitEngine( fn.FileExists() ? fn : wxFileName() );
    }
    else
    {
        engine->InitEngine( wxFileName() );
    }

    std::mutex mu;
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

                std::lock_guard<std::mutex> lock( mu );
                if( item->GetErrorCode() == DRCE_UNCONNECTED_ITEMS )
                {
                    ++summary.unconnectedCount;
                    return;
                }

                if( !includeWarnings && sev == RPT_SEVERITY_WARNING )
                    return;

                // During intermediate routing regression checks, ignore stale copper-pour zone
                // clearance/shorting/hole-clearance against newly added tracks and vias
                // (refilling zones in polish resolves them cleanly).
                if( ignoreCopperZones && !copperZoneUuids.empty()
                    && ( item->GetErrorCode() == DRCE_CLEARANCE
                         || item->GetErrorCode() == DRCE_SHORTING_ITEMS
                         || item->GetErrorCode() == DRCE_HOLE_CLEARANCE ) )
                {
                    for( const KIID& id : item->GetIDs() )
                    {
                        if( id != niluuid && copperZoneUuids.count( id.AsStdString() ) )
                            return;
                    }
                }

                if( sev == RPT_SEVERITY_ERROR )
                    ++summary.errorCount;
                else if( sev == RPT_SEVERITY_WARNING )
                    ++summary.warningCount;

                DrcRecord rec;
                rec.code = item->GetErrorCode();
                rec.type = item->GetSettingsKey().ToStdString();
                rec.severity = sevToString( sev );
                rec.description = item->GetErrorMessage( false ).ToStdString();
                rec.pos = pos;
                rec.layer = layer >= 0 ? static_cast<PCB_LAYER_ID>( layer ) : UNDEFINED_LAYER;
                rec.layerName = layer >= 0 ? layerNameOf( *m_board, rec.layer ) : "";

                std::unordered_set<std::string> netSet;
                for( const KIID& id : item->GetIDs() )
                {
                    if( id == niluuid )
                        continue;
                    std::string u = id.AsStdString();
                    rec.itemUuids.push_back( u );
                    auto it = uuidInfo.find( u );
                    if( it != uuidInfo.end() )
                    {
                        if( !it->second.first.empty() )
                            rec.itemHandles.push_back( it->second.first );
                        if( !it->second.second.empty() && !netSet.count( it->second.second ) )
                        {
                            netSet.insert( it->second.second );
                            rec.nets.push_back( it->second.second );
                        }
                    }
                }

                summary.records.push_back( std::move( rec ) );
            } );

    engine->RunTests( EDA_UNITS::MM, true, false, nullptr );
    engine->ClearViolationHandler();

    // Sort: errors first, then high-priority copper/shorting/clearance issues, then deterministic pos
    auto sevRank = []( const std::string& s ) {
        if( s == "error" )
            return 0;
        if( s == "warning" )
            return 1;
        return 2;
    };
    std::sort( summary.records.begin(), summary.records.end(),
               [&]( const DrcRecord& a, const DrcRecord& b ) {
                   int sa = sevRank( a.severity );
                   int sb = sevRank( b.severity );
                   if( sa != sb )
                       return sa < sb;
                   if( a.type != b.type )
                       return a.type < b.type;
                   if( a.pos.x != b.pos.x )
                       return a.pos.x < b.pos.x;
                   return a.pos.y < b.pos.y;
               } );

    if( refreshHandles )
        m_handles.setDrcRecords( summary.records );

    return summary;
}

PnsSession::PnsExecResult PnsSession::executePnsWaypoints( const VECTOR2I& startPos,
                                                           PCB_LAYER_ID startLayer,
                                                           const std::vector<RouteWaypoint>& waypoints,
                                                           int netCode, const std::string& modeStr,
                                                           bool diffPair, double widthMm,
                                                           double diffPairGapMm, double viaDiaMm,
                                                           double viaDrillMm, bool atomic )
{
    PnsExecResult out;
    out.endPos = startPos;
    out.endLayer = startLayer;

    if( waypoints.empty() )
    {
        out.message = "No waypoints provided";
        return out;
    }

    TrackSnapshot backup;
    if( atomic )
        backup = takeTrackSnapshot();

    // Record net-code map of existing tracks so we can report shoved nets
    std::unordered_map<std::string, int> uuidToNetBefore;
    for( PCB_TRACK* tr : m_board->Tracks() )
        uuidToNetBefore[tr->m_Uuid.AsStdString()] = tr->GetNetCode();

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();
    m_interactiveRouting = false;

    resyncWorld();
    m_iface->ClearLastCommitIds();

    PNS::PNS_MODE mode = parseMode( modeStr );
    m_settings->SetMode( mode );
    applyRoutingSettings( m_activeRoutingOpts );

    m_router->SetMode( diffPair ? PNS::PNS_MODE_ROUTE_DIFF_PAIR : PNS::PNS_MODE_ROUTE_SINGLE );

    int             pnsStartLayer = m_iface->GetPNSLayerFromBoardLayer( startLayer );
    PNS::NET_HANDLE explicitNet = netCode > 0 ? m_board->FindNet( netCode ) : nullptr;
    PNS::ITEM*      startItem = pickItemForPns( *m_router, startPos, explicitNet, pnsStartLayer );
    VECTOR2I        startSnap = startItem ? snapPosToPnsItem( startItem, startPos ) : startPos;
    int             partnerNetCode = 0;
    if( diffPair && m_iface && m_iface->GetRuleResolver() )
    {
        PNS::NET_HANDLE refNet = startItem && startItem->Net() ? startItem->Net() : explicitNet;
        if( PNS::NET_HANDLE coupled = m_iface->GetRuleResolver()->DpCoupledNet( refNet ) )
            partnerNetCode = m_iface->GetNetCode( coupled );
    }

    PNS::SIZES_SETTINGS    sizes( m_router->Sizes() );
    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    m_iface->SetStartLayerFromPCBNew( startLayer );
    bds.m_TempOverrideTrackWidth = false;
    m_iface->ImportSizes( sizes, startItem, explicitNet, VECTOR2D( startSnap ) );

    if( widthMm > 0.0 )
    {
        int w = nmFromMm( widthMm );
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
    if( diffPair && diffPairGapMm > 0.0 )
    {
        sizes.SetDiffPairGap( nmFromMm( diffPairGapMm ) );
        sizes.SetDiffPairGapSource( wxS( "kicad-pns" ) );
        sizes.SetDiffPairViaGapSameAsTraceGap( true );
    }
    if( viaDiaMm > 0.0 )
        sizes.SetViaDiameter( nmFromMm( viaDiaMm ) );
    if( viaDrillMm > 0.0 )
        sizes.SetViaDrill( nmFromMm( viaDrillMm ) );

    sizes.ClearLayerPairs();
    sizes.AddLayerPair( m_iface->GetPNSLayerFromBoardLayer( F_Cu ),
                        m_iface->GetPNSLayerFromBoardLayer( B_Cu ) );
    m_router->UpdateSizes( sizes );

    if( !m_router->StartRouting( startSnap, startItem, pnsStartLayer ) )
    {
        out.message = m_router->FailureReason().ToStdString();
        if( out.message.empty() )
            out.message = "StartRouting failed";
        m_router->StopRouting();
        return out;
    }

    PNS::NET_HANDLE net = startItem ? startItem->Net() : explicitNet;
    PCB_LAYER_ID    curLayer = startLayer;
    VECTOR2I        reached = startSnap;
    bool            done = false;
    bool            ok = true;
    const int       tol = nmFromMm( 0.05 );

    // Prime LINE_PLACER so m_currentNode is initialized before any ToggleViaPlacement() call
    // (KiCad 10 LINE_PLACER::buildInitialLine dereferences m_currentNode inside VIA::PushoutForce).
    m_router->Move( startSnap, startItem );

    for( size_t i = 0; i < waypoints.size() && !done && ok; ++i )
    {
        const RouteWaypoint& wp = waypoints[i];
        bool                 last = ( i + 1 == waypoints.size() );

        // Look ahead: if next waypoint is a layer switch at (nearly) the same position as wp,
        // place the via together with the incoming segment into wp.pos so KiCad 10 LINE_PLACER
        // enters the mid-route continuation path (l.SegmentCount() >= 1) instead of terminating on an empty line!
        bool viaAtEndOfThisLeg = false;
        PCB_LAYER_ID nextLayerAfterVia = curLayer;
        if( !last && wp.layer == curLayer && waypoints[i + 1].layer != curLayer
            && ( waypoints[i + 1].pos - wp.pos ).EuclideanNorm() <= nmFromMm( 0.15 ) )
        {
            viaAtEndOfThisLeg = true;
            nextLayerAfterVia = waypoints[i + 1].layer;
        }

        // Helper to restart PNS routing from a committed mid-route via on a new layer
        auto restartFromCommittedVia = [&]( const VECTOR2I& vpos, PCB_LAYER_ID newLayer ) -> bool {
            m_router->CommitRouting();
            if( m_router->RoutingInProgress() )
                m_router->StopRouting();
            m_board->BuildConnectivity();
            resyncWorld();

            int        pnsNewL = m_iface->GetPNSLayerFromBoardLayer( newLayer );
            int        viaSlop = diffPair ? nmFromMm( 2.0 ) : nmFromMm( 0.25 );
            PNS::ITEM* viaItem = pickItemForPns( *m_router, vpos, explicitNet, pnsNewL, true, viaSlop );
            VECTOR2I   vSnap = viaItem ? snapPosToPnsItem( viaItem, vpos ) : vpos;

            PNS::SIZES_SETTINGS rs( m_router->Sizes() );
            m_iface->SetStartLayerFromPCBNew( newLayer );
            m_iface->ImportSizes( rs, viaItem, explicitNet, VECTOR2D( vSnap ) );
            if( widthMm > 0.0 )
            {
                if( diffPair )
                {
                    rs.SetDiffPairWidth( nmFromMm( widthMm ) );
                    rs.SetDiffPairWidthSource( wxS( "kicad-pns" ) );
                }
                else
                {
                    rs.SetTrackWidth( nmFromMm( widthMm ) );
                    rs.SetTrackWidthIsExplicit( true );
                }
            }
            if( diffPair && diffPairGapMm > 0.0 )
            {
                rs.SetDiffPairGap( nmFromMm( diffPairGapMm ) );
                rs.SetDiffPairGapSource( wxS( "kicad-pns" ) );
                rs.SetDiffPairViaGapSameAsTraceGap( true );
            }
            if( viaDiaMm > 0.0 )
                rs.SetViaDiameter( nmFromMm( viaDiaMm ) );
            if( viaDrillMm > 0.0 )
                rs.SetViaDrill( nmFromMm( viaDrillMm ) );
            m_router->UpdateSizes( rs );
            m_router->SetMode( diffPair ? PNS::PNS_MODE_ROUTE_DIFF_PAIR : PNS::PNS_MODE_ROUTE_SINGLE );

            if( !m_router->StartRouting( vSnap, viaItem, pnsNewL ) )
                return false;
            m_router->Move( vSnap, viaItem );
            curLayer = newLayer;
            reached = vSnap;
            startItem = viaItem;
            return true;
        };

        // Case A: Layer switch needed BEFORE moving to wp.pos (e.g. via right at startSnap or non-collocated layer change)
        if( wp.layer != curLayer )
        {
            PNS::SIZES_SETTINGS vs( m_router->Sizes() );
            if( viaDiaMm > 0.0 )
                vs.SetViaDiameter( nmFromMm( viaDiaMm ) );
            else if( vs.ViaDiameter() <= 0 )
                vs.SetViaDiameter( bds.GetCurrentViaSize() );
            if( viaDrillMm > 0.0 )
                vs.SetViaDrill( nmFromMm( viaDrillMm ) );
            else if( vs.ViaDrill() <= 0 )
                vs.SetViaDrill( bds.GetCurrentViaDrill() );
            vs.SetViaType( m_activeViaType );
            vs.ClearLayerPairs();
            int pnsFromL = m_iface->GetPNSLayerFromBoardLayer( curLayer );
            int pnsToL = m_iface->GetPNSLayerFromBoardLayer( wp.layer );
            vs.AddLayerPair( std::min( pnsFromL, pnsToL ), std::max( pnsFromL, pnsToL ) );
            m_router->UpdateSizes( vs );

            enum class ViaRes
            {
                FAILED,
                PLACED,
                COMMIT_AND_RESTART
            };

            auto tryPlaceViaAt = [&]( const VECTOR2I& vpos ) -> ViaRes {
                if( m_router->IsPlacingVia() )
                    m_router->ToggleViaPlacement();
                for( const VECTOR2I& q : stepPoints( reached, vpos ) )
                {
                    if( !m_router->Placer() || !m_router->Placer()->CurrentNode( false ) )
                        return ViaRes::FAILED;
                    m_router->Move( q, nullptr );
                }
                if( !m_router->Placer() || !m_router->Placer()->CurrentNode( false ) )
                    return ViaRes::FAILED;
                if( !m_router->IsPlacingVia() )
                    m_router->ToggleViaPlacement();
                m_router->Move( vpos, nullptr );
                bool fixRet = m_router->FixRoute( vpos, nullptr, false, false );
                if( fixRet )
                    return ViaRes::COMMIT_AND_RESTART;
                if( !m_router->Placer() || !m_router->Placer()->CurrentNode( false ) )
                    return ViaRes::FAILED;
                if( ( m_router->Placer()->CurrentEnd() - vpos ).EuclideanNorm() <= tol
                    && !m_router->IsPlacingVia() )
                    return ViaRes::PLACED;
                return ViaRes::FAILED;
            };

            ViaRes viaRes = tryPlaceViaAt( reached );
            if( viaRes == ViaRes::FAILED )
            {
                if( m_router->IsPlacingVia() )
                    m_router->ToggleViaPlacement();
                auto queryViaSpots = [&]( const VECTOR2I& center, double radiusMm, int k ) {
                    if( diffPair && partnerNetCode > 0 )
                    {
                        return PnsPathfinder::findDiffPairViaSpots(
                                *m_board, *m_router, *m_iface, center, netCode, partnerNetCode,
                                viaDiaMm > 0 ? nmFromMm( viaDiaMm ) : 0,
                                viaDrillMm > 0 ? nmFromMm( viaDrillMm ) : 0,
                                diffPairGapMm > 0 ? nmFromMm( diffPairGapMm ) : 0, radiusMm, k );
                    }
                    return PnsPathfinder::findViaSpots( *m_board, *m_router, *m_iface, center,
                                                        netCode,
                                                        viaDiaMm > 0 ? nmFromMm( viaDiaMm ) : 0,
                                                        viaDrillMm > 0 ? nmFromMm( viaDrillMm ) : 0,
                                                        radiusMm, k );
                };
                auto spots = queryViaSpots( reached, diffPair ? 3.5 : 2.0, 5 );
                if( ( wp.pos - reached ).EuclideanNorm() > nmFromMm( 0.5 ) )
                {
                    auto spots2 = queryViaSpots( wp.pos, diffPair ? 3.5 : 2.0, 3 );
                    spots.insert( spots.end(), spots2.begin(), spots2.end() );
                }
                for( const ViaSpot& sp : spots )
                {
                    if( !m_router->Placer() || !m_router->Placer()->CurrentNode( false ) )
                        break;
                    viaRes = tryPlaceViaAt( sp.pos );
                    if( viaRes != ViaRes::FAILED )
                    {
                        reached = sp.pos;
                        break;
                    }
                    if( m_router->IsPlacingVia() )
                        m_router->ToggleViaPlacement();
                }
            }

            if( viaRes == ViaRes::COMMIT_AND_RESTART )
            {
                // Empty-line via: commit the via, then either finish (if already at destination) or restart routing on wp.layer!
                bool atFinal = last && ( wp.pos - reached ).EuclideanNorm() <= nmFromMm( 0.15 );
                if( atFinal )
                {
                    done = true;
                    break;
                }
                if( !restartFromCommittedVia( reached, wp.layer ) )
                {
                    ok = false;
                    out.message = "Placed via on " + layerNameOf( *m_board, wp.layer )
                                  + " but failed to resume routing from via";
                    break;
                }
                if( !last && ( wp.pos - reached ).EuclideanNorm() <= tol )
                    continue;
            }
            else if( viaRes == ViaRes::FAILED )
            {
                ok = false;
                out.message = "Could not place via to " + layerNameOf( *m_board, wp.layer )
                              + " near (" + std::to_string( round3( mmFromNm( reached.x ) ) ) + ", "
                              + std::to_string( round3( mmFromNm( reached.y ) ) ) + ")";
                break;
            }
            else
            {
                m_router->SwitchLayer( m_iface->GetPNSLayerFromBoardLayer( wp.layer ) );
                curLayer = wp.layer;
                if( m_router->Placer() )
                    reached = m_router->Placer()->CurrentEnd();
                if( !last && ( wp.pos - reached ).EuclideanNorm() <= tol )
                    continue;
            }
        }

        if( !m_router->Placer() || !m_router->Placer()->CurrentNode( false ) )
        {
            ok = false;
            out.message = "Router placer became inactive before reaching waypoint " + std::to_string( i );
            break;
        }

        PNS::ITEM* endItem = nullptr;
        if( last && !viaAtEndOfThisLeg )
        {
            endItem = pickItemForPns( *m_router, wp.pos, net, m_router->GetCurrentLayer() );
            if( !endItem && diffPair )
                endItem = pickItemForPns( *m_router, wp.pos, net, m_router->GetCurrentLayer(),
                                          false, nmFromMm( 2.0 ) );
        }
        if( endItem == startItem )
            endItem = nullptr;

        VECTOR2I endSnap = endItem ? snapPosToPnsItem( endItem, wp.pos ) : wp.pos;

        // Case B: Combined incoming leg + via placement in one KiCad FixRoute() call!
        if( viaAtEndOfThisLeg )
        {
            PNS::SIZES_SETTINGS vs( m_router->Sizes() );
            if( viaDiaMm > 0.0 )
                vs.SetViaDiameter( nmFromMm( viaDiaMm ) );
            else if( vs.ViaDiameter() <= 0 )
                vs.SetViaDiameter( bds.GetCurrentViaSize() );
            if( viaDrillMm > 0.0 )
                vs.SetViaDrill( nmFromMm( viaDrillMm ) );
            else if( vs.ViaDrill() <= 0 )
                vs.SetViaDrill( bds.GetCurrentViaDrill() );
            vs.SetViaType( m_activeViaType );
            vs.ClearLayerPairs();
            int pnsFromL = m_iface->GetPNSLayerFromBoardLayer( curLayer );
            int pnsToL = m_iface->GetPNSLayerFromBoardLayer( nextLayerAfterVia );
            vs.AddLayerPair( std::min( pnsFromL, pnsToL ), std::max( pnsFromL, pnsToL ) );
            m_router->UpdateSizes( vs );

            auto tryLegWithVia = [&]( const VECTOR2I& vtarget ) -> int {
                // Returns: 0 = failed, 1 = placed & continuing, 2 = committed & needs restart
                if( m_router->IsPlacingVia() )
                    m_router->ToggleViaPlacement();
                auto pts = stepPoints( reached, vtarget );
                for( size_t pi = 0; pi < pts.size(); ++pi )
                {
                    if( !m_router->Placer() || !m_router->Placer()->CurrentNode( false ) )
                        return 0;
                    if( pi + 1 == pts.size() && !m_router->IsPlacingVia() )
                        m_router->ToggleViaPlacement();
                    m_router->Move( pts[pi], nullptr );
                }
                bool fixRet = m_router->FixRoute( vtarget, nullptr, false, false );
                if( fixRet )
                    return 2;
                if( !m_router->Placer() || !m_router->Placer()->CurrentNode( false ) )
                    return 0;
                if( !m_router->IsPlacingVia()
                    && ( m_router->Placer()->CurrentEnd() - vtarget ).EuclideanNorm() <= nmFromMm( 0.60 ) )
                    return 1;
                return 0;
            };

            int legViaRes = tryLegWithVia( endSnap );
            if( legViaRes == 0 )
            {
                if( m_router->IsPlacingVia() )
                    m_router->ToggleViaPlacement();
                auto spots = ( diffPair && partnerNetCode > 0 )
                                     ? PnsPathfinder::findDiffPairViaSpots(
                                               *m_board, *m_router, *m_iface, endSnap, netCode,
                                               partnerNetCode,
                                               viaDiaMm > 0 ? nmFromMm( viaDiaMm ) : 0,
                                               viaDrillMm > 0 ? nmFromMm( viaDrillMm ) : 0,
                                               diffPairGapMm > 0 ? nmFromMm( diffPairGapMm ) : 0,
                                               3.5, 5 )
                                     : PnsPathfinder::findViaSpots(
                                               *m_board, *m_router, *m_iface, endSnap, netCode,
                                               viaDiaMm > 0 ? nmFromMm( viaDiaMm ) : 0,
                                               viaDrillMm > 0 ? nmFromMm( viaDrillMm ) : 0,
                                               2.0, 4 );
                for( const ViaSpot& sp : spots )
                {
                    if( !m_router->Placer() || !m_router->Placer()->CurrentNode( false ) )
                        break;
                    legViaRes = tryLegWithVia( sp.pos );
                    if( legViaRes != 0 )
                    {
                        endSnap = sp.pos;
                        break;
                    }
                    if( m_router->IsPlacingVia() )
                        m_router->ToggleViaPlacement();
                }
            }

            if( legViaRes == 0 )
            {
                ok = false;
                out.message = "Could not place leg+via to " + layerNameOf( *m_board, nextLayerAfterVia )
                              + " near (" + std::to_string( round3( mmFromNm( endSnap.x ) ) ) + ", "
                              + std::to_string( round3( mmFromNm( endSnap.y ) ) ) + ")";
                break;
            }
            else if( legViaRes == 2 )
            {
                if( m_router->Placer() )
                    reached = m_router->Placer()->CurrentEnd();
                else
                    reached = endSnap;

                bool nextIsFinal = ( i + 1 == waypoints.size() - 1 );
                if( nextIsFinal && ( waypoints[i + 1].pos - reached ).EuclideanNorm() <= nmFromMm( 0.15 ) )
                {
                    done = true;
                    break;
                }
                if( !restartFromCommittedVia( reached, nextLayerAfterVia ) )
                {
                    ok = false;
                    out.message = "Committed via on " + layerNameOf( *m_board, nextLayerAfterVia )
                                  + " but could not resume routing";
                    break;
                }
                ++i; // consume the paired layer-switch waypoint
                continue;
            }
            else
            {
                m_router->SwitchLayer( m_iface->GetPNSLayerFromBoardLayer( nextLayerAfterVia ) );
                curLayer = nextLayerAfterVia;
                if( m_router->Placer() )
                    reached = m_router->Placer()->CurrentEnd();
                ++i; // consume the paired layer-switch waypoint
                continue;
            }
        }

        for( const VECTOR2I& q : stepPoints( reached, endSnap ) )
            m_router->Move( q, q == endSnap ? endItem : nullptr );

        done = m_router->FixRoute( endSnap, endItem, last, false );
        if( done )
        {
            reached = endSnap;
            break;
        }

        if( m_router->Placer() )
            reached = m_router->Placer()->CurrentEnd();

        // Allow modest tolerance on intermediate waypoints while keeping tight guidance so
        // reversed-direction / walkaround fallbacks trigger cleanly when a channel pinches.
        int wpTol = last ? ( diffPair ? nmFromMm( 0.50 ) : nmFromMm( 0.08 ) )
                         : ( diffPair ? nmFromMm( 1.00 ) : nmFromMm( 0.60 ) );
        if( ( reached - endSnap ).EuclideanNorm() > wpTol )
        {
            ok = false;
            std::string reason = m_router->FailureReason().ToStdString();
            out.message = reason.empty() ? ( "Blocked reaching waypoint " + std::to_string( i ) ) : reason;
            break;
        }
    }

    bool completed = done;
    if( ok )
    {
        if( !done )
            completed = m_router->Finish();
        m_router->CommitRouting();
    }

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();

    if( !ok && atomic )
    {
        restoreTrackSnapshot( backup );
    }
    else
    {
        m_board->BuildConnectivity();
        resyncWorld();
        m_handles.syncTracksAndVias( *m_board );
    }

    out.success = ok;
    out.completed = completed;
    out.endPos = reached;
    out.endLayer = curLayer;

    std::unordered_set<std::string> shovedSet;
    for( const KIID& id : m_iface->LastAddedIds() )
        out.createdUuids.push_back( id.AsStdString() );
    for( const KIID& id : m_iface->LastRemovedIds() )
    {
        std::string u = id.AsStdString();
        out.removedUuids.push_back( u );
        auto it = uuidToNetBefore.find( u );
        if( it != uuidToNetBefore.end() && it->second > 0 && it->second != netCode )
        {
            if( NETINFO_ITEM* n = m_board->FindNet( it->second ) )
            {
                std::string nn = n->GetNetname().ToStdString();
                if( !shovedSet.count( nn ) )
                {
                    shovedSet.insert( nn );
                    out.shovedNets.push_back( nn );
                }
            }
        }
    }

    return out;
}

bool PnsSession::routeSingleOpenWithFallback( const ResolvedAnchor& from, const ResolvedAnchor& to,
                                              const std::string& modeStr, bool diffPair,
                                              const std::vector<PCB_LAYER_ID>& preferLayers,
                                              double widthMm, double diffPairGapMm,
                                              double viaDiaMm, double viaDrillMm,
                                              PnsExecResult& outExec,
                                              PathfinderResult* outPf )
{
    int targetNet = from.netCode > 0 ? from.netCode : to.netCode;
    int partnerNetCode = 0;
    if( diffPair && targetNet > 0 && m_iface && m_iface->GetRuleResolver() )
    {
        if( NETINFO_ITEM* targetNi = m_board->FindNet( targetNet ) )
        {
            if( PNS::NET_HANDLE coupled = m_iface->GetRuleResolver()->DpCoupledNet( targetNi ) )
                partnerNetCode = m_iface->GetNetCode( coupled );
        }
    }

    int opensBefore = openCountForNet( *m_board, targetNet );
    int partnerOpensBefore = partnerNetCode > 0 ? openCountForNet( *m_board, partnerNetCode ) : 0;
    int totalUnroutedBefore = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );

    const BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    NETINFO_ITEM*                ni = targetNet > 0 ? m_board->FindNet( targetNet ) : nullptr;
    const NETCLASS*              nc = ni ? ni->GetNetClass() : nullptr;

    PathfinderOptions pfOpts;
    pfOpts.preferLayers = preferLayers;
    pfOpts.partnerNetCode = partnerNetCode;
    if( diffPair )
    {
        int wNm = widthMm > 0.0
                          ? nmFromMm( widthMm )
                          : ( nc && nc->GetDiffPairWidth() > 0 ? nc->GetDiffPairWidth()
                                                               : bds.GetCurrentDiffPairWidth() );
        int gNm = diffPairGapMm > 0.0
                          ? nmFromMm( diffPairGapMm )
                          : ( nc && nc->GetDiffPairGap() > 0 ? nc->GetDiffPairGap()
                                                             : bds.GetCurrentDiffPairGap() );
        int vDiaNm = viaDiaMm > 0.0
                             ? nmFromMm( viaDiaMm )
                             : ( nc && nc->GetViaDiameter() > 0 ? nc->GetViaDiameter()
                                                                : bds.GetCurrentViaSize() );
        if( wNm <= 0 )
            wNm = nmFromMm( 0.20 );
        if( gNm <= 0 )
            gNm = nmFromMm( 0.15 );
        if( vDiaNm <= 0 )
            vDiaNm = nmFromMm( 0.45 );
        pfOpts.trackWidthNm = wNm * 2 + gNm;
        pfOpts.viaDiaNm = vDiaNm * 2 + gNm;
    }
    else
    {
        if( widthMm > 0.0 )
            pfOpts.trackWidthNm = nmFromMm( widthMm );
        if( viaDiaMm > 0.0 )
            pfOpts.viaDiaNm = nmFromMm( viaDiaMm );
    }
    if( viaDrillMm > 0.0 )
        pfOpts.viaDrillNm = nmFromMm( viaDrillMm );

    // For diff pairs, plan the A* corridor between the P/N pad midpoints so the
    // channel clears both pads and both traces cleanly.
    ResolvedAnchor pfFrom = from;
    ResolvedAnchor pfTo = to;
    if( diffPair && partnerNetCode > 0 )
    {
        auto findNearestPartnerPos = [&]( const VECTOR2I& refPos, VECTOR2I& outPos ) -> bool {
            double bestDistSq = static_cast<double>( nmFromMm( 5.0 ) ) * static_cast<double>( nmFromMm( 5.0 ) );
            bool   found = false;
            for( FOOTPRINT* fp : m_board->Footprints() )
            {
                for( PAD* pad : fp->Pads() )
                {
                    if( pad->GetNetCode() != partnerNetCode )
                        continue;
                    double dx = static_cast<double>( pad->GetPosition().x - refPos.x );
                    double dy = static_cast<double>( pad->GetPosition().y - refPos.y );
                    double dSq = dx * dx + dy * dy;
                    if( dSq < bestDistSq )
                    {
                        bestDistSq = dSq;
                        outPos = pad->GetPosition();
                        found = true;
                    }
                }
            }
            for( PCB_TRACK* tr : m_board->Tracks() )
            {
                if( tr->GetNetCode() != partnerNetCode )
                    continue;
                VECTOR2I pts[2] = { tr->GetStart(), tr->GetEnd() };
                int      count = ( tr->Type() == PCB_VIA_T ) ? 1 : 2;
                for( int k = 0; k < count; ++k )
                {
                    double dx = static_cast<double>( pts[k].x - refPos.x );
                    double dy = static_cast<double>( pts[k].y - refPos.y );
                    double dSq = dx * dx + dy * dy;
                    if( dSq < bestDistSq )
                    {
                        bestDistSq = dSq;
                        outPos = pts[k];
                        found = true;
                    }
                }
            }
            return found;
        };
        VECTOR2I pStart, pEnd;
        if( findNearestPartnerPos( from.pos, pStart ) )
            pfFrom.pos = VECTOR2I( ( from.pos.x + pStart.x ) / 2, ( from.pos.y + pStart.y ) / 2 );
        if( findNearestPartnerPos( to.pos, pEnd ) )
            pfTo.pos = VECTOR2I( ( to.pos.x + pEnd.x ) / 2, ( to.pos.y + pEnd.y ) / 2 );
    }

    PathfinderResult pf = PnsPathfinder::analyzeAndFindPath( *m_board, *m_router, *m_iface,
                                                             m_handles, pfFrom, pfTo, pfOpts );
    if( outPf )
        *outPf = pf;

    TrackSnapshot snap = takeTrackSnapshot();

    auto checkImproved = [&]() -> bool {
        int opensNow = openCountForNet( *m_board, targetNet );
        int totalNow = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
        if( diffPair && partnerNetCode > 0 )
        {
            int partnerOpensNow = openCountForNet( *m_board, partnerNetCode );
            return ( opensNow < opensBefore ) && ( partnerOpensNow < partnerOpensBefore )
                   && ( totalNow <= totalUnroutedBefore );
        }
        return ( opensNow < opensBefore ) && ( totalNow <= totalUnroutedBefore );
    };

    // Candidate 1: Direct PNS on a shared copper layer (fast & handles direct shove cleanly!)
    PCB_LAYER_ID sharedLayer = UNDEFINED_LAYER;
    for( PCB_LAYER_ID lf : from.layers )
    {
        if( !preferLayers.empty()
            && std::find( preferLayers.begin(), preferLayers.end(), lf ) == preferLayers.end() )
            continue;
        if( std::find( to.layers.begin(), to.layers.end(), lf ) != to.layers.end() )
        {
            sharedLayer = lf;
            break;
        }
    }

    double straightDistMm = mmFromNm( static_cast<int64_t>( std::llround( ( to.pos - from.pos ).EuclideanNorm() ) ) );
    if( sharedLayer != UNDEFINED_LAYER && ( ( pf.freePathFound && pf.viaCount == 0 ) || straightDistMm < 15.0 ) )
    {
        std::vector<RouteWaypoint> directWps = { { to.pos, sharedLayer } };
        PnsExecResult              r = executePnsWaypoints( from.pos, sharedLayer, directWps, targetNet,
                                                            modeStr, diffPair, widthMm, diffPairGapMm,
                                                            viaDiaMm, viaDrillMm, true );
        if( r.success && checkImproved() )
        {
            outExec = std::move( r );
            return true;
        }
        restoreTrackSnapshot( snap );
    }

    // Helper to execute a PathfinderResult waypoint chain forward or reversed
    auto tryChain = [&]( const std::vector<RouteWaypoint>& chain, const std::string& m, bool reverse ) -> bool {
        if( chain.size() < 2 )
            return false;
        std::vector<RouteWaypoint> seq = chain;
        // Anchor exact start/end pads for PNS while preserving pair-midpoint interior waypoints
        seq.front().pos = from.pos;
        seq.back().pos = to.pos;
        if( reverse )
            std::reverse( seq.begin(), seq.end() );

        VECTOR2I                   sPos = seq.front().pos;
        PCB_LAYER_ID               sLayer = seq.front().layer;
        std::vector<RouteWaypoint> rest( seq.begin() + 1, seq.end() );

        PnsExecResult r = executePnsWaypoints( sPos, sLayer, rest, targetNet, m, diffPair,
                                               widthMm, diffPairGapMm, viaDiaMm, viaDrillMm, true );
        if( r.success && checkImproved() )
        {
            outExec = std::move( r );
            return true;
        }
        outExec = std::move( r );
        restoreTrackSnapshot( snap );
        return false;
    };

    // Candidate 2 & 3: Clean A* multi-layer waypoints (requested mode, walkaround, reversed)
    if( pf.freePathFound && pf.waypoints.size() >= 2 )
    {
        if( tryChain( pf.waypoints, modeStr, false ) )
            return true;
        if( modeStr != "walkaround" && tryChain( pf.waypoints, "walkaround", false ) )
            return true;
        if( tryChain( pf.waypoints, modeStr, true ) )
            return true;
        if( modeStr != "walkaround" && tryChain( pf.waypoints, "walkaround", true ) )
            return true;
    }

    // Candidate 4: When min-cut found <= 3 unlocked blocking nets and mode is shove, try PNS shove through!
    if( !pf.freePathFound && modeStr == "shove" && pf.waypoints.size() >= 2 && pf.minCutNets.size() <= 3 )
    {
        if( tryChain( pf.waypoints, "shove", false ) )
            return true;
        if( tryChain( pf.waypoints, "shove", true ) )
            return true;
    }

    // Candidate 5: Direct PNS reversed on shared layer as last quick try
    if( sharedLayer != UNDEFINED_LAYER && straightDistMm < 15.0 )
    {
        std::vector<RouteWaypoint> revWps = { { from.pos, sharedLayer } };
        PnsExecResult              r = executePnsWaypoints( to.pos, sharedLayer, revWps, targetNet,
                                                            modeStr, diffPair, widthMm, diffPairGapMm,
                                                            viaDiaMm, viaDrillMm, true );
        if( r.success && checkImproved() )
        {
            outExec = std::move( r );
            return true;
        }
        restoreTrackSnapshot( snap );
    }

    return false;
}

// ---------------------------------------------------------------------------
// list_checkpoints
// ---------------------------------------------------------------------------

json PnsSession::cmdListCheckpoints( const json& )
{
    ensureLoaded();
    json arr = json::array();
    std::vector<int64_t> ids;
    for( const auto& [id, _] : m_checkpoints )
        ids.push_back( id );
    std::sort( ids.begin(), ids.end() );

    for( int64_t id : ids )
    {
        const Checkpoint& c = m_checkpoints.at( id );
        json              entry{
            { "checkpoint_id", c.id },
            { "track_count", static_cast<int>( c.tracks.size() ) },
            { "unrouted_count", c.unroutedCount }
        };
        if( !c.name.empty() )
            entry["name"] = c.name;
        arr.push_back( std::move( entry ) );
    }
    return json{ { "ok", true }, { "checkpoints", arr } };
}

// ---------------------------------------------------------------------------
// triage
// ---------------------------------------------------------------------------

json PnsSession::cmdTriage( const json& req )
{
    ensureLoaded();

    bool        detailed = req.value( "response_format", std::string( "concise" ) ) == "detailed";
    bool        onlyErrors = req.value( "only_errors", false );
    bool        includePolishHints = req.value( "include_polish_hints", true );
    std::string netFilter = req.value( "net_filter", std::string() );
    int         limit = std::clamp( req.value( "limit", 15 ), 1, 100 );
    int         offset = std::max( 0, req.value( "offset", 0 ) );

    m_board->BuildConnectivity();
    m_handles.syncTracksAndVias( *m_board );
    m_handles.refreshOpens( *m_board );

    DrcRunSummary drc = runDrcInternal( !onlyErrors, true );

    // Filter opens
    std::vector<const OpenRecord*> filteredOpens;
    for( const OpenRecord& o : m_handles.opens() )
    {
        if( !netFilter.empty() && o.netName.find( netFilter ) == std::string::npos )
            continue;
        filteredOpens.push_back( &o );
    }

    json opensOut = json::array();
    int  openEnd = std::min( static_cast<int>( filteredOpens.size() ), offset + limit );
    for( int i = offset; i < openEnd; ++i )
        opensOut.push_back( serializeOpen( *m_board, *filteredOpens[i], detailed ) );

    // Group & filter DRC records
    std::map<std::string, int>     drcCountsByType;
    std::vector<const DrcRecord*>  filteredDrcs;
    for( const DrcRecord& r : m_handles.drcs() )
    {
        drcCountsByType[r.type]++;
        if( !netFilter.empty() )
        {
            bool matchNet = false;
            for( const std::string& n : r.nets )
                if( n.find( netFilter ) != std::string::npos )
                    matchNet = true;
            if( !matchNet )
                continue;
        }
        filteredDrcs.push_back( &r );
    }

    json drcsOut = json::array();
    int  drcEnd = std::min( static_cast<int>( filteredDrcs.size() ), offset + limit );
    for( int i = offset; i < drcEnd; ++i )
    {
        const DrcRecord& r = *filteredDrcs[i];
        json             entry{
            { "drc_id", r.id },
            { "type", r.type },
            { "severity", r.severity },
            { "pos_mm", { round3( mmFromNm( r.pos.x ) ), round3( mmFromNm( r.pos.y ) ) } },
            { "layer", r.layerName },
            { "handles", r.itemHandles },
            { "nets", r.nets }
        };
        if( detailed )
            entry["description"] = r.description;
        else if( r.description.size() <= 110 )
            entry["description"] = r.description;
        else
            entry["description"] = r.description.substr( 0, 107 ) + "...";
        drcsOut.push_back( std::move( entry ) );
    }

    json result{
        { "ok", true },
        { "summary", {
            { "unrouted_count", static_cast<int>( m_handles.opens().size() ) },
            { "drc_errors", drc.errorCount },
            { "drc_warnings", drc.warningCount },
            { "track_count", static_cast<int>( m_board->Tracks().size() ) },
            { "copper_layers", m_board->GetCopperLayerCount() },
            { "drc_by_type", drcCountsByType }
        } },
        { "opens", opensOut },
        { "opens_total", static_cast<int>( filteredOpens.size() ) },
        { "opens_has_more", openEnd < static_cast<int>( filteredOpens.size() ) },
        { "drc_issues", drcsOut },
        { "drc_total", static_cast<int>( filteredDrcs.size() ) },
        { "drc_has_more", drcEnd < static_cast<int>( filteredDrcs.size() ) }
    };

    if( openEnd < static_cast<int>( filteredOpens.size() ) || drcEnd < static_cast<int>( filteredDrcs.size() ) )
    {
        result["pagination_hint"] = "More items available. Pass offset=" + std::to_string( offset + limit )
                                    + " or filter by net_filter.";
    }

    // Polish hints: unfilled copper zones, skewed diff pairs, high-via-count nets
    if( includePolishHints )
    {
        int unfilledZones = 0;
        for( ZONE* z : m_board->Zones() )
        {
            if( !z->GetIsRuleArea() && !z->IsFilled() )
                ++unfilledZones;
        }

        // Compute per-net lengths & via counts
        struct NetMetric
        {
            std::string name;
            double      lenMm = 0.0;
            int         vias = 0;
        };
        std::map<std::string, NetMetric> netMetrics;
        for( PCB_TRACK* tr : m_board->Tracks() )
        {
            if( tr->GetNetCode() <= 0 )
                continue;
            std::string nn = tr->GetNetname().ToStdString();
            auto&       nm = netMetrics[nn];
            nm.name = nn;
            if( tr->Type() == PCB_VIA_T )
                nm.vias++;
            else
                nm.lenMm += mmFromNm( static_cast<int64_t>( std::llround( tr->GetLength() ) ) );
        }

        // Sort & cap polish hint lists so concise triage stays compact even on 1000-net boards
        std::vector<std::tuple<double, std::string, std::string, double, double>> skewedList;
        std::unordered_set<std::string> visitedPair;
        for( const auto& [nn, m] : netMetrics )
        {
            if( visitedPair.count( nn ) )
                continue;
            std::string partner = m_handles.findCoupledDiffPairNet( *m_board, nn );
            if( partner.empty() )
                continue;
            visitedPair.insert( nn );
            visitedPair.insert( partner );

            auto pit = netMetrics.find( partner );
            if( pit == netMetrics.end() )
                continue;
            double skew = std::abs( m.lenMm - pit->second.lenMm );
            if( skew >= 0.20 && m.lenMm > 0.0 && pit->second.lenMm > 0.0 )
                skewedList.emplace_back( skew, nn, partner, m.lenMm, pit->second.lenMm );
        }
        std::sort( skewedList.begin(), skewedList.end(),
                   []( const auto& a, const auto& b ) { return std::get<0>( a ) > std::get<0>( b ); } );
        json skewedPairs = json::array();
        for( size_t i = 0; i < std::min<size_t>( skewedList.size(), 10 ); ++i )
        {
            const auto& [sk, n1, n2, l1, l2] = skewedList[i];
            skewedPairs.push_back( {
                { "nets", { n1, n2 } },
                { "lengths_mm", { round3( l1 ), round3( l2 ) } },
                { "skew_mm", round3( sk ) }
            } );
        }

        std::vector<std::tuple<int, std::string, double>> highViaList;
        for( const auto& [nn, m] : netMetrics )
        {
            if( m.vias >= 4 )
                highViaList.emplace_back( m.vias, nn, m.lenMm );
        }
        std::sort( highViaList.begin(), highViaList.end(),
                   []( const auto& a, const auto& b ) { return std::get<0>( a ) > std::get<0>( b ); } );
        json highViaNets = json::array();
        for( size_t i = 0; i < std::min<size_t>( highViaList.size(), 10 ); ++i )
        {
            const auto& [vc, nn, lm] = highViaList[i];
            highViaNets.push_back( { { "net", nn }, { "vias", vc }, { "length_mm", round3( lm ) } } );
        }

        // Soldering / DFM polish hints: oversized outer-layer track entries into narrow SMD pads
        // and vias crowding non-thermal SMD pads (solder wicking / cold-joint / tombstoning risk).
        struct OversizedPadEntry
        {
            double                   ratio = 0.0;
            double                   overhangMm = 0.0;
            std::string              padLabel;
            std::string              ref;
            std::string              pin;
            std::string              net;
            std::string              layer;
            double                   padWidthMm = 0.0;
            double                   trackWidthMm = 0.0;
            VECTOR2I                 pos{ 0, 0 };
            std::vector<std::string> handles;
        };
        struct ViaNearSmdPad
        {
            double      drillGapMm = 0.0;
            double      copperGapMm = 0.0;
            std::string padLabel;
            std::string ref;
            std::string pin;
            std::string net;
            std::string layer;
            std::string viaHandle;
            double      padWidthMm = 0.0;
            double      viaDiameterMm = 0.0;
            double      viaDrillMm = 0.0;
            VECTOR2I    pos{ 0, 0 };
        };

        std::vector<PCB_TRACK*> outerTracks;
        std::vector<PCB_VIA*>   allVias;
        std::vector<ZONE*>      fullZones;
        for( PCB_TRACK* tr : m_board->Tracks() )
        {
            if( tr->Type() == PCB_VIA_T )
            {
                allVias.push_back( static_cast<PCB_VIA*>( tr ) );
            }
            else if( tr->Type() == PCB_TRACE_T
                     && ( tr->GetLayer() == F_Cu || tr->GetLayer() == B_Cu )
                     && tr->GetNetCode() > 0 )
            {
                outerTracks.push_back( tr );
            }
        }
        for( ZONE* z : m_board->Zones() )
        {
            if( z->GetIsRuleArea() || z->GetNetCode() <= 0 )
                continue;
            if( z->GetPadConnection() != ZONE_CONNECTION::FULL )
                continue;
            if( z->IsOnLayer( F_Cu ) || z->IsOnLayer( B_Cu ) )
                fullZones.push_back( z );
        }

        std::vector<OversizedPadEntry> oversizedList;
        std::vector<ViaNearSmdPad>     nearViaList;
        const int                      nearViaSearchPadNm = nmFromMm( 0.25 );

        for( FOOTPRINT* fp : m_board->Footprints() )
        {
            if( fp->IsDNP() )
                continue;
            std::string ref = fp->GetReference().ToStdString();
            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetAttribute() != PAD_ATTRIB::SMD )
                    continue;
                PCB_LAYER_ID padLayer = pad->IsOnLayer( F_Cu )
                                                ? F_Cu
                                                : ( pad->IsOnLayer( B_Cu ) ? B_Cu : UNDEFINED_LAYER );
                if( padLayer == UNDEFINED_LAYER )
                    continue;

                std::shared_ptr<SHAPE> padShape;
                double                 wMm = 0.0;
                double                 hMm = 0.0;
                if( pad->GetShape( padLayer ) == PAD_SHAPE::CUSTOM )
                {
                    padShape = pad->GetEffectiveShape( padLayer );
                    BOX2I sb = padShape ? padShape->BBox() : pad->GetBoundingBox();
                    wMm = mmFromNm( sb.GetWidth() );
                    hMm = mmFromNm( sb.GetHeight() );
                }
                else
                {
                    VECTOR2I sz = pad->GetSize( padLayer );
                    wMm = mmFromNm( sz.x );
                    hMm = mmFromNm( sz.y );
                }
                double padMinMm = std::min( wMm, hMm );
                if( padMinMm <= 0.0 )
                    continue;
                // Exclude exposed thermal pads (min dim >= 1.5 mm and area >= 4 mm^2).
                if( padMinMm >= 1.5 && ( wMm * hMm ) >= 4.0 )
                    continue;

                int         padNc = pad->GetNetCode();
                std::string padNet = pad->GetNetname().ToStdString();
                if( !netFilter.empty() && padNet.find( netFilter ) == std::string::npos )
                    continue;

                std::string padNum = pad->GetNumber().ToStdString();
                std::string padLabel = ref + "." + padNum;
                std::string layerName = layerNameOf( *m_board, padLayer );
                BOX2I       padBox = pad->GetBoundingBox();
                VECTOR2I    padPos = pad->GetPosition();

                // 1. Oversized outer-layer track entry on small/fine-pitch SMD pads (< 1.2 mm),
                //    skipping pads already flooded solid by a same-net full-connect zone.
                bool solidZoneCovered = false;
                if( padNc > 0 && padMinMm < 1.2 )
                {
                    for( ZONE* z : fullZones )
                    {
                        if( z->GetNetCode() == padNc && z->IsOnLayer( padLayer )
                            && z->HitTestFilledArea( padLayer, padPos ) )
                        {
                            solidZoneCovered = true;
                            break;
                        }
                    }
                }
                if( padNc > 0 && padMinMm < 1.2 && !solidZoneCovered )
                {
                    double                   worstTwMm = 0.0;
                    std::vector<std::string> hitHandles;
                    for( PCB_TRACK* tr : outerTracks )
                    {
                        if( tr->GetNetCode() != padNc || tr->GetLayer() != padLayer )
                            continue;
                        double twMm = mmFromNm( tr->GetWidth() );
                        if( twMm <= padMinMm * 1.15 || ( twMm - padMinMm ) < 0.08 )
                            continue;
                        int      halfW = tr->GetWidth() / 2;
                        VECTOR2I s = tr->GetStart();
                        VECTOR2I e = tr->GetEnd();
                        if( std::max( s.x, e.x ) + halfW < padBox.GetLeft()
                            || std::min( s.x, e.x ) - halfW > padBox.GetRight()
                            || std::max( s.y, e.y ) + halfW < padBox.GetTop()
                            || std::min( s.y, e.y ) - halfW > padBox.GetBottom() )
                            continue;
                        if( !padShape )
                            padShape = pad->GetEffectiveShape( padLayer );
                        if( !padShape )
                            continue;
                        if( padShape->Collide( SEG( s, e ), halfW ) )
                        {
                            if( twMm > worstTwMm )
                                worstTwMm = twMm;
                            std::string h = m_handles.handleForItem( tr );
                            if( !h.empty() && hitHandles.size() < 4 )
                                hitHandles.push_back( h );
                        }
                    }
                    if( worstTwMm > 0.0 )
                    {
                        oversizedList.push_back( OversizedPadEntry{
                            worstTwMm / padMinMm,
                            worstTwMm - padMinMm,
                            padLabel,
                            ref,
                            padNum,
                            padNet,
                            layerName,
                            padMinMm,
                            worstTwMm,
                            pad->GetPosition(),
                            std::move( hitHandles )
                        } );
                    }
                }

                // 2. Non-thermal SMD pad crowded by a nearby via (copper touching or drill < 0.15 mm).
                for( PCB_VIA* via : allVias )
                {
                    if( !via->IsOnLayer( padLayer ) )
                        continue;
                    VECTOR2I vPos = via->GetPosition();
                    int      vDia = via->GetWidth( padLayer );
                    int      vDrill = via->GetDrillValue();
                    int      vOuterR = vDia / 2;
                    int      vDrillR = vDrill / 2;
                    if( vPos.x + vOuterR + nearViaSearchPadNm < padBox.GetLeft()
                        || vPos.x - vOuterR - nearViaSearchPadNm > padBox.GetRight()
                        || vPos.y + vOuterR + nearViaSearchPadNm < padBox.GetTop()
                        || vPos.y - vOuterR - nearViaSearchPadNm > padBox.GetBottom() )
                        continue;
                    if( !padShape )
                        padShape = pad->GetEffectiveShape( padLayer );
                    if( !padShape )
                        continue;
                    int    centerDistNm = padShape->Distance( vPos );
                    double drillGapMm = mmFromNm( centerDistNm - vDrillR );
                    double copperGapMm = mmFromNm( centerDistNm - vOuterR );
                    // Ignore true via-in-pad (drill <= 0) since DRC/audit already flags that as an error.
                    if( drillGapMm <= 0.005 )
                        continue;
                    if( copperGapMm < 0.0 || drillGapMm < 0.15 )
                    {
                        nearViaList.push_back( ViaNearSmdPad{
                            drillGapMm,
                            copperGapMm,
                            padLabel,
                            ref,
                            padNum,
                            padNet.empty() ? via->GetNetname().ToStdString() : padNet,
                            layerName,
                            m_handles.handleForItem( via ),
                            padMinMm,
                            mmFromNm( vDia ),
                            mmFromNm( vDrill ),
                            vPos
                        } );
                    }
                }
            }
        }

        std::sort( oversizedList.begin(), oversizedList.end(),
                   []( const OversizedPadEntry& a, const OversizedPadEntry& b ) {
                       if( a.ratio != b.ratio )
                           return a.ratio > b.ratio;
                       return a.overhangMm > b.overhangMm;
                   } );
        json oversizedEntries = json::array();
        for( size_t i = 0; i < std::min<size_t>( oversizedList.size(), 15 ); ++i )
        {
            const auto& e = oversizedList[i];
            oversizedEntries.push_back( {
                { "pad", e.padLabel },
                { "ref", e.ref },
                { "pin", e.pin },
                { "net", e.net },
                { "layer", e.layer },
                { "pad_width_mm", round3( e.padWidthMm ) },
                { "track_width_mm", round3( e.trackWidthMm ) },
                { "overhang_mm", round3( e.overhangMm ) },
                { "handles", e.handles },
                { "pos_mm", { round3( mmFromNm( e.pos.x ) ), round3( mmFromNm( e.pos.y ) ) } }
            } );
        }

        std::sort( nearViaList.begin(), nearViaList.end(),
                   []( const ViaNearSmdPad& a, const ViaNearSmdPad& b ) {
                       if( a.copperGapMm != b.copperGapMm )
                           return a.copperGapMm < b.copperGapMm;
                       return a.drillGapMm < b.drillGapMm;
                   } );
        json viaNearSmdEntries = json::array();
        for( size_t i = 0; i < std::min<size_t>( nearViaList.size(), 15 ); ++i )
        {
            const auto& e = nearViaList[i];
            viaNearSmdEntries.push_back( {
                { "pad", e.padLabel },
                { "ref", e.ref },
                { "pin", e.pin },
                { "net", e.net },
                { "layer", e.layer },
                { "via_handle", e.viaHandle },
                { "pad_width_mm", round3( e.padWidthMm ) },
                { "drill_gap_mm", round3( e.drillGapMm ) },
                { "copper_gap_mm", round3( e.copperGapMm ) },
                { "via_diameter_mm", round3( e.viaDiameterMm ) },
                { "via_drill_mm", round3( e.viaDrillMm ) },
                { "pos_mm", { round3( mmFromNm( e.pos.x ) ), round3( mmFromNm( e.pos.y ) ) } }
            } );
        }

        result["polish_hints"] = {
            { "unfilled_zones", unfilledZones },
            { "zones_need_refill", m_zonesStale },
            { "skewed_diff_pairs", skewedPairs },
            { "skewed_diff_pairs_total", static_cast<int>( skewedList.size() ) },
            { "high_via_nets", highViaNets },
            { "high_via_nets_total", static_cast<int>( highViaList.size() ) },
            { "oversized_pad_entries", oversizedEntries },
            { "oversized_pad_entries_total", static_cast<int>( oversizedList.size() ) },
            { "via_near_smd_pad", viaNearSmdEntries },
            { "via_near_smd_pad_total", static_cast<int>( nearViaList.size() ) }
        };
    }

    return result;
}

// ---------------------------------------------------------------------------
// inspect
// ---------------------------------------------------------------------------

json PnsSession::cmdInspect( const json& req )
{
    ensureLoaded();

    m_handles.syncTracksAndVias( *m_board );
    if( m_handles.opens().empty() && m_board->GetConnectivity()->GetUnconnectedCount( false ) > 0 )
        m_handles.refreshOpens( *m_board );

    bool                      detailed = req.value( "response_format", std::string( "concise" ) ) == "detailed";
    bool                      renderImg = req.value( "render_image", false );
    int                       widthPx = req.value( "width_px", 900 );
    int                       maxItems = std::clamp( req.value( "max_items", 35 ), 5, 200 );
    double                    paddingMm = req.value( "padding_mm", 0.0 );
    std::vector<PCB_LAYER_ID> layerFilter = req.contains( "layer_filter" )
                                                    ? parseLayerList( *m_board, req["layer_filter"] )
                                                    : std::vector<PCB_LAYER_ID>{};

    RenderViewOptions renderOpts;
    renderOpts.widthPx = widthPx;
    renderOpts.layerFilter = layerFilter;

    BOX2I focusBox;
    json  out{ { "ok", true } };

    auto collectLocalContext = [&]( const BOX2I& box, int excludeNetCode ) -> json {
        json tracksArr = json::array();
        json viasArr = json::array();
        json padsArr = json::array();
        int  totalTracks = 0, totalVias = 0, totalPads = 0;

        for( PCB_TRACK* tr : m_board->Tracks() )
        {
            if( !tr->GetBoundingBox().Intersects( box ) )
                continue;
            if( tr->Type() == PCB_VIA_T )
            {
                ++totalVias;
                if( static_cast<int>( viasArr.size() ) < maxItems )
                {
                    PCB_VIA* v = static_cast<PCB_VIA*>( tr );
                    viasArr.push_back( {
                        { "handle", m_handles.handleForItem( v ) },
                        { "net", v->GetNetname().ToStdString() },
                        { "pos_mm", { round3( mmFromNm( v->GetPosition().x ) ),
                                      round3( mmFromNm( v->GetPosition().y ) ) } },
                        { "locked", v->IsLocked() }
                    } );
                }
            }
            else
            {
                if( !layerFilter.empty()
                    && std::find( layerFilter.begin(), layerFilter.end(), tr->GetLayer() ) == layerFilter.end() )
                    continue;
                ++totalTracks;
                if( static_cast<int>( tracksArr.size() ) < maxItems )
                {
                    json entry{
                        { "handle", m_handles.handleForItem( tr ) },
                        { "net", tr->GetNetname().ToStdString() },
                        { "layer", layerNameOf( *m_board, tr->GetLayer() ) },
                        { "from_mm", { round3( mmFromNm( tr->GetStart().x ) ), round3( mmFromNm( tr->GetStart().y ) ) } },
                        { "to_mm", { round3( mmFromNm( tr->GetEnd().x ) ), round3( mmFromNm( tr->GetEnd().y ) ) } },
                        { "locked", tr->IsLocked() }
                    };
                    if( detailed )
                        entry["width_mm"] = round3( mmFromNm( tr->GetWidth() ) );
                    tracksArr.push_back( std::move( entry ) );
                }
            }
        }

        for( FOOTPRINT* fp : m_board->Footprints() )
        {
            if( !fp->GetBoundingBox( false ).Intersects( box ) )
                continue;
            std::string ref = fp->GetReference().ToStdString();
            for( PAD* pad : fp->Pads() )
            {
                if( !pad->GetBoundingBox().Intersects( box ) )
                    continue;
                if( excludeNetCode > 0 && pad->GetNetCode() == 0 )
                    continue;
                ++totalPads;
                if( static_cast<int>( padsArr.size() ) < maxItems )
                {
                    padsArr.push_back( {
                        { "pad", ref + "." + pad->GetNumber().ToStdString() },
                        { "net", pad->GetNetname().ToStdString() },
                        { "pos_mm", { round3( mmFromNm( pad->GetPosition().x ) ),
                                      round3( mmFromNm( pad->GetPosition().y ) ) } }
                    } );
                }
            }
        }

        json ctx{
            { "tracks", tracksArr },
            { "tracks_total", totalTracks },
            { "vias", viasArr },
            { "vias_total", totalVias },
            { "pads", padsArr },
            { "pads_total", totalPads }
        };
        if( totalTracks > maxItems || totalVias > maxItems || totalPads > maxItems )
            ctx["truncated_hint"] = "Local items capped at max_items=" + std::to_string( maxItems )
                                    + ". Narrow bbox_mm or add layer_filter for full detail.";
        return ctx;
    };

    if( req.contains( "open_id" ) && req["open_id"].is_string() )
    {
        std::string       oid = req["open_id"].get<std::string>();
        const OpenRecord* open = m_handles.findOpen( oid );
        if( !open )
        {
            m_handles.refreshOpens( *m_board );
            open = m_handles.findOpen( oid );
        }
        if( !open )
            throw std::runtime_error( "Open connection not found: '" + oid
                                      + "'. Run triage first to get current OPEN_i handles." );

        out["kind"] = "open";
        out["open"] = serializeOpen( *m_board, *open, true );

        // Run A* + min-cut bottleneck analysis!
        PathfinderOptions pfOpts;
        pfOpts.preferLayers = layerFilter;
        pfOpts.paddingMm = paddingMm;
        PathfinderResult pf = PnsPathfinder::analyzeAndFindPath( *m_board, *m_router, *m_iface,
                                                                 m_handles, open->from, open->to, pfOpts );

        json blockersArr = json::array();
        for( const BlockerInfo& b : pf.blockers )
        {
            blockersArr.push_back( serializeBlocker( b, detailed ) );
            renderOpts.blockerHandles.insert( b.handle );
        }

        // Scan legal via landing spots near both endpoints (especially useful for single-layer SMD pads)
        std::vector<ViaSpot> fromSpots = PnsPathfinder::findViaSpots( *m_board, *m_router, *m_iface,
                                                                      open->from.pos, open->netCode,
                                                                      0, 0, 3.5, 4 );
        std::vector<ViaSpot> toSpots = PnsPathfinder::findViaSpots( *m_board, *m_router, *m_iface,
                                                                    open->to.pos, open->netCode,
                                                                    0, 0, 3.5, 4 );

        auto serializeSpots = []( const std::vector<ViaSpot>& spots ) {
            json arr = json::array();
            for( const ViaSpot& sp : spots )
            {
                arr.push_back( {
                    { "pos_mm", { round3( mmFromNm( sp.pos.x ) ), round3( mmFromNm( sp.pos.y ) ) } },
                    { "dist_mm", round3( sp.distMm ) }
                } );
            }
            return arr;
        };

        out["analysis"] = {
            { "free_path_found", pf.freePathFound },
            { "min_cut_found", pf.found && !pf.freePathFound },
            { "min_cut_nets", pf.minCutNets },
            { "blockers", blockersArr },
            { "estimated_vias", pf.viaCount },
            { "estimated_length_mm", round3( pf.pathLengthMm ) },
            { "note", pf.note },
            { "via_spots_near_from", serializeSpots( fromSpots ) },
            { "via_spots_near_to", serializeSpots( toSpots ) }
        };
        if( detailed || pf.freePathFound )
            out["analysis"]["proposed_waypoints_mm"] = serializeWaypoints( *m_board, pf.waypoints );

        // Actionable recommendation (avoid recommending full-net ripup of large power/ground nets)
        std::vector<std::string> swappableNets;
        std::vector<std::string> largeNetHandles;
        std::unordered_set<std::string> seenSwap;
        for( const BlockerInfo& b : pf.blockers )
        {
            if( b.netSegmentCount >= 35 )
                largeNetHandles.push_back( b.handle );
            else if( !b.net.empty() && !seenSwap.count( b.net ) )
            {
                seenSwap.insert( b.net );
                swappableNets.push_back( b.net );
            }
        }

        if( pf.freePathFound )
        {
            out["recommendation"] = "Clear channel exists. Call pcb_pns_route with open_id=\"" + oid + "\".";
        }
        else if( !swappableNets.empty() )
        {
            std::string netList;
            for( size_t i = 0; i < swappableNets.size(); ++i )
            {
                if( i > 0 )
                    netList += ", ";
                netList += "\"" + swappableNets[i] + "\"";
            }
            out["recommendation"] = "Channel blocked by [" + netList
                                    + "]. Try pcb_pns_route with open_id=\"" + oid
                                    + "\" and displace_nets=[" + netList + "] (atomic swap-route).";
        }
        else if( !largeNetHandles.empty() )
        {
            out["recommendation"] = "Blocked by a high-fanout net (e.g. power/GND). Prefer displace_items=[\""
                                    + largeNetHandles.front() + "\"] or drag that local segment instead of ripping up the whole net.";
        }
        else
        {
            out["recommendation"] = "Tightly boxed in by fixed pads/locked copper. Inspect image and try routing via one of via_spots_near_from/to or ripping nearby unlocked tracks.";
        }

        // Compute tight focus box around the open + proposed path
        int padNm = nmFromMm( paddingMm > 0.0 ? paddingMm : std::clamp( open->distanceMm * 0.35 + 3.0, 3.5, 10.0 ) );
        int x0 = std::min( open->from.pos.x, open->to.pos.x );
        int x1 = std::max( open->from.pos.x, open->to.pos.x );
        int y0 = std::min( open->from.pos.y, open->to.pos.y );
        int y1 = std::max( open->from.pos.y, open->to.pos.y );
        for( const RouteWaypoint& wp : pf.waypoints )
        {
            x0 = std::min( x0, wp.pos.x );
            x1 = std::max( x1, wp.pos.x );
            y0 = std::min( y0, wp.pos.y );
            y1 = std::max( y1, wp.pos.y );
        }
        focusBox = BOX2I( VECTOR2I( x0 - padNm, y0 - padNm ),
                          VECTOR2I( ( x1 - x0 ) + 2 * padNm, ( y1 - y0 ) + 2 * padNm ) );

        if( detailed )
            out["local_items"] = collectLocalContext( focusBox, open->netCode );

        renderOpts.title = oid + " | " + open->netName + " (" + open->from.label + " -> " + open->to.label + ")";
        renderOpts.targetNetCodes.insert( open->netCode );
        renderOpts.hasRatsnestEdge = true;
        renderOpts.ratsnestFrom = open->from.pos;
        renderOpts.ratsnestTo = open->to.pos;
        renderOpts.ratsnestFromLabel = open->from.label;
        renderOpts.ratsnestToLabel = open->to.label;
        renderOpts.proposedPath = pf.waypoints;
        for( const ViaSpot& sp : fromSpots )
            renderOpts.viaSpots.push_back( sp );
        if( renderOpts.viaSpots.size() < 4 )
        {
            for( const ViaSpot& sp : toSpots )
                if( renderOpts.viaSpots.size() < 5 )
                    renderOpts.viaSpots.push_back( sp );
        }
    }
    else if( req.contains( "drc_id" ) && req["drc_id"].is_string() )
    {
        std::string      did = req["drc_id"].get<std::string>();
        const DrcRecord* rec = m_handles.findDrc( did );
        if( !rec )
        {
            runDrcInternal( true, true );
            rec = m_handles.findDrc( did );
        }
        if( !rec )
            throw std::runtime_error( "DRC issue not found: '" + did
                                      + "'. Run triage first to get current DRC_i handles." );

        out["kind"] = "drc";
        out["drc"] = {
            { "drc_id", rec->id },
            { "type", rec->type },
            { "severity", rec->severity },
            { "description", rec->description },
            { "pos_mm", { round3( mmFromNm( rec->pos.x ) ), round3( mmFromNm( rec->pos.y ) ) } },
            { "layer", rec->layerName },
            { "handles", rec->itemHandles },
            { "nets", rec->nets }
        };

        // Detailed info on each involved handle
        json involved = json::array();
        for( const std::string& h : rec->itemHandles )
        {
            renderOpts.focusHandles.insert( h );
            if( PCB_TRACK* tr = m_handles.findTrackOrViaByHandle( *m_board, h ) )
            {
                if( tr->Type() == PCB_VIA_T )
                {
                    PCB_VIA* v = static_cast<PCB_VIA*>( tr );
                    involved.push_back( {
                        { "handle", h },
                        { "kind", "via" },
                        { "net", v->GetNetname().ToStdString() },
                        { "pos_mm", { round3( mmFromNm( v->GetPosition().x ) ), round3( mmFromNm( v->GetPosition().y ) ) } },
                        { "diameter_mm", round3( mmFromNm( v->GetWidth( F_Cu ) ) ) },
                        { "drill_mm", round3( mmFromNm( v->GetDrillValue() ) ) },
                        { "locked", v->IsLocked() }
                    } );
                }
                else
                {
                    involved.push_back( {
                        { "handle", h },
                        { "kind", tr->Type() == PCB_ARC_T ? "arc" : "segment" },
                        { "net", tr->GetNetname().ToStdString() },
                        { "layer", layerNameOf( *m_board, tr->GetLayer() ) },
                        { "from_mm", { round3( mmFromNm( tr->GetStart().x ) ), round3( mmFromNm( tr->GetStart().y ) ) } },
                        { "to_mm", { round3( mmFromNm( tr->GetEnd().x ) ), round3( mmFromNm( tr->GetEnd().y ) ) } },
                        { "width_mm", round3( mmFromNm( tr->GetWidth() ) ) },
                        { "locked", tr->IsLocked() }
                    } );
                }
            }
            else if( PAD* pad = m_handles.findPadByRefPin( *m_board, h, &rec->pos ) )
            {
                involved.push_back( {
                    { "handle", h },
                    { "kind", "pad" },
                    { "net", pad->GetNetname().ToStdString() },
                    { "pos_mm", { round3( mmFromNm( pad->GetPosition().x ) ), round3( mmFromNm( pad->GetPosition().y ) ) } }
                } );
            }
        }
        out["involved_items"] = involved;

        int padNm = nmFromMm( paddingMm > 0.0 ? paddingMm : 4.0 );
        focusBox = BOX2I( VECTOR2I( rec->pos.x - padNm, rec->pos.y - padNm ),
                          VECTOR2I( 2 * padNm, 2 * padNm ) );
        out["local_items"] = collectLocalContext( focusBox, 0 );

        renderOpts.title = did + " | " + rec->type + " (" + rec->severity + ")";
        renderOpts.hasMarker = true;
        renderOpts.markerPos = rec->pos;
        renderOpts.markerLabel = did;
        for( const std::string& nn : rec->nets )
            if( NETINFO_ITEM* n = m_board->FindNet( wxString::FromUTF8( nn ) ) )
                renderOpts.targetNetCodes.insert( n->GetNetCode() );
    }
    else if( req.contains( "net" ) && req["net"].is_string() )
    {
        std::string   netName = req["net"].get<std::string>();
        NETINFO_ITEM* net = m_board->FindNet( wxString::FromUTF8( netName ) );
        if( !net )
            throw std::runtime_error( "Unknown net: '" + netName + "'" );

        int    netCode = net->GetNetCode();
        double lenMm = 0.0;
        int    segs = 0, vias = 0;
        std::map<std::string, double> byLayer;
        json   handlesArr = json::array();
        bool   hasBox = false;

        auto expandBox = [&]( const BOX2I& b ) {
            if( !hasBox )
            {
                focusBox = b;
                hasBox = true;
            }
            else
            {
                focusBox.Merge( b );
            }
        };

        for( PCB_TRACK* tr : m_board->Tracks() )
        {
            if( tr->GetNetCode() != netCode )
                continue;
            expandBox( tr->GetBoundingBox() );
            std::string h = m_handles.handleForItem( tr );
            if( tr->Type() == PCB_VIA_T )
            {
                ++vias;
                if( static_cast<int>( handlesArr.size() ) < maxItems )
                {
                    handlesArr.push_back( {
                        { "handle", h }, { "kind", "via" },
                        { "pos_mm", { round3( mmFromNm( tr->GetPosition().x ) ), round3( mmFromNm( tr->GetPosition().y ) ) } },
                        { "locked", tr->IsLocked() }
                    } );
                }
            }
            else
            {
                ++segs;
                double l = mmFromNm( static_cast<int64_t>( std::llround( tr->GetLength() ) ) );
                lenMm += l;
                std::string ln = layerNameOf( *m_board, tr->GetLayer() );
                byLayer[ln] += l;
                if( static_cast<int>( handlesArr.size() ) < maxItems )
                {
                    handlesArr.push_back( {
                        { "handle", h }, { "kind", tr->Type() == PCB_ARC_T ? "arc" : "segment" },
                        { "layer", ln },
                        { "from_mm", { round3( mmFromNm( tr->GetStart().x ) ), round3( mmFromNm( tr->GetStart().y ) ) } },
                        { "to_mm", { round3( mmFromNm( tr->GetEnd().x ) ), round3( mmFromNm( tr->GetEnd().y ) ) } },
                        { "length_mm", round3( l ) },
                        { "locked", tr->IsLocked() }
                    } );
                }
            }
        }

        json padsArr = json::array();
        for( FOOTPRINT* fp : m_board->Footprints() )
        {
            std::string ref = fp->GetReference().ToStdString();
            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetNetCode() != netCode )
                    continue;
                expandBox( pad->GetBoundingBox() );
                padsArr.push_back( {
                    { "pad", ref + "." + pad->GetNumber().ToStdString() },
                    { "pos_mm", { round3( mmFromNm( pad->GetPosition().x ) ), round3( mmFromNm( pad->GetPosition().y ) ) } }
                } );
            }
        }

        // Check coupled diff pair partner
        std::string partner = m_handles.findCoupledDiffPairNet( *m_board, netName );
        json        dpInfo = nullptr;
        if( !partner.empty() )
        {
            if( NETINFO_ITEM* pn = m_board->FindNet( wxString::FromUTF8( partner ) ) )
            {
                double pLen = 0.0;
                for( PCB_TRACK* tr : m_board->Tracks() )
                    if( tr->GetNetCode() == pn->GetNetCode() && tr->Type() != PCB_VIA_T )
                        pLen += mmFromNm( static_cast<int64_t>( std::llround( tr->GetLength() ) ) );
                dpInfo = {
                    { "partner_net", partner },
                    { "partner_length_mm", round3( pLen ) },
                    { "skew_mm", round3( lenMm - pLen ) },
                    { "abs_skew_mm", round3( std::abs( lenMm - pLen ) ) }
                };
            }
        }

        json netOpens = json::array();
        for( const OpenRecord& o : m_handles.opens() )
            if( o.netCode == netCode )
                netOpens.push_back( serializeOpen( *m_board, o, detailed ) );

        auto nc = net->GetNetClass();
        out["kind"] = "net";
        out["net"] = netName;
        out["netclass"] = nc ? nc->GetName().ToStdString() : "";
        out["length_mm"] = round3( lenMm );
        out["length_by_layer_mm"] = byLayer;
        out["segments"] = segs;
        out["vias"] = vias;
        out["open_count"] = static_cast<int>( netOpens.size() );
        out["opens"] = netOpens;
        out["pads"] = padsArr;
        out["items"] = handlesArr;
        if( !dpInfo.is_null() )
            out["diff_pair"] = dpInfo;
        if( nc )
        {
            out["rules"] = {
                { "track_width_mm", round3( mmFromNm( nc->GetTrackWidth() ) ) },
                { "clearance_mm", round3( mmFromNm( nc->GetClearance() ) ) },
                { "via_diameter_mm", round3( mmFromNm( nc->GetViaDiameter() ) ) },
                { "via_drill_mm", round3( mmFromNm( nc->GetViaDrill() ) ) },
                { "diff_pair_width_mm", round3( mmFromNm( nc->GetDiffPairWidth() ) ) },
                { "diff_pair_gap_mm", round3( mmFromNm( nc->GetDiffPairGap() ) ) }
            };
        }

        int padNm = nmFromMm( paddingMm > 0.0 ? paddingMm : 3.5 );
        if( hasBox )
            focusBox.Inflate( padNm );
        renderOpts.title = "Net " + netName + " | len=" + std::to_string( round3( lenMm ) ) + " mm";
        renderOpts.targetNetCodes.insert( netCode );
    }
    else if( req.contains( "bbox_mm" ) )
    {
        focusBox = parseBboxMm( req["bbox_mm"] );
        out["kind"] = "bbox";
        out["local_items"] = collectLocalContext( focusBox, 0 );

        json localOpens = json::array();
        for( const OpenRecord& o : m_handles.opens() )
        {
            if( focusBox.Contains( o.from.pos ) || focusBox.Contains( o.to.pos ) )
                localOpens.push_back( serializeOpen( *m_board, o, detailed ) );
        }
        out["opens"] = localOpens;

        renderOpts.title = "Region view";
        renderOpts.showAllLocalHandles = detailed;
    }
    else
    {
        throw std::runtime_error( "'inspect' requires one of: 'open_id', 'drc_id', 'net', or 'bbox_mm'" );
    }

    out["bbox_mm"] = {
        round3( mmFromNm( focusBox.GetLeft() ) ),
        round3( mmFromNm( focusBox.GetTop() ) ),
        round3( mmFromNm( focusBox.GetRight() ) ),
        round3( mmFromNm( focusBox.GetBottom() ) )
    };

    if( renderImg )
    {
        renderOpts.bbox = focusBox;
        std::string imgPath = req.value( "image_path", std::string() );
        if( imgPath.empty() )
            imgPath = makeTempPngPath();

        RenderViewResult rr = PnsRenderer::renderPng( *m_board, m_handles, renderOpts, imgPath );
        if( rr.ok )
        {
            out["image"] = {
                { "path", rr.path },
                { "width_px", rr.widthPx },
                { "height_px", rr.heightPx }
            };
        }
        else
        {
            out["image_error"] = rr.error;
        }
    }

    return out;
}

// ---------------------------------------------------------------------------
// auto_route (supports open_id, custom anchors, diff_pair, and atomic swap_route)
// ---------------------------------------------------------------------------

json PnsSession::cmdAutoRoute( const json& req )
{
    ensureLoaded();

    m_handles.syncTracksAndVias( *m_board );
    if( m_handles.opens().empty() && m_board->GetConnectivity()->GetUnconnectedCount( false ) > 0 )
        m_handles.refreshOpens( *m_board );

    std::string               modeStr = req.value( "mode", std::string( "shove" ) );
    std::string               tempPNet, tempNNet;
    bool                      hasTempPair = extractTempDiffPair( req, tempPNet, tempNNet );
    bool                      diffPair = ( req.contains( "diff_pair" ) && req["diff_pair"].is_boolean() )
                                                 ? req["diff_pair"].get<bool>()
                                                 : hasTempPair;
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
    bool                      guardRegression = req.value( "guard_regression", true );
    bool                      lockOnSuccess = req.value( "lock_on_success", false );
    bool                      forceUnlock = req.value( "force_unlock", false );
    bool                      detailed = req.value( "response_format", std::string( "concise" ) ) == "detailed";
    double                    widthMm = req.value( "width_mm", 0.0 );
    double                    diffPairGapMm = req.value( "diff_pair_gap_mm", 0.0 );
    double                    viaDiaMm = req.value( "via_diameter_mm", 0.0 );
    double                    viaDrillMm = req.value( "via_drill_mm", 0.0 );
    m_activeRoutingOpts = req;
    m_activeViaType = parseViaType( req.value( "via_type", std::string( "through" ) ) );
    std::vector<PCB_LAYER_ID> preferLayers = req.contains( "prefer_layers" )
                                                     ? parseLayerList( *m_board, req["prefer_layers"] )
                                                     : std::vector<PCB_LAYER_ID>{};

    // 1. Resolve target connection (from, to, targetNetCode)
    ResolvedAnchor from;
    ResolvedAnchor to;
    int            targetNetCode = 0;
    std::string    targetNetName;
    std::string    openId;

    if( req.contains( "open_id" ) && req["open_id"].is_string() )
    {
        openId = req["open_id"].get<std::string>();
        const OpenRecord* open = m_handles.findOpen( openId );
        if( !open )
        {
            m_handles.refreshOpens( *m_board );
            open = m_handles.findOpen( openId );
        }
        if( !open )
            throw std::runtime_error( "Open connection not found: '" + openId
                                      + "'. Call triage to inspect current open IDs." );
        from = open->from;
        to = open->to;
        targetNetCode = open->netCode;
        targetNetName = open->netName;
    }
    else if( req.contains( "from_anchor" ) && req.contains( "to_anchor" ) )
    {
        if( req.contains( "net" ) && req["net"].is_string() )
        {
            NETINFO_ITEM* n = m_board->FindNet( wxString::FromUTF8( req["net"].get<std::string>() ) );
            if( !n )
                throw std::runtime_error( "Unknown net: '" + req["net"].get<std::string>() + "'" );
            targetNetCode = n->GetNetCode();
            targetNetName = n->GetNetname().ToStdString();
        }
        from = m_handles.resolveAnchor( *m_board, req["from_anchor"], targetNetCode );
        to = m_handles.resolveAnchor( *m_board, req["to_anchor"],
                                      targetNetCode > 0 ? targetNetCode : from.netCode, &from.pos );
        // Re-resolve 'from' towards 'to.pos' if 'from' was a track handle so we pick nearest endpoint
        if( from.kind == "track" )
            from = m_handles.resolveAnchor( *m_board, req["from_anchor"],
                                            targetNetCode > 0 ? targetNetCode : to.netCode, &to.pos );
        if( targetNetCode == 0 )
        {
            targetNetCode = from.netCode > 0 ? from.netCode : to.netCode;
            targetNetName = !from.netName.empty() ? from.netName : to.netName;
        }
    }
    else
    {
        throw std::runtime_error( "'auto_route' requires 'open_id' or both 'from_anchor' and 'to_anchor'" );
    }

    // 2. Snapshot pre-operation state & baseline metrics
    TrackSnapshot beforeSnap = takeTrackSnapshot();
    int           unroutedBefore = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
    int           targetOpensBefore = openCountForNet( *m_board, targetNetCode );
    DrcRunSummary drcBefore = guardRegression ? runDrcInternal( false, false, true ) : DrcRunSummary{};
    int           drcErrorsBefore = drcBefore.errorCount;

    // 3. Optional displacement (atomic swap_route!)
    bool hasDisplacement = ( req.contains( "displace_nets" ) && req["displace_nets"].is_array()
                             && !req["displace_nets"].empty() )
                           || ( req.contains( "displace_items" ) && req["displace_items"].is_array()
                                && !req["displace_items"].empty() )
                           || req.contains( "displace_bbox_mm" );

    std::unordered_set<int>         displacedNetCodes;
    std::vector<std::string>        displacedNetNames;
    std::vector<BOARD_ITEM*>        toDisplace;
    std::vector<std::string>        lockedRefused;

    if( hasDisplacement )
    {
        std::unordered_set<int>         reqNetCodes;
        std::unordered_set<std::string> reqUuids;
        bool                            hasBbox = req.contains( "displace_bbox_mm" );
        BOX2I                           dispBox = hasBbox ? parseBboxMm( req["displace_bbox_mm"] ) : BOX2I();

        if( req.contains( "displace_nets" ) && req["displace_nets"].is_array() )
        {
            for( const json& n : req["displace_nets"] )
            {
                if( n.is_string() )
                {
                    NETINFO_ITEM* ni = m_board->FindNet( wxString::FromUTF8( n.get<std::string>() ) );
                    if( ni && ni->GetNetCode() != targetNetCode )
                        reqNetCodes.insert( ni->GetNetCode() );
                }
            }
        }
        if( req.contains( "displace_items" ) && req["displace_items"].is_array() )
        {
            for( const json& h : req["displace_items"] )
            {
                if( h.is_string() )
                {
                    if( PCB_TRACK* tr = m_handles.findTrackOrViaByHandle( *m_board, h.get<std::string>() ) )
                        reqUuids.insert( tr->m_Uuid.AsStdString() );
                }
            }
        }

        for( PCB_TRACK* tr : m_board->Tracks() )
        {
            if( tr->GetNetCode() == targetNetCode )
                continue;
            bool hit = reqNetCodes.count( tr->GetNetCode() ) > 0
                       || reqUuids.count( tr->m_Uuid.AsStdString() ) > 0
                       || ( hasBbox && tr->GetBoundingBox().Intersects( dispBox ) );
            if( !hit )
                continue;

            if( tr->IsLocked() && !forceUnlock )
            {
                lockedRefused.push_back( m_handles.handleForItem( tr ) );
                continue;
            }
            toDisplace.push_back( tr );
            if( tr->GetNetCode() > 0 && !displacedNetCodes.count( tr->GetNetCode() ) )
            {
                displacedNetCodes.insert( tr->GetNetCode() );
                displacedNetNames.push_back( tr->GetNetname().ToStdString() );
            }
        }

        if( !lockedRefused.empty() )
        {
            return json{
                { "ok", true },
                { "success", false },
                { "rolled_back", false },
                { "error_code", "LOCKED_ITEMS" },
                { "locked_handles", lockedRefused },
                { "message", "Refused to displace locked items. Pass force_unlock=true only after user confirmation." }
            };
        }

        for( BOARD_ITEM* item : toDisplace )
        {
            m_board->Remove( item );
            delete item;
        }
        m_board->BuildConnectivity();
        resyncWorld();
        m_handles.syncTracksAndVias( *m_board );
    }

    // 4. Route target connection (explicit waypoints OR automatic A* + PNS fallback ladder)
    PnsExecResult    targetExec;
    PathfinderResult targetPf;
    bool             targetRouted = false;

    if( req.contains( "via_waypoints_mm" ) && req["via_waypoints_mm"].is_array()
        && !req["via_waypoints_mm"].empty() )
    {
        PCB_LAYER_ID               startLayer = !from.layers.empty() ? from.layers.front() : F_Cu;
        PCB_LAYER_ID               prevLayer = startLayer;
        std::vector<RouteWaypoint> wps;
        for( const json& wp : req["via_waypoints_mm"] )
        {
            if( wp.is_array() && wp.size() >= 2 )
            {
                PCB_LAYER_ID l = ( wp.size() >= 3 && !wp[2].is_null() ) ? parseLayerId( *m_board, wp[2] ) : prevLayer;
                wps.push_back( { VECTOR2I( nmFromMm( wp[0].get<double>() ), nmFromMm( wp[1].get<double>() ) ), l } );
                prevLayer = l;
            }
        }
        // Always finish at target anchor
        PCB_LAYER_ID endLayer = !to.layers.empty() ? to.layers.front() : prevLayer;
        if( wps.empty() || ( wps.back().pos - to.pos ).EuclideanNorm() > nmFromMm( 0.05 ) )
            wps.push_back( { to.pos, endLayer } );

        targetExec = executePnsWaypoints( from.pos, startLayer, wps, targetNetCode, modeStr, diffPair,
                                          widthMm, diffPairGapMm, viaDiaMm, viaDrillMm, true );
        targetRouted = targetExec.success && ( openCountForNet( *m_board, targetNetCode ) < targetOpensBefore );
    }
    else
    {
        targetRouted = routeSingleOpenWithFallback( from, to, modeStr, diffPair, preferLayers,
                                                    widthMm, diffPairGapMm, viaDiaMm, viaDrillMm,
                                                    targetExec, &targetPf );
    }

    // 5. If target routed AND we displaced other nets, lock newly-added target items by UUID
    //    (never cache raw PCB_TRACK* across routeSingleOpenWithFallback, which clones/replaces tracks on rollback).
    std::vector<std::string>        restoredNets;
    std::vector<std::string>        failedRestoreNets;
    std::unordered_set<std::string> tempLockedUuids;

    if( targetRouted && !displacedNetCodes.empty() )
    {
        std::unordered_set<std::string> createdSet( targetExec.createdUuids.begin(), targetExec.createdUuids.end() );
        for( PCB_TRACK* tr : m_board->Tracks() )
        {
            std::string u = tr->m_Uuid.AsStdString();
            if( createdSet.count( u ) || tr->GetNetCode() == targetNetCode )
            {
                if( !tr->IsLocked() )
                {
                    tr->SetLocked( true );
                    tempLockedUuids.insert( u );
                }
            }
        }
        resyncWorld();

        for( int dCode : displacedNetCodes )
        {
            NETINFO_ITEM* dni = m_board->FindNet( dCode );
            std::string   dName = dni ? dni->GetNetname().ToStdString() : std::to_string( dCode );
            bool          netRestored = true;
            int           maxAttempts = 12;

            while( openCountForNet( *m_board, dCode ) > 0 && maxAttempts-- > 0 )
            {
                m_handles.refreshOpens( *m_board );
                const OpenRecord* nextOpen = nullptr;
                for( const OpenRecord& o : m_handles.opens() )
                {
                    if( o.netCode == dCode )
                    {
                        nextOpen = &o;
                        break;
                    }
                }
                if( !nextOpen )
                    break;

                OpenRecord copy = *nextOpen;
                if( copy.from.kind != "pad" )
                    copy.from.item = nullptr;
                if( copy.to.kind != "pad" )
                    copy.to.item = nullptr;
                PnsExecResult dExec;
                bool          ok = routeSingleOpenWithFallback( copy.from, copy.to, "shove", false,
                                                                {}, 0.0, 0.0, 0.0, 0.0, dExec, nullptr );
                if( !ok )
                {
                    netRestored = false;
                    break;
                }
            }

            if( netRestored && openCountForNet( *m_board, dCode ) == 0 )
                restoredNets.push_back( dName );
            else
                failedRestoreNets.push_back( dName );
        }

        if( !lockOnSuccess && !tempLockedUuids.empty() )
        {
            for( PCB_TRACK* tr : m_board->Tracks() )
            {
                if( tempLockedUuids.count( tr->m_Uuid.AsStdString() ) )
                    tr->SetLocked( false );
            }
            resyncWorld();
        }
    }
    else if( targetRouted && lockOnSuccess )
    {
        std::unordered_set<std::string> createdSet( targetExec.createdUuids.begin(), targetExec.createdUuids.end() );
        for( PCB_TRACK* tr : m_board->Tracks() )
            if( createdSet.count( tr->m_Uuid.AsStdString() ) )
                tr->SetLocked( true );
        resyncWorld();
    }

    // 6. Regression guard check
    m_board->BuildConnectivity();
    m_handles.syncTracksAndVias( *m_board );
    m_handles.refreshOpens( *m_board );

    int           unroutedAfter = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
    DrcRunSummary drcAfter = guardRegression ? runDrcInternal( false, false, true ) : drcBefore;
    int           drcErrorsAfter = drcAfter.errorCount;
    bool          regressionTriggered = false;
    std::string   failReason;
    json          newDrcTypes = json::object();

    if( !targetRouted )
    {
        failReason = targetExec.message.empty() ? "Target connection could not be routed" : targetExec.message;
    }
    else if( !failedRestoreNets.empty() )
    {
        failReason = "Could not re-route displaced net(s): ";
        for( size_t i = 0; i < failedRestoreNets.size(); ++i )
            failReason += ( i > 0 ? ", " : "" ) + failedRestoreNets[i];
        regressionTriggered = true;
    }
    else if( guardRegression && ( unroutedAfter >= unroutedBefore || drcErrorsAfter > drcErrorsBefore ) )
    {
        regressionTriggered = true;
        if( drcErrorsAfter > drcErrorsBefore )
        {
            failReason = "Regression guard triggered: DRC errors increased from "
                         + std::to_string( drcErrorsBefore ) + " to " + std::to_string( drcErrorsAfter );
            std::map<std::string, int> beforeCounts, afterCounts;
            for( const DrcRecord& r : drcBefore.records )
                if( r.severity == "error" )
                    beforeCounts[r.type]++;
            for( const DrcRecord& r : drcAfter.records )
                if( r.severity == "error" )
                    afterCounts[r.type]++;
            for( const auto& [t, cnt] : afterCounts )
            {
                int delta = cnt - beforeCounts[t];
                if( delta > 0 )
                    newDrcTypes[t] = delta;
            }
        }
        else
            failReason = "Regression guard triggered: unrouted count did not decrease ("
                         + std::to_string( unroutedBefore ) + " -> " + std::to_string( unroutedAfter ) + ")";
    }

    if( !targetRouted || ( regressionTriggered && guardRegression ) )
    {
        restoreTrackSnapshot( beforeSnap );

        // Non-pad pointers in from/to may have been replaced by restoreTrackSnapshot; keep pad pointers only
        if( from.kind != "pad" )
            from.item = nullptr;
        if( to.kind != "pad" )
            to.item = nullptr;

        // Compute actionable blocker diagnostics on the restored board!
        PathfinderOptions diagOpts;
        diagOpts.preferLayers = preferLayers;
        PathfinderResult diag = PnsPathfinder::analyzeAndFindPath( *m_board, *m_router, *m_iface,
                                                                   m_handles, from, to, diagOpts );
        auto viaSpotsFrom = PnsPathfinder::findViaSpots( *m_board, *m_router, *m_iface,
                                                         from.pos, targetNetCode, 0, 0, 3.5, 3 );
        json blockersArr = json::array();
        for( const BlockerInfo& b : diag.blockers )
            blockersArr.push_back( serializeBlocker( b, detailed ) );

        json spotsArr = json::array();
        for( const ViaSpot& sp : viaSpotsFrom )
            spotsArr.push_back( { { "pos_mm", { round3( mmFromNm( sp.pos.x ) ), round3( mmFromNm( sp.pos.y ) ) } },
                                  { "dist_mm", round3( sp.distMm ) } } );

        std::string suggestion;
        if( !diag.minCutNets.empty() )
        {
            suggestion = "Try atomic swap-route with displace_nets=[";
            for( size_t i = 0; i < diag.minCutNets.size(); ++i )
                suggestion += ( i > 0 ? ", " : "" ) + std::string( "\"" ) + diag.minCutNets[i] + "\"";
            suggestion += "], or inspect this open with render_image=true to choose a manual detour.";
        }
        else
        {
            suggestion = "Inspect this region with render_image=true; consider moving a nearby via or widening displace_nets.";
        }

        json failOut{
            { "ok", true },
            { "success", false },
            { "rolled_back", true },
            { "net", targetNetName },
            { "reason", failReason },
            { "exec_reached_mm", { round3( mmFromNm( targetExec.endPos.x ) ), round3( mmFromNm( targetExec.endPos.y ) ) } },
            { "exec_end_layer", layerNameOf( *m_board, targetExec.endLayer ) },
            { "unrouted_before", unroutedBefore },
            { "unrouted_after", unroutedBefore },
            { "drc_errors_before", drcErrorsBefore },
            { "drc_errors_after", drcErrorsBefore },
            { "min_cut_nets", diag.minCutNets },
            { "blockers", blockersArr },
            { "via_spots_near_from", spotsArr },
            { "failed_restore_nets", failedRestoreNets },
            { "suggestion", suggestion }
        };
        if( !newDrcTypes.empty() )
            failOut["new_drc_types"] = newDrcTypes;
        return failOut;
    }

    // Success! Mark zones stale if board has filled copper zones (polish will refill them)
    for( ZONE* z : m_board->Zones() )
    {
        if( !z->GetIsRuleArea() && z->IsFilled() )
        {
            m_zonesStale = true;
            break;
        }
    }

    json createdHandles = json::array();
    for( const std::string& u : targetExec.createdUuids )
    {
        std::string h = m_handles.handleForUuid( u );
        if( !h.empty() )
            createdHandles.push_back( h );
    }

    json res{
        { "ok", true },
        { "success", true },
        { "rolled_back", false },
        { "net", targetNetName },
        { "unrouted_before", unroutedBefore },
        { "unrouted_after", unroutedAfter },
        { "unrouted_delta", unroutedAfter - unroutedBefore },
        { "drc_errors_before", drcErrorsBefore },
        { "drc_errors_after", drcErrorsAfter },
        { "drc_errors_delta", drcErrorsAfter - drcErrorsBefore },
        { "shoved_nets", targetExec.shovedNets },
        { "created_count", static_cast<int>( targetExec.createdUuids.size() ) }
    };
    if( !openId.empty() )
        res["open_id"] = openId;
    if( !displacedNetNames.empty() )
    {
        res["displaced_nets"] = displacedNetNames;
        res["restored_nets"] = restoredNets;
    }
    if( detailed )
        res["created_handles"] = createdHandles;

    return res;
}

// ---------------------------------------------------------------------------
// edit_local (handle-aware drag / move_via / ripup / lock / unlock)
// ---------------------------------------------------------------------------

json PnsSession::cmdEditLocal( const json& req )
{
    ensureLoaded();

    if( !req.contains( "action" ) || !req["action"].is_string() )
        throw std::runtime_error( "'edit_local' requires string 'action': drag | drag_multi | move_via | break_segment | ripup | lock | unlock" );

    std::string action = req["action"].get<std::string>();
    bool        forceUnlock = req.value( "force_unlock", false );
    bool        guardRegression = req.value( "guard_regression",
                                             action == "drag" || action == "drag_multi" || action == "move_via" );

    m_handles.syncTracksAndVias( *m_board );

    TrackSnapshot beforeSnap = takeTrackSnapshot();
    int           unroutedBefore = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
    int           drcErrorsBefore = guardRegression ? runDrcInternal( false, false, true ).errorCount : 0;

    if( action == "drag" || action == "move_via" )
    {
        if( !req.contains( "to_mm" ) || !req["to_mm"].is_array() || req["to_mm"].size() != 2 )
            throw std::runtime_error( "'" + action + "' requires 'to_mm': [x_mm, y_mm]" );

        VECTOR2I     startPos{ 0, 0 };
        PCB_LAYER_ID layer = F_Cu;

        if( req.contains( "handle" ) && req["handle"].is_string() )
        {
            std::string h = req["handle"].get<std::string>();
            PCB_TRACK*  tr = m_handles.findTrackOrViaByHandle( *m_board, h );
            if( !tr )
                throw std::runtime_error( "Item not found for handle: '" + h + "'" );
            if( tr->IsLocked() && !forceUnlock )
            {
                return json{
                    { "ok", true }, { "success", false }, { "error_code", "LOCKED_ITEMS" },
                    { "locked_handles", { h } },
                    { "message", "Item " + h + " is locked. Unlock it or pass force_unlock=true." }
                };
            }
            if( tr->IsLocked() && forceUnlock )
                tr->SetLocked( false );

            if( tr->Type() == PCB_VIA_T )
            {
                startPos = tr->GetPosition();
                layer = static_cast<PCB_VIA*>( tr )->TopLayer();
            }
            else
            {
                startPos = ( tr->GetStart() + tr->GetEnd() ) / 2;
                layer = tr->GetLayer();
            }
        }
        else if( req.contains( "pos_mm" ) && req["pos_mm"].is_array() && req["pos_mm"].size() == 2 )
        {
            startPos = VECTOR2I( nmFromMm( req["pos_mm"][0].get<double>() ),
                                 nmFromMm( req["pos_mm"][1].get<double>() ) );
            if( req.contains( "layer" ) )
                layer = parseLayerId( *m_board, req["layer"] );
        }
        else
        {
            throw std::runtime_error( "'" + action + "' requires 'handle' (e.g. \"S42\" or \"V7\") or 'pos_mm'" );
        }

        VECTOR2I      targetPos( nmFromMm( req["to_mm"][0].get<double>() ),
                                 nmFromMm( req["to_mm"][1].get<double>() ) );
        PNS::PNS_MODE mode = parseMode( req.value( "mode", std::string( "shove" ) ) );
        int           dragMode = req.contains( "drag_mode" ) && req["drag_mode"].is_string()
                                         ? parseDragModeValue( req["drag_mode"].get<std::string>() )
                                         : ( action == "move_via" ? PNS::DM_VIA : PNS::DM_ANY );

        if( m_router->RoutingInProgress() )
            m_router->StopRouting();
        m_interactiveRouting = false;
        resyncWorld();
        m_iface->ClearLastCommitIds();

        m_settings->SetMode( mode );
        applyRoutingSettings( req );

        int        pnsLayer = m_iface->GetPNSLayerFromBoardLayer( layer );
        PNS::ITEM* item = pickItemForPns( *m_router, startPos, nullptr, pnsLayer, true );
        if( !item )
            return json{ { "ok", true }, { "success", false }, { "message", "No draggable copper found at start position" } };

        if( !m_router->StartDragging( startPos, item, dragMode ) )
        {
            std::string reason = m_router->FailureReason().ToStdString();
            m_router->StopRouting();
            return json{ { "ok", true }, { "success", false },
                         { "message", reason.empty() ? "StartDragging failed" : reason } };
        }

        for( const VECTOR2I& q : stepPoints( startPos, targetPos ) )
            m_router->Move( q, nullptr );

        bool fixed = m_router->FixRoute( targetPos, nullptr, true, false );
        if( fixed )
            m_router->CommitRouting();
        if( m_router->RoutingInProgress() )
            m_router->StopRouting();

        m_board->BuildConnectivity();
        resyncWorld();
        m_handles.syncTracksAndVias( *m_board );
        m_handles.refreshOpens( *m_board );

        int unroutedAfter = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
        int drcErrorsAfter = guardRegression ? runDrcInternal( false, false, true ).errorCount : drcErrorsBefore;

        if( !fixed || ( guardRegression && ( unroutedAfter > unroutedBefore || drcErrorsAfter > drcErrorsBefore ) ) )
        {
            restoreTrackSnapshot( beforeSnap );
            return json{
                { "ok", true },
                { "success", false },
                { "rolled_back", true },
                { "message", !fixed ? "PNS drag could not reach target position cleanly"
                                    : "Regression guard rolled back edit (DRC or unrouted worsened)" },
                { "unrouted_before", unroutedBefore },
                { "drc_errors_before", drcErrorsBefore }
            };
        }

        return json{
            { "ok", true },
            { "success", true },
            { "action", action },
            { "unrouted_before", unroutedBefore },
            { "unrouted_after", unroutedAfter },
            { "unrouted_delta", unroutedAfter - unroutedBefore },
            { "drc_errors_before", drcErrorsBefore },
            { "drc_errors_after", drcErrorsAfter },
            { "drc_errors_delta", drcErrorsAfter - drcErrorsBefore }
        };
    }

    if( action == "drag_multi" )
    {
        if( !req.contains( "to_mm" ) || !req["to_mm"].is_array() || req["to_mm"].size() != 2 )
            throw std::runtime_error( "'drag_multi' requires 'to_mm': [x_mm, y_mm]" );

        bool hasRefs = req.contains( "refs" ) && req["refs"].is_array() && !req["refs"].empty();
        bool hasHandles = req.contains( "handles" ) && req["handles"].is_array() && !req["handles"].empty();
        if( !hasRefs && !hasHandles )
            throw std::runtime_error( "'drag_multi' requires 'refs' (footprint references) or 'handles' (segment/arc handles)" );

        if( m_router->RoutingInProgress() )
            m_router->StopRouting();
        m_interactiveRouting = false;
        resyncWorld();
        m_iface->ClearLastCommitIds();

        PNS::PNS_MODE mode = parseMode( req.value( "mode", std::string( "shove" ) ) );
        m_settings->SetMode( mode );
        applyRoutingSettings( req );

        PNS::NODE* world = m_router->GetWorld();
        PNS::ITEM_SET itemSet;
        std::vector<FOOTPRINT*> movedFootprints;
        std::vector<VECTOR2I> origFootprintPositions;
        VECTOR2I startPos{ 0, 0 };
        bool hasStartPos = false;
        int dragMode = PNS::DM_ANY;

        if( hasRefs )
        {
            dragMode = PNS::DM_COMPONENT;
            for( const json& r : req["refs"] )
            {
                if( !r.is_string() )
                    continue;
                FOOTPRINT* fp = m_board->FindFootprintByReference( wxString::FromUTF8( r.get<std::string>() ) );
                if( !fp )
                    throw std::runtime_error( "Footprint not found for ref: '" + r.get<std::string>() + "'" );
                if( fp->IsLocked() && !forceUnlock )
                {
                    return json{
                        { "ok", true }, { "success", false }, { "error_code", "LOCKED_ITEMS" },
                        { "locked_handles", { r.get<std::string>() } },
                        { "message", "Footprint " + r.get<std::string>() + " is locked. Pass force_unlock=true to move it." }
                    };
                }
                if( !hasStartPos )
                {
                    startPos = fp->GetPosition();
                    hasStartPos = true;
                }
                movedFootprints.push_back( fp );
                origFootprintPositions.push_back( fp->GetPosition() );
                for( PAD* pad : fp->Pads() )
                {
                    if( PNS::ITEM* pnsPad = world->FindItemByParent( pad ) )
                        itemSet.Add( pnsPad );
                }
            }
        }
        else
        {
            dragMode = req.contains( "drag_mode" ) && req["drag_mode"].is_string()
                               ? parseDragModeValue( req["drag_mode"].get<std::string>() )
                               : PNS::DM_SEGMENT;
            for( const json& h : req["handles"] )
            {
                if( !h.is_string() )
                    continue;
                PCB_TRACK* tr = m_handles.findTrackOrViaByHandle( *m_board, h.get<std::string>() );
                if( !tr )
                    throw std::runtime_error( "Item not found for handle: '" + h.get<std::string>() + "'" );
                if( tr->IsLocked() && !forceUnlock )
                {
                    return json{
                        { "ok", true }, { "success", false }, { "error_code", "LOCKED_ITEMS" },
                        { "locked_handles", { h.get<std::string>() } },
                        { "message", "Item " + h.get<std::string>() + " is locked. Pass force_unlock=true to drag it." }
                    };
                }
                if( tr->IsLocked() && forceUnlock )
                    tr->SetLocked( false );
                if( !hasStartPos )
                {
                    startPos = tr->Type() == PCB_VIA_T ? tr->GetPosition() : ( tr->GetStart() + tr->GetEnd() ) / 2;
                    hasStartPos = true;
                }
                if( PNS::ITEM* pnsItem = world->FindItemByParent( tr ) )
                    itemSet.Add( pnsItem );
            }
        }

        if( req.contains( "pos_mm" ) && req["pos_mm"].is_array() && req["pos_mm"].size() == 2 )
            startPos = VECTOR2I( nmFromMm( req["pos_mm"][0].get<double>() ),
                                 nmFromMm( req["pos_mm"][1].get<double>() ) );

        if( itemSet.Empty() )
            return json{ { "ok", true }, { "success", false }, { "message", "No draggable PNS items matched refs/handles" } };

        VECTOR2I targetPos( nmFromMm( req["to_mm"][0].get<double>() ),
                            nmFromMm( req["to_mm"][1].get<double>() ) );
        VECTOR2I delta = targetPos - startPos;

        if( !m_router->StartDragging( startPos, itemSet, dragMode ) )
        {
            std::string reason = m_router->FailureReason().ToStdString();
            m_router->StopRouting();
            return json{ { "ok", true }, { "success", false },
                         { "message", reason.empty() ? "StartDragging (multi/component) failed" : reason } };
        }

        for( const VECTOR2I& q : stepPoints( startPos, targetPos ) )
            m_router->Move( q, nullptr );

        bool fixed = m_router->FixRoute( targetPos, nullptr, true, false );
        if( fixed )
        {
            m_router->CommitRouting();
            for( FOOTPRINT* fp : movedFootprints )
                fp->Move( delta );
        }
        if( m_router->RoutingInProgress() )
            m_router->StopRouting();

        m_board->BuildConnectivity();
        resyncWorld();
        m_handles.syncTracksAndVias( *m_board );
        m_handles.refreshOpens( *m_board );

        int unroutedAfter = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
        int drcErrorsAfter = guardRegression ? runDrcInternal( false, false, true ).errorCount : drcErrorsBefore;

        if( !fixed || ( guardRegression && ( unroutedAfter > unroutedBefore || drcErrorsAfter > drcErrorsBefore ) ) )
        {
            for( size_t idx = 0; idx < movedFootprints.size(); ++idx )
                movedFootprints[idx]->SetPosition( origFootprintPositions[idx] );
            restoreTrackSnapshot( beforeSnap );
            return json{
                { "ok", true },
                { "success", false },
                { "rolled_back", true },
                { "message", !fixed ? "PNS multi/component drag could not reach target position cleanly"
                                    : "Regression guard rolled back multi/component drag (DRC or unrouted worsened)" },
                { "unrouted_before", unroutedBefore },
                { "drc_errors_before", drcErrorsBefore }
            };
        }

        return json{
            { "ok", true },
            { "success", true },
            { "action", action },
            { "item_count", static_cast<int>( itemSet.Size() ) },
            { "moved_footprints", static_cast<int>( movedFootprints.size() ) },
            { "unrouted_before", unroutedBefore },
            { "unrouted_after", unroutedAfter },
            { "unrouted_delta", unroutedAfter - unroutedBefore },
            { "drc_errors_before", drcErrorsBefore },
            { "drc_errors_after", drcErrorsAfter },
            { "drc_errors_delta", drcErrorsAfter - drcErrorsBefore }
        };
    }

    if( action == "break_segment" )
    {
        if( !req.contains( "to_mm" ) || !req["to_mm"].is_array() || req["to_mm"].size() != 2 )
            throw std::runtime_error( "'break_segment' requires 'to_mm': [x_mm, y_mm] as the break point" );

        VECTOR2I breakPos( nmFromMm( req["to_mm"][0].get<double>() ),
                           nmFromMm( req["to_mm"][1].get<double>() ) );

        if( m_router->RoutingInProgress() )
            m_router->StopRouting();
        m_interactiveRouting = false;
        resyncWorld();
        m_iface->ClearLastCommitIds();

        PNS::ITEM* pnsItem = nullptr;
        if( req.contains( "handle" ) && req["handle"].is_string() )
        {
            std::string h = req["handle"].get<std::string>();
            PCB_TRACK*  tr = m_handles.findTrackOrViaByHandle( *m_board, h );
            if( !tr || tr->Type() == PCB_VIA_T )
                throw std::runtime_error( "Track segment or arc not found for handle: '" + h + "'" );
            if( tr->IsLocked() && !forceUnlock )
            {
                return json{
                    { "ok", true }, { "success", false }, { "error_code", "LOCKED_ITEMS" },
                    { "locked_handles", { h } },
                    { "message", "Item " + h + " is locked. Unlock it or pass force_unlock=true." }
                };
            }
            if( tr->IsLocked() && forceUnlock )
                tr->SetLocked( false );
            pnsItem = m_router->GetWorld()->FindItemByParent( tr );
        }
        else
        {
            PCB_LAYER_ID layer = req.contains( "layer" ) ? parseLayerId( *m_board, req["layer"] ) : F_Cu;
            int          pnsLayer = m_iface->GetPNSLayerFromBoardLayer( layer );
            pnsItem = pickItemForPns( *m_router, breakPos, nullptr, pnsLayer, true );
        }

        if( !pnsItem || !pnsItem->OfKind( PNS::ITEM::SEGMENT_T | PNS::ITEM::ARC_T ) )
            return json{ { "ok", true }, { "success", false }, { "message", "No segment or arc found to break" } };

        size_t tracksBefore = m_board->Tracks().size();
        m_router->BreakSegmentOrArc( pnsItem, breakPos );
        m_board->BuildConnectivity();
        resyncWorld();
        m_handles.syncTracksAndVias( *m_board );

        bool broke = m_board->Tracks().size() > tracksBefore || !m_iface->LastAddedIds().empty();
        return json{
            { "ok", true },
            { "success", broke },
            { "action", action },
            { "created_count", static_cast<int>( m_iface->LastAddedIds().size() ) },
            { "track_count", static_cast<int>( m_board->Tracks().size() ) },
            { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
        };
    }

    // ripup | lock | unlock: gather target items from handles, nets, and/or bbox_mm
    std::unordered_set<std::string> uuidSet;
    std::unordered_set<int>         netSet;
    bool                            hasBbox = req.contains( "bbox_mm" );
    BOX2I                           box = hasBbox ? parseBboxMm( req["bbox_mm"] ) : BOX2I();
    std::vector<PCB_LAYER_ID>       layerFilter = req.contains( "layer_filter" )
                                                          ? parseLayerList( *m_board, req["layer_filter"] )
                                                          : std::vector<PCB_LAYER_ID>{};

    if( req.contains( "handles" ) && req["handles"].is_array() )
    {
        for( const json& h : req["handles"] )
        {
            if( h.is_string() )
            {
                if( PCB_TRACK* tr = m_handles.findTrackOrViaByHandle( *m_board, h.get<std::string>() ) )
                    uuidSet.insert( tr->m_Uuid.AsStdString() );
            }
        }
    }
    if( req.contains( "handle" ) && req["handle"].is_string() )
    {
        if( PCB_TRACK* tr = m_handles.findTrackOrViaByHandle( *m_board, req["handle"].get<std::string>() ) )
            uuidSet.insert( tr->m_Uuid.AsStdString() );
    }
    if( req.contains( "nets" ) && req["nets"].is_array() )
    {
        for( const json& n : req["nets"] )
        {
            if( n.is_string() )
            {
                if( NETINFO_ITEM* ni = m_board->FindNet( wxString::FromUTF8( n.get<std::string>() ) ) )
                    netSet.insert( ni->GetNetCode() );
            }
        }
    }

    std::vector<PCB_TRACK*>  matched;
    std::vector<std::string> lockedSkipped;
    for( PCB_TRACK* tr : m_board->Tracks() )
    {
        bool hit = uuidSet.count( tr->m_Uuid.AsStdString() ) > 0
                   || netSet.count( tr->GetNetCode() ) > 0
                   || ( hasBbox && tr->GetBoundingBox().Intersects( box ) );
        if( !hit )
            continue;
        if( !layerFilter.empty() && tr->Type() != PCB_VIA_T
            && std::find( layerFilter.begin(), layerFilter.end(), tr->GetLayer() ) == layerFilter.end() )
            continue;

        if( action == "ripup" && tr->IsLocked() && !forceUnlock )
        {
            lockedSkipped.push_back( m_handles.handleForItem( tr ) );
            continue;
        }
        matched.push_back( tr );
    }

    if( action == "ripup" )
    {
        for( PCB_TRACK* tr : matched )
        {
            m_board->Remove( tr );
            delete tr;
        }
        m_board->BuildConnectivity();
        resyncWorld();
        m_handles.syncTracksAndVias( *m_board );
        m_handles.refreshOpens( *m_board );

        int unroutedAfter = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );
        return json{
            { "ok", true },
            { "success", true },
            { "action", "ripup" },
            { "removed_count", static_cast<int>( matched.size() ) },
            { "locked_skipped", lockedSkipped },
            { "unrouted_before", unroutedBefore },
            { "unrouted_after", unroutedAfter },
            { "unrouted_delta", unroutedAfter - unroutedBefore }
        };
    }
    else if( action == "lock" || action == "unlock" )
    {
        bool lockVal = ( action == "lock" );
        for( PCB_TRACK* tr : matched )
            tr->SetLocked( lockVal );
        resyncWorld();
        return json{
            { "ok", true },
            { "success", true },
            { "action", action },
            { "affected_count", static_cast<int>( matched.size() ) }
        };
    }

    throw std::runtime_error( "Unknown edit_local action: '" + action
                              + "' (expected drag | move_via | ripup | lock | unlock)" );
}

// ---------------------------------------------------------------------------
// polish (optimize_tracks -> cleanup_tracks -> fill_zones -> run_drc)
// ---------------------------------------------------------------------------

json PnsSession::cmdPolish( const json& req )
{
    ensureLoaded();

    bool doOptimize = req.value( "optimize_tracks", true );
    bool doCleanup = req.value( "cleanup_tracks", true );
    bool doFillZones = req.value( "fill_zones", true );
    bool doDrc = req.value( "run_drc", true );
    int  optPasses = req.value( "optimize_passes", 2 );

    int    tracksBefore = static_cast<int>( m_board->Tracks().size() );
    double lenBefore = totalTrackLengthMm( *m_board );
    int    unroutedBefore = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );

    int linesOptimized = 0;
    int cleanupActions = 0;
    int filledZones = 0;

    if( doOptimize )
    {
        json optReq{ { "passes", optPasses } };
        if( req.contains( "nets" ) )
            optReq["nets"] = req["nets"];
        json optRes = cmdOptimizeTracks( optReq );
        linesOptimized = optRes.value( "lines_optimized", 0 );
    }

    // Refill stale copper zones before track cleanup so TRACKS_CLEANER never deletes a
    // bridge track that appears redundant only under an outdated zone fill.
    bool preFilledZones = false;
    if( doFillZones && doCleanup )
    {
        json zReq = json::object();
        if( req.contains( "nets" ) )
            zReq["nets"] = req["nets"];
        json zRes = cmdFillZones( zReq );
        filledZones = zRes.value( "filled_zones", 0 );
        m_zonesStale = false;
        preFilledZones = true;
    }

    if( doCleanup )
    {
        json clnReq = json::object();
        if( req.contains( "nets" ) )
            clnReq["nets"] = req["nets"];
        json clnRes = cmdCleanupTracks( clnReq );
        cleanupActions = clnRes.value( "cleanup_actions", 0 );
    }

    if( doFillZones && ( !preFilledZones || cleanupActions > 0 ) )
    {
        json zReq = json::object();
        if( req.contains( "nets" ) )
            zReq["nets"] = req["nets"];
        json zRes = cmdFillZones( zReq );
        filledZones = zRes.value( "filled_zones", 0 );
        m_zonesStale = false;
    }

    m_handles.syncTracksAndVias( *m_board );
    m_handles.refreshOpens( *m_board );

    int    tracksAfter = static_cast<int>( m_board->Tracks().size() );
    double lenAfter = totalTrackLengthMm( *m_board );
    int    unroutedAfter = static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) );

    json out{
        { "ok", true },
        { "lines_optimized", linesOptimized },
        { "cleanup_actions", cleanupActions },
        { "filled_zones", filledZones },
        { "tracks_before", tracksBefore },
        { "tracks_after", tracksAfter },
        { "length_saved_mm", round3( lenBefore - lenAfter ) },
        { "unrouted_before", unroutedBefore },
        { "unrouted_after", unroutedAfter }
    };

    if( doDrc )
    {
        DrcRunSummary drc = runDrcInternal( true, true );
        out["drc_errors"] = drc.errorCount;
        out["drc_warnings"] = drc.warningCount;
        out["drc_unconnected"] = drc.unconnectedCount;
    }

    return out;
}

// ---------------------------------------------------------------------------
// find_via_spots
// ---------------------------------------------------------------------------

json PnsSession::cmdFindViaSpots( const json& req )
{
    ensureLoaded();
    m_handles.syncTracksAndVias( *m_board );

    if( !req.contains( "anchor" ) && !req.contains( "pos_mm" ) )
        throw std::runtime_error( "'find_via_spots' requires 'anchor' or 'pos_mm'" );

    int            netCode = 0;
    ResolvedAnchor a;
    if( req.contains( "net" ) && req["net"].is_string() )
    {
        if( NETINFO_ITEM* n = m_board->FindNet( wxString::FromUTF8( req["net"].get<std::string>() ) ) )
            netCode = n->GetNetCode();
    }
    a = m_handles.resolveAnchor( *m_board, req.contains( "anchor" ) ? req["anchor"] : req["pos_mm"], netCode );
    if( netCode == 0 )
        netCode = a.netCode;

    double maxRadiusMm = req.value( "max_radius_mm", 4.0 );
    int    topK = std::clamp( req.value( "top_k", 5 ), 1, 20 );
    int    viaDiaNm = req.contains( "via_diameter_mm" ) ? nmFromMm( req["via_diameter_mm"].get<double>() ) : 0;
    int    viaDrillNm = req.contains( "via_drill_mm" ) ? nmFromMm( req["via_drill_mm"].get<double>() ) : 0;

    auto spots = PnsPathfinder::findViaSpots( *m_board, *m_router, *m_iface, a.pos, netCode,
                                              viaDiaNm, viaDrillNm, maxRadiusMm, topK );
    json arr = json::array();
    for( const ViaSpot& sp : spots )
    {
        arr.push_back( {
            { "pos_mm", { round3( mmFromNm( sp.pos.x ) ), round3( mmFromNm( sp.pos.y ) ) } },
            { "dist_mm", round3( sp.distMm ) }
        } );
    }

    return json{
        { "ok", true },
        { "center_mm", { round3( mmFromNm( a.pos.x ) ), round3( mmFromNm( a.pos.y ) ) } },
        { "spots", arr }
    };
}

// ---------------------------------------------------------------------------
// render_view
// ---------------------------------------------------------------------------

json PnsSession::cmdRenderView( const json& req )
{
    ensureLoaded();
    m_handles.syncTracksAndVias( *m_board );

    RenderViewOptions opts;
    opts.widthPx = req.value( "width_px", 900 );
    opts.title = req.value( "title", std::string( "kicad-pns view" ) );
    opts.showAllLocalHandles = req.value( "show_handles", false );

    if( req.contains( "bbox_mm" ) )
        opts.bbox = parseBboxMm( req["bbox_mm"] );
    if( req.contains( "layer_filter" ) )
        opts.layerFilter = parseLayerList( *m_board, req["layer_filter"] );
    if( req.contains( "highlight_nets" ) && req["highlight_nets"].is_array() )
    {
        for( const json& n : req["highlight_nets"] )
            if( n.is_string() )
                if( NETINFO_ITEM* ni = m_board->FindNet( wxString::FromUTF8( n.get<std::string>() ) ) )
                    opts.targetNetCodes.insert( ni->GetNetCode() );
    }
    if( req.contains( "blocker_handles" ) && req["blocker_handles"].is_array() )
    {
        for( const json& h : req["blocker_handles"] )
            if( h.is_string() )
                opts.blockerHandles.insert( h.get<std::string>() );
    }

    std::string outPath = req.value( "output_path", std::string() );
    if( outPath.empty() )
        outPath = makeTempPngPath();

    RenderViewResult rr = PnsRenderer::renderPng( *m_board, m_handles, opts, outPath );
    if( !rr.ok )
        return json{ { "ok", false }, { "error", rr.error } };

    return json{
        { "ok", true },
        { "path", rr.path },
        { "width_px", rr.widthPx },
        { "height_px", rr.heightPx }
    };
}

// ---------------------------------------------------------------------------
// route_diff_pair: complete coupled differential-pair routing + skew tuning
// ---------------------------------------------------------------------------

namespace
{

struct PairCopperMetrics
{
    int                      openP = 0;
    int                      openN = 0;
    double                   lengthPMm = 0.0;
    double                   lengthNMm = 0.0;
    int                      viasP = 0;
    int                      viasN = 0;
    std::vector<std::string> layersP;
    std::vector<std::string> layersN;
    double                   coupledMm = 0.0;
    double                   coupledShare = 0.0;
};

struct SegInfo
{
    double       x1, y1, x2, y2;
    double       len;
    double       ux, uy;
    PCB_LAYER_ID layer;
};

PairCopperMetrics measurePairCopper( BOARD& board, int pCode, int nCode, double maxCenterDistMm )
{
    PairCopperMetrics m;
    m.openP = openCountForNet( board, pCode );
    m.openN = openCountForNet( board, nCode );

    std::set<std::string> setP, setN;
    std::vector<SegInfo>  segsP, segsN;

    for( PCB_TRACK* tr : board.Tracks() )
    {
        int code = tr->GetNetCode();
        if( code != pCode && code != nCode )
            continue;
        bool isP = ( code == pCode );
        if( tr->Type() == PCB_VIA_T )
        {
            if( isP )
                m.viasP++;
            else
                m.viasN++;
            continue;
        }
        double lenMm = mmFromNm( static_cast<int64_t>( std::llround( tr->GetLength() ) ) );
        std::string lname = layerNameOf( board, tr->GetLayer() );
        if( isP )
        {
            m.lengthPMm += lenMm;
            if( !lname.empty() )
                setP.insert( lname );
        }
        else
        {
            m.lengthNMm += lenMm;
            if( !lname.empty() )
                setN.insert( lname );
        }

        if( tr->Type() == PCB_TRACE_T && lenMm > 1e-4 )
        {
            double x1 = mmFromNm( tr->GetStart().x );
            double y1 = mmFromNm( tr->GetStart().y );
            double x2 = mmFromNm( tr->GetEnd().x );
            double y2 = mmFromNm( tr->GetEnd().y );
            double dx = x2 - x1;
            double dy = y2 - y1;
            double l = std::hypot( dx, dy );
            if( l > 1e-4 )
            {
                SegInfo si{ x1, y1, x2, y2, l, dx / l, dy / l, tr->GetLayer() };
                if( isP )
                    segsP.push_back( si );
                else
                    segsN.push_back( si );
            }
        }
    }

    m.layersP.assign( setP.begin(), setP.end() );
    m.layersN.assign( setN.begin(), setN.end() );

    // Compute coupled length: merge parallel overlapping intervals on each P segment
    // within maxCenterDistMm of a same-layer parallel N segment.
    double totalCoupled = 0.0;
    for( const SegInfo& sp : segsP )
    {
        std::vector<std::pair<double, double>> intervals;
        for( const SegInfo& sn : segsN )
        {
            if( sn.layer != sp.layer )
                continue;
            double dot = std::abs( sp.ux * sn.ux + sp.uy * sn.uy );
            if( dot < 0.96 )
                continue;

            // Project N endpoints onto P's local frame (along u, perp to u)
            double dx1 = sn.x1 - sp.x1;
            double dy1 = sn.y1 - sp.y1;
            double dx2 = sn.x2 - sp.x1;
            double dy2 = sn.y2 - sp.y1;
            double perp1 = std::abs( -sp.uy * dx1 + sp.ux * dy1 );
            double perp2 = std::abs( -sp.uy * dx2 + sp.ux * dy2 );
            if( std::max( perp1, perp2 ) > maxCenterDistMm )
                continue;

            double t1 = sp.ux * dx1 + sp.uy * dy1;
            double t2 = sp.ux * dx2 + sp.uy * dy2;
            double lo = std::max( 0.0, std::min( t1, t2 ) );
            double hi = std::min( sp.len, std::max( t1, t2 ) );
            if( hi - lo > 1e-3 )
                intervals.emplace_back( lo, hi );
        }
        if( intervals.empty() )
            continue;
        std::sort( intervals.begin(), intervals.end() );
        double curLo = intervals[0].first;
        double curHi = intervals[0].second;
        for( size_t idx = 1; idx < intervals.size(); ++idx )
        {
            if( intervals[idx].first <= curHi )
                curHi = std::max( curHi, intervals[idx].second );
            else
            {
                totalCoupled += ( curHi - curLo );
                curLo = intervals[idx].first;
                curHi = intervals[idx].second;
            }
        }
        totalCoupled += ( curHi - curLo );
    }

    m.coupledMm = totalCoupled;
    double refLen = std::min( m.lengthPMm, m.lengthNMm );
    m.coupledShare = refLen > 1e-4 ? std::min( 1.0, totalCoupled / refLen ) : 0.0;
    return m;
}

} // namespace

json PnsSession::cmdRouteDiffPair( const json& req )
{
    ensureLoaded();

    std::string pNetName, nNetName;
    if( !extractTempDiffPair( req, pNetName, nNetName ) )
    {
        if( req.contains( "p_net" ) && req["p_net"].is_string()
            && req.contains( "n_net" ) && req["n_net"].is_string() )
        {
            pNetName = req["p_net"].get<std::string>();
            nNetName = req["n_net"].get<std::string>();
        }
        else
        {
            throw std::runtime_error(
                    "'route_diff_pair' requires 'diff_pair_nets': [p_net, n_net] or 'p_net'+'n_net'" );
        }
    }

    NETINFO_ITEM* pNi = m_board->FindNet( wxString::FromUTF8( pNetName ) );
    NETINFO_ITEM* nNi = m_board->FindNet( wxString::FromUTF8( nNetName ) );
    if( !pNi )
        throw std::runtime_error( "Unknown P net: '" + pNetName + "'" );
    if( !nNi )
        throw std::runtime_error( "Unknown N net: '" + nNetName + "'" );

    int pCode = pNi->GetNetCode();
    int nCode = nNi->GetNetCode();

    struct ScopedTempPairGuard
    {
        PNS_HEADLESS_IFACE* iface;
        ~ScopedTempPairGuard()
        {
            if( iface )
                iface->ClearTempDiffPair();
        }
    } tempPairGuard{ m_iface.get() };
    if( m_iface )
        m_iface->SetTempDiffPair( pNetName, nNetName );

    std::string modeStr = req.value( "mode", std::string( "shove" ) );
    double      widthMm = req.value( "width_mm", 0.0 );
    double      diffPairGapMm = req.value( "diff_pair_gap_mm", 0.0 );
    double      viaDiaMm = req.value( "via_diameter_mm", 0.0 );
    double      viaDrillMm = req.value( "via_drill_mm", 0.0 );
    double      maxSkewMm = req.value( "max_skew_mm", 0.0 );
    bool        allowSingleEndedTerminals = req.value( "allow_single_ended_terminals", true );
    double      maxTerminalLenMm = req.value( "max_terminal_length_mm", 6.0 );
    bool        lockOnSuccess = req.value( "lock_on_success", false );
    bool        guardRegression = req.value( "guard_regression", true );
    m_activeRoutingOpts = req;
    m_activeViaType = parseViaType( req.value( "via_type", std::string( "through" ) ) );

    std::vector<PCB_LAYER_ID> preferLayers = req.contains( "prefer_layers" )
                                                     ? parseLayerList( *m_board, req["prefer_layers"] )
                                                     : std::vector<PCB_LAYER_ID>{};

    const BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    const NETCLASS*              nc = pNi->GetNetClass();
    double effWidthMm = widthMm > 0.0
                                ? widthMm
                                : mmFromNm( nc && nc->GetDiffPairWidth() > 0
                                                    ? nc->GetDiffPairWidth()
                                                    : bds.GetCurrentDiffPairWidth() );
    double effGapMm = diffPairGapMm > 0.0
                              ? diffPairGapMm
                              : mmFromNm( nc && nc->GetDiffPairGap() > 0
                                                  ? nc->GetDiffPairGap()
                                                  : bds.GetCurrentDiffPairGap() );
    if( effWidthMm <= 0.0 )
        effWidthMm = 0.20;
    if( effGapMm <= 0.0 )
        effGapMm = 0.15;
    double maxCenterDistMm = effWidthMm + effGapMm + 0.30;

    TrackSnapshot beforeSnap = takeTrackSnapshot();
    DrcRunSummary drcBefore = guardRegression ? runDrcInternal( false, false, true ) : DrcRunSummary{};
    int           drcErrorsBefore = drcBefore.errorCount;

    int                     coupledHops = 0;
    int                     singleEndedHops = 0;
    std::set<std::string>   triedPairedKeys;
    std::set<std::string>   triedSingleKeys;
    std::string             lastMessage;

    auto edgeKey = []( const OpenRecord& o ) {
        return o.netName + ":" + o.from.label + "->" + o.to.label;
    };

    const double pairProximityNm = static_cast<double>( nmFromMm( 8.0 ) );

    for( int step = 0; step < 24; ++step )
    {
        m_board->BuildConnectivity();
        m_handles.syncTracksAndVias( *m_board );
        m_handles.refreshOpens( *m_board );

        std::vector<OpenRecord> opensP, opensN;
        for( const OpenRecord& o : m_handles.opens() )
        {
            if( o.netCode == pCode )
                opensP.push_back( o );
            else if( o.netCode == nCode )
                opensN.push_back( o );
        }
        if( opensP.empty() && opensN.empty() )
            break;

        // Match paired hops between P and N opens whose endpoints are co-located.
        struct PairedHop
        {
            OpenRecord pOpen;
            OpenRecord nOpen;
            double     trunkLenMm;
            double     endpointProxNm;
        };
        std::vector<PairedHop> pairedHops;
        for( const OpenRecord& po : opensP )
        {
            const OpenRecord* bestNo = nullptr;
            double            bestProx = pairProximityNm * 2.0;
            for( const OpenRecord& no : opensN )
            {
                double dDirect = ( po.from.pos - no.from.pos ).EuclideanNorm()
                                 + ( po.to.pos - no.to.pos ).EuclideanNorm();
                double dSwap = ( po.from.pos - no.to.pos ).EuclideanNorm()
                               + ( po.to.pos - no.from.pos ).EuclideanNorm();
                double d = std::min( dDirect, dSwap );
                if( d < bestProx )
                {
                    bestProx = d;
                    bestNo = &no;
                }
            }
            if( bestNo )
            {
                std::string k = edgeKey( po ) + "|" + edgeKey( *bestNo );
                if( !triedPairedKeys.count( k ) )
                {
                    pairedHops.push_back( { po, *bestNo,
                                            std::max( po.distanceMm, bestNo->distanceMm ),
                                            bestProx } );
                }
            }
        }

        // Longest trunk first so main coupled corridor lays down before short terminal branches.
        std::sort( pairedHops.begin(), pairedHops.end(),
                   []( const PairedHop& a, const PairedHop& b ) {
                       if( std::abs( a.trunkLenMm - b.trunkLenMm ) > 0.1 )
                           return a.trunkLenMm > b.trunkLenMm;
                       return a.endpointProxNm < b.endpointProxNm;
                   } );

        bool madeProgress = false;
        auto sharedLayersFor = [&]( const ResolvedAnchor& a, const ResolvedAnchor& b ) {
            std::vector<PCB_LAYER_ID> shared;
            for( PCB_LAYER_ID la : a.layers )
            {
                if( !preferLayers.empty()
                    && std::find( preferLayers.begin(), preferLayers.end(), la ) == preferLayers.end() )
                    continue;
                if( std::find( b.layers.begin(), b.layers.end(), la ) != b.layers.end()
                    && std::find( shared.begin(), shared.end(), la ) == shared.end() )
                {
                    shared.push_back( la );
                }
            }
            return shared;
        };

        auto routeSinglePreferSameLayer = [&]( const ResolvedAnchor& fromA,
                                               const ResolvedAnchor& toA,
                                               PnsExecResult& resOut ) -> bool {
            auto shared = sharedLayersFor( fromA, toA );
            if( !shared.empty() )
            {
                if( routeSingleOpenWithFallback( fromA, toA, modeStr, false, shared, effWidthMm,
                                                 0.0, viaDiaMm, viaDrillMm, resOut, nullptr ) )
                    return true;
            }
            return routeSingleOpenWithFallback( fromA, toA, modeStr, false, preferLayers,
                                                effWidthMm, 0.0, viaDiaMm, viaDrillMm, resOut,
                                                nullptr );
        };

        if( !pairedHops.empty() )
        {
            const PairedHop& hop = pairedHops.front();
            triedPairedKeys.insert( edgeKey( hop.pOpen ) + "|" + edgeKey( hop.nOpen ) );

            auto          shared = sharedLayersFor( hop.pOpen.from, hop.pOpen.to );
            PnsExecResult execRes;
            bool          ok = false;
            // Try planar same-layer coupled route first when both ends share a preferred layer
            if( !shared.empty() )
            {
                ok = routeSingleOpenWithFallback(
                        hop.pOpen.from, hop.pOpen.to, modeStr, true, shared, widthMm,
                        diffPairGapMm, viaDiaMm, viaDrillMm, execRes, nullptr );
                if( !ok )
                {
                    ok = routeSingleOpenWithFallback(
                            hop.nOpen.from, hop.nOpen.to, modeStr, true, shared, widthMm,
                            diffPairGapMm, viaDiaMm, viaDrillMm, execRes, nullptr );
                }
            }
            if( !ok )
            {
                ok = routeSingleOpenWithFallback(
                        hop.pOpen.from, hop.pOpen.to, modeStr, true, preferLayers, widthMm,
                        diffPairGapMm, viaDiaMm, viaDrillMm, execRes, nullptr );
                if( !ok )
                {
                    ok = routeSingleOpenWithFallback(
                            hop.nOpen.from, hop.nOpen.to, modeStr, true, preferLayers, widthMm,
                            diffPairGapMm, viaDiaMm, viaDrillMm, execRes, nullptr );
                }
            }

            if( ok )
            {
                coupledHops++;
                madeProgress = true;
            }
            else
            {
                lastMessage = execRes.message;
                if( allowSingleEndedTerminals && hop.trunkLenMm <= maxTerminalLenMm )
                {
                    PnsExecResult seP, seN;
                    bool          okP = routeSinglePreferSameLayer( hop.pOpen.from, hop.pOpen.to, seP );
                    bool          okN = routeSinglePreferSameLayer( hop.nOpen.from, hop.nOpen.to, seN );
                    if( okP )
                        singleEndedHops++;
                    if( okN )
                        singleEndedHops++;
                    if( okP || okN )
                        madeProgress = true;
                }
            }
        }
        else if( allowSingleEndedTerminals )
        {
            std::vector<OpenRecord> singles;
            singles.insert( singles.end(), opensP.begin(), opensP.end() );
            singles.insert( singles.end(), opensN.begin(), opensN.end() );
            std::sort( singles.begin(), singles.end(),
                       []( const OpenRecord& a, const OpenRecord& b ) {
                           return a.distanceMm < b.distanceMm;
                       } );
            for( const OpenRecord& so : singles )
            {
                std::string k = edgeKey( so );
                if( triedSingleKeys.count( k ) )
                    continue;
                triedSingleKeys.insert( k );
                PnsExecResult seRes;
                if( routeSinglePreferSameLayer( so.from, so.to, seRes ) )
                {
                    singleEndedHops++;
                    madeProgress = true;
                    break;
                }
                lastMessage = seRes.message;
            }
        }

        if( !madeProgress )
            break;
    }

    m_board->BuildConnectivity();
    m_handles.syncTracksAndVias( *m_board );
    m_handles.refreshOpens( *m_board );

    PairCopperMetrics metrics = measurePairCopper( *m_board, pCode, nCode, maxCenterDistMm );
    bool              skewTuned = false;

    // Intra-pair skew tuning when both nets are complete and over max_skew_mm
    if( metrics.openP == 0 && metrics.openN == 0 && maxSkewMm > 0.0
        && std::abs( metrics.lengthPMm - metrics.lengthNMm ) > maxSkewMm + 0.02 )
    {
        double spacingMm = std::max( 0.50, effWidthMm * 2.5 );
        auto   tryTuneMode = [&]( const std::string& tuneMode ) {
            for( int pass = 0; pass < 4; ++pass )
            {
                metrics = measurePairCopper( *m_board, pCode, nCode, maxCenterDistMm );
                double curSkew = std::abs( metrics.lengthPMm - metrics.lengthNMm );
                if( curSkew <= maxSkewMm + 0.02 )
                    break;

                int         shorterCode = ( metrics.lengthPMm < metrics.lengthNMm ) ? pCode : nCode;
                double      partnerLen = std::max( metrics.lengthPMm, metrics.lengthNMm );
                double      shorterLen = std::min( metrics.lengthPMm, metrics.lengthNMm );

                m_handles.syncTracksAndVias( *m_board );
                struct SegCand
                {
                    std::string handle;
                    double      lenMm;
                };
                std::vector<SegCand> segs;
                for( PCB_TRACK* tr : m_board->Tracks() )
                {
                    if( tr->GetNetCode() != shorterCode || tr->Type() != PCB_TRACE_T || tr->IsLocked() )
                        continue;
                    double l = mmFromNm( static_cast<int64_t>( std::llround( tr->GetLength() ) ) );
                    if( l < 0.8 )
                        continue;
                    std::string h = m_handles.handleForItem( tr );
                    if( !h.empty() )
                        segs.push_back( { h, l } );
                }
                std::sort( segs.begin(), segs.end(),
                           []( const SegCand& a, const SegCand& b ) { return a.lenMm > b.lenMm; } );
                if( segs.size() > 6 )
                    segs.resize( 6 );

                bool improvedThisPass = false;
                for( const SegCand& sc : segs )
                {
                    TrackSnapshot tuneSnap = takeTrackSnapshot();
                    int           drcBeforeTune = guardRegression
                                                          ? runDrcInternal( false, false, true ).errorCount
                                                          : 0;
                    json tuneReq{
                        { "cmd", "tune_length" },
                        { "handle", sc.handle },
                        { "mode", tuneMode },
                        { "diff_pair_nets", { pNetName, nNetName } },
                        { "diff_pair_gap_mm", effGapMm },
                        { "max_amplitude_mm", 1.5 },
                        { "spacing_mm", spacingMm }
                    };
                    if( tuneMode == "diff_pair_skew" )
                        tuneReq["target_skew_mm"] = 0.0;
                    else
                        tuneReq["target_length_mm"] = round3( partnerLen );

                    json tuneRes;
                    try
                    {
                        tuneRes = cmdTuneLength( tuneReq );
                    }
                    catch( ... )
                    {
                        restoreTrackSnapshot( tuneSnap );
                        continue;
                    }
                    if( !tuneRes.value( "success", false ) )
                    {
                        restoreTrackSnapshot( tuneSnap );
                        continue;
                    }

                    PairCopperMetrics afterM = measurePairCopper( *m_board, pCode, nCode, maxCenterDistMm );
                    double            afterSkew = std::abs( afterM.lengthPMm - afterM.lengthNMm );
                    double            afterShorter = ( shorterCode == pCode ) ? afterM.lengthPMm : afterM.lengthNMm;

                    // On multipoint nets, single-mode tuning targets the clicked sub-chain; retry once on overshoot.
                    if( tuneMode == "single" && afterM.openP == 0 && afterM.openN == 0
                        && afterShorter > partnerLen + maxSkewMm && tuneRes.contains( "tuned_length_mm" ) )
                    {
                        double added = afterShorter - shorterLen;
                        double origChain = tuneRes["tuned_length_mm"].get<double>() - added;
                        double exactTarget = origChain + ( partnerLen - shorterLen );
                        if( exactTarget > origChain + 0.05 )
                        {
                            restoreTrackSnapshot( tuneSnap );
                            tuneReq["target_length_mm"] = round3( exactTarget );
                            try
                            {
                                tuneRes = cmdTuneLength( tuneReq );
                                afterM = measurePairCopper( *m_board, pCode, nCode, maxCenterDistMm );
                                afterSkew = std::abs( afterM.lengthPMm - afterM.lengthNMm );
                            }
                            catch( ... )
                            {
                                restoreTrackSnapshot( tuneSnap );
                                continue;
                            }
                        }
                    }

                    int drcAfterTune = guardRegression
                                               ? runDrcInternal( false, false, true ).errorCount
                                               : 0;
                    if( afterM.openP == 0 && afterM.openN == 0 && afterSkew < curSkew - 0.02
                        && drcAfterTune <= drcBeforeTune )
                    {
                        skewTuned = true;
                        improvedThisPass = true;
                        metrics = afterM;
                        break;
                    }
                    restoreTrackSnapshot( tuneSnap );
                }
                if( !improvedThisPass )
                    break;
            }
        };

        tryTuneMode( "diff_pair_skew" );
        metrics = measurePairCopper( *m_board, pCode, nCode, maxCenterDistMm );
        if( std::abs( metrics.lengthPMm - metrics.lengthNMm ) > maxSkewMm + 0.02 )
            tryTuneMode( "single" );
    }

    m_board->BuildConnectivity();
    m_handles.syncTracksAndVias( *m_board );
    m_handles.refreshOpens( *m_board );

    metrics = measurePairCopper( *m_board, pCode, nCode, maxCenterDistMm );
    DrcRunSummary drcAfter = guardRegression ? runDrcInternal( false, false, true ) : drcBefore;
    int           drcErrorsAfter = drcAfter.errorCount;

    bool        complete = ( metrics.openP == 0 && metrics.openN == 0 );
    bool        drcOk = !guardRegression || ( drcErrorsAfter <= drcErrorsBefore );
    bool        success = complete && drcOk;
    std::string failReason;

    if( !complete )
    {
        failReason = "Incomplete pair (" + pNetName + " opens=" + std::to_string( metrics.openP )
                     + ", " + nNetName + " opens=" + std::to_string( metrics.openN ) + ")"
                     + ( lastMessage.empty() ? "" : ( ": " + lastMessage ) );
    }
    else if( !drcOk )
    {
        failReason = "Regression guard triggered: DRC errors increased from "
                     + std::to_string( drcErrorsBefore ) + " to " + std::to_string( drcErrorsAfter );
    }

    if( !success && guardRegression )
    {
        restoreTrackSnapshot( beforeSnap );
        m_board->BuildConnectivity();
        m_handles.syncTracksAndVias( *m_board );
        m_handles.refreshOpens( *m_board );
        metrics = measurePairCopper( *m_board, pCode, nCode, maxCenterDistMm );
    }
    else if( success && lockOnSuccess )
    {
        for( PCB_TRACK* tr : m_board->Tracks() )
        {
            if( tr->GetNetCode() == pCode || tr->GetNetCode() == nCode )
                tr->SetLocked( true );
        }
        resyncWorld();
    }

    return json{
        { "ok", true },
        { "success", success },
        { "p_net", pNetName },
        { "n_net", nNetName },
        { "open_count_p", metrics.openP },
        { "open_count_n", metrics.openN },
        { "length_p_mm", round3( metrics.lengthPMm ) },
        { "length_n_mm", round3( metrics.lengthNMm ) },
        { "skew_mm", round3( std::abs( metrics.lengthPMm - metrics.lengthNMm ) ) },
        { "vias_p", metrics.viasP },
        { "vias_n", metrics.viasN },
        { "layers_p", metrics.layersP },
        { "layers_n", metrics.layersN },
        { "coupled_mm", round3( metrics.coupledMm ) },
        { "coupled_share", round3( metrics.coupledShare ) },
        { "coupled_hops", coupledHops },
        { "single_ended_hops", singleEndedHops },
        { "skew_tuned", skewTuned },
        { "drc_errors_before", drcErrorsBefore },
        { "drc_errors_after", drcErrorsAfter },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) },
        { "message", success ? "Routed differential pair" : failReason }
    };
}
