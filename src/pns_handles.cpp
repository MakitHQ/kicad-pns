/*
 * Semantic short handle registry and copper-island anchor resolver.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include "pns_handles.h"

#include <base_units.h>
#include <board.h>
#include <board_connected_item.h>
#include <connectivity/connectivity_algo.h>
#include <connectivity/connectivity_data.h>
#include <connectivity/connectivity_items.h>
#include <footprint.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <ratsnest/ratsnest_data.h>
#include <zone.h>

#include <algorithm>
#include <cmath>
#include <limits>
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

std::vector<PCB_LAYER_ID> copperLayersOf( const BOARD& board, const BOARD_CONNECTED_ITEM* item )
{
    std::vector<PCB_LAYER_ID> out;
    if( !item )
        return out;

    LSET enabledCu = board.GetEnabledLayers() & LSET::AllCuMask();

    if( item->Type() == PCB_VIA_T )
    {
        const PCB_VIA* via = static_cast<const PCB_VIA*>( item );
        LSET           vset = via->GetLayerSet() & enabledCu;
        for( PCB_LAYER_ID lid : vset.Seq() )
            out.push_back( lid );
    }
    else if( item->Type() == PCB_PAD_T )
    {
        const PAD* pad = static_cast<const PAD*>( item );
        LSET       pset = pad->GetLayerSet() & enabledCu;
        for( PCB_LAYER_ID lid : pset.Seq() )
            out.push_back( lid );
    }
    else if( item->Type() == PCB_TRACE_T || item->Type() == PCB_ARC_T )
    {
        PCB_LAYER_ID lid = item->GetLayer();
        if( enabledCu[lid] )
            out.push_back( lid );
    }
    else if( item->Type() == PCB_ZONE_T )
    {
        const ZONE* z = static_cast<const ZONE*>( item );
        LSET        zset = z->GetLayerSet() & enabledCu;
        for( PCB_LAYER_ID lid : zset.Seq() )
            out.push_back( lid );
    }

    return out;
}

std::string padRefPin( const PAD* pad )
{
    if( !pad )
        return "";
    FOOTPRINT* fp = pad->GetParentFootprint();
    std::string ref = fp ? fp->GetReference().ToStdString() : "?";
    return ref + "." + pad->GetNumber().ToStdString();
}

ResolvedAnchor anchorFromCnNode( BOARD& board, const HandleRegistry& reg,
                                 const std::shared_ptr<const CN_ANCHOR>& cnAnchor,
                                 const VECTOR2I& fallbackPos, int netCode,
                                 const std::string& netName )
{
    ResolvedAnchor out;
    out.pos = cnAnchor ? cnAnchor->Pos() : fallbackPos;
    out.netCode = netCode;
    out.netName = netName;

    BOARD_CONNECTED_ITEM* parent = cnAnchor ? cnAnchor->Parent() : nullptr;
    out.item = parent;

    if( !parent )
    {
        out.kind = "point";
        char buf[64];
        std::snprintf( buf, sizeof( buf ), "(%.2f,%.2f)", mmFromNm( out.pos.x ), mmFromNm( out.pos.y ) );
        out.label = buf;
        LSET enabledCu = board.GetEnabledLayers() & LSET::AllCuMask();
        for( PCB_LAYER_ID lid : enabledCu.Seq() )
            out.layers.push_back( lid );
        return out;
    }

    out.layers = copperLayersOf( board, parent );

    if( parent->Type() == PCB_PAD_T )
    {
        const PAD* pad = static_cast<const PAD*>( parent );
        out.kind = "pad";
        out.label = padRefPin( pad );
        out.handle = out.label;
    }
    else if( parent->Type() == PCB_VIA_T )
    {
        out.kind = "via";
        out.handle = reg.handleForItem( parent );
        out.label = out.handle.empty() ? "via" : out.handle;
    }
    else if( parent->Type() == PCB_TRACE_T || parent->Type() == PCB_ARC_T )
    {
        out.kind = "track";
        out.handle = reg.handleForItem( parent );
        out.label = out.handle.empty() ? "track" : out.handle;
    }
    else if( parent->Type() == PCB_ZONE_T )
    {
        out.kind = "zone";
        out.label = "ZONE(" + netName + ")";
    }
    else
    {
        out.kind = "item";
        out.label = parent->GetClass().ToStdString();
    }

    return out;
}

} // namespace

void HandleRegistry::clear()
{
    m_nextTrackIdx = 0;
    m_nextViaIdx = 0;
    m_uuidToHandle.clear();
    m_handleToUuid.clear();
    m_explicitDiffPartners.clear();
    m_opens.clear();
    m_openIndex.clear();
    m_drcs.clear();
    m_drcIndex.clear();
}

void HandleRegistry::syncTracksAndVias( BOARD& board )
{
    std::unordered_set<std::string> liveUuids;
    liveUuids.reserve( board.Tracks().size() * 2 + 16 );

    // Deterministic ordering for newly-seen tracks/vias so handle assignment is reproducible.
    std::vector<PCB_TRACK*> newTracks;
    std::vector<PCB_VIA*>   newVias;

    for( PCB_TRACK* item : board.Tracks() )
    {
        std::string uuid = item->m_Uuid.AsStdString();
        liveUuids.insert( uuid );
        if( m_uuidToHandle.find( uuid ) == m_uuidToHandle.end() )
        {
            if( item->Type() == PCB_VIA_T )
                newVias.push_back( static_cast<PCB_VIA*>( item ) );
            else
                newTracks.push_back( item );
        }
    }

    // Prune deleted items from maps
    for( auto it = m_uuidToHandle.begin(); it != m_uuidToHandle.end(); )
    {
        if( liveUuids.find( it->first ) == liveUuids.end() )
        {
            m_handleToUuid.erase( it->second );
            it = m_uuidToHandle.erase( it );
        }
        else
        {
            ++it;
        }
    }

    auto trackLess = []( const PCB_TRACK* a, const PCB_TRACK* b ) {
        if( a->GetNetCode() != b->GetNetCode() )
            return a->GetNetCode() < b->GetNetCode();
        if( a->GetLayer() != b->GetLayer() )
            return a->GetLayer() < b->GetLayer();
        if( a->GetStart().x != b->GetStart().x )
            return a->GetStart().x < b->GetStart().x;
        if( a->GetStart().y != b->GetStart().y )
            return a->GetStart().y < b->GetStart().y;
        return a->m_Uuid < b->m_Uuid;
    };

    auto viaLess = []( const PCB_VIA* a, const PCB_VIA* b ) {
        if( a->GetNetCode() != b->GetNetCode() )
            return a->GetNetCode() < b->GetNetCode();
        if( a->GetPosition().x != b->GetPosition().x )
            return a->GetPosition().x < b->GetPosition().x;
        if( a->GetPosition().y != b->GetPosition().y )
            return a->GetPosition().y < b->GetPosition().y;
        return a->m_Uuid < b->m_Uuid;
    };

    std::sort( newTracks.begin(), newTracks.end(), trackLess );
    std::sort( newVias.begin(), newVias.end(), viaLess );

    for( PCB_TRACK* tr : newTracks )
    {
        std::string uuid = tr->m_Uuid.AsStdString();
        std::string h = "S" + std::to_string( m_nextTrackIdx++ );
        m_uuidToHandle[uuid] = h;
        m_handleToUuid[h] = uuid;
    }

    for( PCB_VIA* v : newVias )
    {
        std::string uuid = v->m_Uuid.AsStdString();
        std::string h = "V" + std::to_string( m_nextViaIdx++ );
        m_uuidToHandle[uuid] = h;
        m_handleToUuid[h] = uuid;
    }
}

void HandleRegistry::setExplicitDiffPairs(
        const std::vector<std::pair<std::string, std::string>>& pairs )
{
    m_explicitDiffPartners.clear();
    for( const auto& [pNet, nNet] : pairs )
    {
        if( pNet.empty() || nNet.empty() || pNet == nNet )
            continue;
        m_explicitDiffPartners[pNet] = nNet;
        m_explicitDiffPartners[nNet] = pNet;
    }
}

void HandleRegistry::clearExplicitDiffPairs()
{
    m_explicitDiffPartners.clear();
}

std::string HandleRegistry::findCoupledDiffPairNet( const BOARD& board,
                                                    const std::string& netName ) const
{
    if( netName.empty() )
        return "";

    auto it = m_explicitDiffPartners.find( netName );
    if( it != m_explicitDiffPartners.end() )
    {
        if( board.FindNet( wxString::FromUTF8( it->second ) ) != nullptr )
            return it->second;
    }

    return findCoupledDiffPairNetBySuffix( board, netName );
}

std::string HandleRegistry::findCoupledDiffPairNetBySuffix( const BOARD& board,
                                                            const std::string& netName )
{
    if( netName.empty() )
        return "";

    static const std::vector<std::pair<std::string, std::string>> pairs = {
        { "_P", "_N" },   { "_N", "_P" },
        { "+", "-" },     { "-", "+" },
        { "_POS", "_NEG" }, { "_NEG", "_POS" },
        { "_DP", "_DN" }, { "_DN", "_DP" },
        { "P", "N" },     { "N", "P" }
    };

    for( const auto& [suf, opp] : pairs )
    {
        if( netName.size() > suf.size()
            && netName.compare( netName.size() - suf.size(), suf.size(), suf ) == 0 )
        {
            // Avoid matching bare "P"/"N" on words like "EN" or "IN" unless preceded by digit or separator
            if( suf.size() == 1 && ( suf == "P" || suf == "N" ) )
            {
                char prev = netName[netName.size() - 2];
                if( prev != '_' && prev != '-' && !std::isdigit( static_cast<unsigned char>( prev ) ) )
                    continue;
            }

            std::string candidate = netName.substr( 0, netName.size() - suf.size() ) + opp;
            if( board.FindNet( wxString::FromUTF8( candidate ) ) != nullptr )
                return candidate;
        }
    }

    return "";
}

void HandleRegistry::refreshOpens( BOARD& board )
{
    syncTracksAndVias( board );

    m_opens.clear();
    m_openIndex.clear();

    auto conn = board.GetConnectivity();
    if( !conn )
        return;

    std::vector<OpenRecord> list;

    for( const auto& [code, netItem] : board.GetNetInfo().NetsByNetcode() )
    {
        if( code <= 0 || !netItem )
            continue;

        RN_NET* rn = conn->GetRatsnestForNet( code );
        if( !rn )
            continue;

        std::string netName = netItem->GetNetname().ToStdString();
        std::string coupled = findCoupledDiffPairNet( board, netName );

        for( const CN_EDGE& edge : rn->GetEdges() )
        {
            OpenRecord rec;
            rec.netCode = code;
            rec.netName = netName;
            rec.isDiffPair = !coupled.empty();
            rec.coupledNet = coupled;

            VECTOR2I a = edge.GetSourcePos();
            VECTOR2I b = edge.GetTargetPos();
            rec.from = anchorFromCnNode( board, *this, edge.GetSourceNode(), a, code, netName );
            rec.to = anchorFromCnNode( board, *this, edge.GetTargetNode(), b, code, netName );
            rec.distanceMm = mmFromNm( static_cast<int64_t>( std::llround( ( b - a ).EuclideanNorm() ) ) );
            list.push_back( std::move( rec ) );
        }
    }

    // Prioritize: diff-pair opens first, then shorter repair distances (often almost-finished stubs),
    // with deterministic tie-breakers.
    std::sort( list.begin(), list.end(), []( const OpenRecord& a, const OpenRecord& b ) {
        if( a.isDiffPair != b.isDiffPair )
            return a.isDiffPair > b.isDiffPair;
        if( std::abs( a.distanceMm - b.distanceMm ) > 0.05 )
            return a.distanceMm < b.distanceMm;
        if( a.netName != b.netName )
            return a.netName < b.netName;
        if( a.from.pos.x != b.from.pos.x )
            return a.from.pos.x < b.from.pos.x;
        return a.from.pos.y < b.from.pos.y;
    } );

    m_opens.reserve( list.size() );
    for( size_t i = 0; i < list.size(); ++i )
    {
        list[i].id = "OPEN_" + std::to_string( i );
        m_openIndex[list[i].id] = i;
        m_opens.push_back( std::move( list[i] ) );
    }
}

void HandleRegistry::setDrcRecords( std::vector<DrcRecord> records )
{
    m_drcs.clear();
    m_drcIndex.clear();
    m_drcs.reserve( records.size() );

    for( size_t i = 0; i < records.size(); ++i )
    {
        records[i].id = "DRC_" + std::to_string( i );
        m_drcIndex[records[i].id] = i;
        m_drcs.push_back( std::move( records[i] ) );
    }
}

std::string HandleRegistry::handleForItem( const BOARD_CONNECTED_ITEM* item ) const
{
    if( !item )
        return "";
    if( item->Type() == PCB_PAD_T )
        return padRefPin( static_cast<const PAD*>( item ) );
    return handleForUuid( item->m_Uuid.AsStdString() );
}

std::string HandleRegistry::handleForUuid( const std::string& uuid ) const
{
    auto it = m_uuidToHandle.find( uuid );
    return it != m_uuidToHandle.end() ? it->second : "";
}

std::string HandleRegistry::uuidForHandle( const std::string& handle ) const
{
    auto it = m_handleToUuid.find( handle );
    return it != m_handleToUuid.end() ? it->second : "";
}

PCB_TRACK* HandleRegistry::findTrackOrViaByHandle( BOARD& board, const std::string& handleOrUuid ) const
{
    std::string targetUuid = uuidForHandle( handleOrUuid );
    if( targetUuid.empty() )
        targetUuid = handleOrUuid;

    for( PCB_TRACK* item : board.Tracks() )
    {
        if( item->m_Uuid.AsStdString() == targetUuid )
            return item;
    }
    return nullptr;
}

PAD* HandleRegistry::findPadByRefPin( BOARD& board, const std::string& refPin,
                                      const VECTOR2I* hintPos ) const
{
    auto dot = refPin.find( '.' );
    if( dot == std::string::npos || dot == 0 || dot + 1 >= refPin.size() )
        return nullptr;

    std::string ref = refPin.substr( 0, dot );
    std::string pin = refPin.substr( dot + 1 );

    int explicitIdx = -1;
    auto hash = pin.find( '#' );
    if( hash != std::string::npos )
    {
        try
        {
            explicitIdx = std::stoi( pin.substr( hash + 1 ) );
        }
        catch( ... )
        {
            explicitIdx = -1;
        }
        pin = pin.substr( 0, hash );
    }

    std::vector<PAD*> matches;
    for( FOOTPRINT* fp : board.Footprints() )
    {
        if( fp->GetReference().ToStdString() != ref )
            continue;
        for( PAD* pad : fp->Pads() )
        {
            if( pad->GetNumber().ToStdString() == pin )
                matches.push_back( pad );
        }
    }

    if( matches.empty() )
        return nullptr;

    if( explicitIdx >= 1 && explicitIdx <= static_cast<int>( matches.size() ) )
        return matches[explicitIdx - 1];

    if( hintPos && matches.size() > 1 )
    {
        PAD*   best = matches[0];
        double bestDist = ( best->GetPosition() - *hintPos ).EuclideanNorm();
        for( size_t i = 1; i < matches.size(); ++i )
        {
            double d = ( matches[i]->GetPosition() - *hintPos ).EuclideanNorm();
            if( d < bestDist )
            {
                bestDist = d;
                best = matches[i];
            }
        }
        return best;
    }

    return matches[0];
}

const OpenRecord* HandleRegistry::findOpen( const std::string& openId ) const
{
    auto it = m_openIndex.find( openId );
    if( it == m_openIndex.end() )
        return nullptr;
    return &m_opens[it->second];
}

const DrcRecord* HandleRegistry::findDrc( const std::string& drcId ) const
{
    auto it = m_drcIndex.find( drcId );
    if( it == m_drcIndex.end() )
        return nullptr;
    return &m_drcs[it->second];
}

ResolvedAnchor HandleRegistry::resolveAnchor( BOARD& board, const json& spec, int hintNetCode,
                                              const VECTOR2I* towardsPos ) const
{
    auto fromTrackOrVia = [&]( PCB_TRACK* item, const std::string& rawHandle ) -> ResolvedAnchor {
        ResolvedAnchor out;
        out.item = item;
        out.netCode = item->GetNetCode();
        out.netName = item->GetNetname().ToStdString();
        out.layers = copperLayersOf( board, item );
        out.handle = handleForItem( item );
        if( out.handle.empty() )
            out.handle = rawHandle;
        out.label = out.handle;

        if( item->Type() == PCB_VIA_T )
        {
            out.kind = "via";
            out.pos = item->GetPosition();
        }
        else
        {
            out.kind = "track";
            VECTOR2I a = item->GetStart();
            VECTOR2I b = item->GetEnd();
            if( towardsPos )
            {
                double da = ( a - *towardsPos ).EuclideanNorm();
                double db = ( b - *towardsPos ).EuclideanNorm();
                out.pos = ( da <= db ) ? a : b;
            }
            else
            {
                out.pos = ( a + b ) / 2;
            }
        }
        return out;
    };

    auto fromPad = [&]( PAD* pad ) -> ResolvedAnchor {
        ResolvedAnchor out;
        out.item = pad;
        out.pos = pad->GetPosition();
        out.netCode = pad->GetNetCode();
        out.netName = pad->GetNetname().ToStdString();
        out.layers = copperLayersOf( board, pad );
        out.kind = "pad";
        out.label = padRefPin( pad );
        out.handle = out.label;
        return out;
    };

    if( spec.is_string() )
    {
        std::string s = spec.get<std::string>();
        if( PAD* pad = findPadByRefPin( board, s, towardsPos ) )
            return fromPad( pad );

        if( PCB_TRACK* tr = findTrackOrViaByHandle( board, s ) )
            return fromTrackOrVia( tr, s );

        throw std::runtime_error( "Anchor not found: '" + s
                                  + "'. Use a pad like \"U3.12\", a track/via handle like \"S42\" or \"V7\", or [x_mm, y_mm]." );
    }

    if( spec.is_array() && spec.size() >= 2 )
    {
        ResolvedAnchor out;
        out.pos = VECTOR2I( nmFromMm( spec[0].get<double>() ), nmFromMm( spec[1].get<double>() ) );
        out.kind = "point";
        char buf[64];
        std::snprintf( buf, sizeof( buf ), "(%.2f,%.2f)", spec[0].get<double>(), spec[1].get<double>() );
        out.label = buf;

        if( spec.size() >= 3 && !spec[2].is_null() )
        {
            out.layers.push_back( parseLayerId( board, spec[2] ) );
        }
        else
        {
            LSET enabledCu = board.GetEnabledLayers() & LSET::AllCuMask();
            for( PCB_LAYER_ID lid : enabledCu.Seq() )
                out.layers.push_back( lid );
        }

        // Snap metadata to matching pad/via/track if one sits directly at pos
        int tol = nmFromMm( 0.15 );
        for( FOOTPRINT* fp : board.Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( hintNetCode > 0 && pad->GetNetCode() != hintNetCode )
                    continue;
                if( ( pad->GetPosition() - out.pos ).EuclideanNorm() <= tol )
                {
                    out.item = pad;
                    out.netCode = pad->GetNetCode();
                    out.netName = pad->GetNetname().ToStdString();
                    out.label = padRefPin( pad );
                    out.handle = out.label;
                    out.kind = "pad";
                    if( spec.size() < 3 )
                        out.layers = copperLayersOf( board, pad );
                    return out;
                }
            }
        }
        for( PCB_TRACK* tr : board.Tracks() )
        {
            if( hintNetCode > 0 && tr->GetNetCode() != hintNetCode )
                continue;
            if( tr->HitTest( out.pos, tol ) )
            {
                out.item = tr;
                out.netCode = tr->GetNetCode();
                out.netName = tr->GetNetname().ToStdString();
                out.handle = handleForItem( tr );
                out.kind = ( tr->Type() == PCB_VIA_T ) ? "via" : "track";
                if( spec.size() < 3 )
                    out.layers = copperLayersOf( board, tr );
                return out;
            }
        }

        if( hintNetCode > 0 )
        {
            out.netCode = hintNetCode;
            if( NETINFO_ITEM* n = board.FindNet( hintNetCode ) )
                out.netName = n->GetNetname().ToStdString();
        }
        return out;
    }

    if( spec.is_object() )
    {
        if( spec.contains( "pad" ) && spec["pad"].is_string() )
            return resolveAnchor( board, spec["pad"], hintNetCode, towardsPos );
        if( spec.contains( "handle" ) && spec["handle"].is_string() )
            return resolveAnchor( board, spec["handle"], hintNetCode, towardsPos );
        if( spec.contains( "x_mm" ) && spec.contains( "y_mm" ) )
        {
            json arr = json::array( { spec["x_mm"], spec["y_mm"] } );
            if( spec.contains( "layer" ) )
                arr.push_back( spec["layer"] );
            return resolveAnchor( board, arr, hintNetCode, towardsPos );
        }
        if( spec.contains( "x" ) && spec.contains( "y" ) )
        {
            json arr = json::array( { spec["x"], spec["y"] } );
            if( spec.contains( "layer" ) )
                arr.push_back( spec["layer"] );
            return resolveAnchor( board, arr, hintNetCode, towardsPos );
        }
    }

    throw std::runtime_error( "Invalid anchor format. Expected pad \"U3.12\", handle \"S42\"/\"V7\", [x_mm, y_mm], or {x_mm, y_mm, layer?}." );
}
