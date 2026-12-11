/*
 * Local 2.5D multi-layer grid A* pathfinder, weighted min-cut bottleneck
 * analyzer, and KiCad-native legal via landing-spot scanner.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include "pns_pathfinder.h"
#include "pns_headless_iface.h"

#include <pns_node.h>
#include <pns_router.h>
#include <pns_via.h>

#include <base_units.h>
#include <board.h>
#include <board_design_settings.h>
#include <footprint.h>
#include <geometry/seg.h>
#include <geometry/shape_poly_set.h>
#include <netclass.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <zone.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>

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

// Squared distance from point P to segment AB in double nm.
double pointToSegDistSq( double px, double py, double ax, double ay, double bx, double by )
{
    double dx = bx - ax;
    double dy = by - ay;
    double lenSq = dx * dx + dy * dy;
    if( lenSq < 1.0 )
    {
        double ex = px - ax;
        double ey = py - ay;
        return ex * ex + ey * ey;
    }
    double t = ( ( px - ax ) * dx + ( py - ay ) * dy ) / lenSq;
    t = std::clamp( t, 0.0, 1.0 );
    double cx = ax + t * dx;
    double cy = ay + t * dy;
    double ex = px - cx;
    double ey = py - cy;
    return ex * ex + ey * ey;
}

struct SoftItemEntry
{
    PCB_TRACK*   item = nullptr;
    std::string  handle;
    std::string  uuid;
    std::string  kind;
    std::string  net;
    int          netCode = 0;
    PCB_LAYER_ID layer = UNDEFINED_LAYER;
    bool         locked = false;
    int          netSegCount = 0;
};

struct GridModel
{
    int                       cols = 0;
    int                       rows = 0;
    int                       numLayers = 0;
    int                       stepNm = 0;
    VECTOR2I                  origin{ 0, 0 };
    std::vector<PCB_LAYER_ID> layers;
    std::unordered_map<int, int> layerToIdx;

    // Per (layer, y, x):
    //   hard[idx] == 1 => impassable (pad, hole, keepout, edge, locked track)
    //   soft[idx] >= 0 => index into softItems (first unlocked track/via at this cell)
    std::vector<uint8_t> hard;
    std::vector<int32_t> soft;
    std::unordered_map<size_t, std::vector<int32_t>> extraSoft;

    // Per (y, x):
    //   viaHard[xy] == 1 => cannot place through-via here due to hard obstacle on any layer
    //   viaSoft[xy] >= 0 => unlocked item index blocking a through-via here
    std::vector<uint8_t> viaHard;
    std::vector<int32_t> viaSoft;

    std::vector<SoftItemEntry> softItems;

    inline size_t cellIdx( int l, int x, int y ) const
    {
        return ( static_cast<size_t>( l ) * rows + y ) * cols + x;
    }

    inline size_t xyIdx( int x, int y ) const
    {
        return static_cast<size_t>( y ) * cols + x;
    }

    inline VECTOR2I cellCenter( int x, int y ) const
    {
        return VECTOR2I( origin.x + x * stepNm + stepNm / 2,
                         origin.y + y * stepNm + stepNm / 2 );
    }

    inline int clampX( int nmX ) const
    {
        int x = static_cast<int>( std::floor( static_cast<double>( nmX - origin.x ) / stepNm ) );
        return std::clamp( x, 0, cols - 1 );
    }

    inline int clampY( int nmY ) const
    {
        int y = static_cast<int>( std::floor( static_cast<double>( nmY - origin.y ) / stepNm ) );
        return std::clamp( y, 0, rows - 1 );
    }

    void markSoft( int l, int x, int y, int32_t softIdx )
    {
        size_t idx = cellIdx( l, x, y );
        if( soft[idx] < 0 )
            soft[idx] = softIdx;
        else if( soft[idx] != softIdx )
        {
            auto& vec = extraSoft[idx];
            if( std::find( vec.begin(), vec.end(), softIdx ) == vec.end() )
                vec.push_back( softIdx );
        }
    }

    void markCircleHard( int l, const VECTOR2I& c, int radiusNm )
    {
        int x0 = clampX( c.x - radiusNm );
        int x1 = clampX( c.x + radiusNm );
        int y0 = clampY( c.y - radiusNm );
        int y1 = clampY( c.y + radiusNm );
        double rSq = static_cast<double>( radiusNm ) * static_cast<double>( radiusNm );
        for( int y = y0; y <= y1; ++y )
        {
            for( int x = x0; x <= x1; ++x )
            {
                VECTOR2I p = cellCenter( x, y );
                double   dx = static_cast<double>( p.x - c.x );
                double   dy = static_cast<double>( p.y - c.y );
                if( dx * dx + dy * dy <= rSq )
                    hard[cellIdx( l, x, y )] = 1;
            }
        }
    }

    void markViaCircleHard( const VECTOR2I& c, int radiusNm )
    {
        int x0 = clampX( c.x - radiusNm );
        int x1 = clampX( c.x + radiusNm );
        int y0 = clampY( c.y - radiusNm );
        int y1 = clampY( c.y + radiusNm );
        double rSq = static_cast<double>( radiusNm ) * static_cast<double>( radiusNm );
        for( int y = y0; y <= y1; ++y )
        {
            for( int x = x0; x <= x1; ++x )
            {
                VECTOR2I p = cellCenter( x, y );
                double   dx = static_cast<double>( p.x - c.x );
                double   dy = static_cast<double>( p.y - c.y );
                if( dx * dx + dy * dy <= rSq )
                    viaHard[xyIdx( x, y )] = 1;
            }
        }
    }

    void markBoxHard( int l, const BOX2I& box, int inflateNm )
    {
        int x0 = clampX( box.GetLeft() - inflateNm );
        int x1 = clampX( box.GetRight() + inflateNm );
        int y0 = clampY( box.GetTop() - inflateNm );
        int y1 = clampY( box.GetBottom() + inflateNm );
        for( int y = y0; y <= y1; ++y )
            for( int x = x0; x <= x1; ++x )
                hard[cellIdx( l, x, y )] = 1;
    }

    void markViaBoxHard( const BOX2I& box, int inflateNm )
    {
        int x0 = clampX( box.GetLeft() - inflateNm );
        int x1 = clampX( box.GetRight() + inflateNm );
        int y0 = clampY( box.GetTop() - inflateNm );
        int y1 = clampY( box.GetBottom() + inflateNm );
        for( int y = y0; y <= y1; ++y )
            for( int x = x0; x <= x1; ++x )
                viaHard[xyIdx( x, y )] = 1;
    }

    void markSegment( int l, const VECTOR2I& a, const VECTOR2I& b, int radiusNm,
                      bool isHard, int32_t softIdx, int viaExtraNm )
    {
        int minX = std::min( a.x, b.x ) - radiusNm - viaExtraNm;
        int maxX = std::max( a.x, b.x ) + radiusNm + viaExtraNm;
        int minY = std::min( a.y, b.y ) - radiusNm - viaExtraNm;
        int maxY = std::max( a.y, b.y ) + radiusNm + viaExtraNm;

        int x0 = clampX( minX );
        int x1 = clampX( maxX );
        int y0 = clampY( minY );
        int y1 = clampY( maxY );

        double rSq = static_cast<double>( radiusNm ) * static_cast<double>( radiusNm );
        double vr = static_cast<double>( radiusNm + viaExtraNm );
        double vrSq = vr * vr;

        for( int y = y0; y <= y1; ++y )
        {
            for( int x = x0; x <= x1; ++x )
            {
                VECTOR2I p = cellCenter( x, y );
                double   dSq = pointToSegDistSq( p.x, p.y, a.x, a.y, b.x, b.y );
                if( dSq <= rSq )
                {
                    if( isHard )
                        hard[cellIdx( l, x, y )] = 1;
                    else if( softIdx >= 0 )
                        markSoft( l, x, y, softIdx );
                }
                if( dSq <= vrSq )
                {
                    size_t xy = xyIdx( x, y );
                    if( isHard )
                        viaHard[xy] = 1;
                    else if( softIdx >= 0 && viaSoft[xy] < 0 )
                        viaSoft[xy] = softIdx;
                }
            }
        }
    }
};

struct AStarNode
{
    double  f = 0.0;
    double  g = 0.0;
    int32_t state = 0;
    int8_t  dir = -1;

    bool operator>( const AStarNode& o ) const { return f > o.f; }
};

struct RawPathStep
{
    int x = 0;
    int y = 0;
    int l = 0;
};

bool runGridAStar( const GridModel& grid, const std::vector<RawPathStep>& starts,
                   const std::vector<RawPathStep>& goals, bool allowSoft,
                   std::vector<RawPathStep>& outPath )
{
    const size_t totalStates = static_cast<size_t>( grid.numLayers ) * grid.rows * grid.cols;
    const double INF = std::numeric_limits<double>::infinity();

    std::vector<double>  gScore( totalStates, INF );
    std::vector<int32_t> parent( totalStates, -1 );
    std::vector<uint8_t> closed( totalStates, 0 );
    std::vector<uint8_t> isGoal( totalStates, 0 );

    int goalAvgX = 0, goalAvgY = 0;
    for( const RawPathStep& gs : goals )
    {
        size_t s = grid.cellIdx( gs.l, gs.x, gs.y );
        isGoal[s] = 1;
        goalAvgX += gs.x;
        goalAvgY += gs.y;
    }
    if( !goals.empty() )
    {
        goalAvgX /= static_cast<int>( goals.size() );
        goalAvgY /= static_cast<int>( goals.size() );
    }

    auto heuristic = [&]( int x, int y ) -> double {
        double dx = std::abs( x - goalAvgX );
        double dy = std::abs( y - goalAvgY );
        // Octile distance heuristic (admissible for 8-connected grid)
        return ( dx + dy ) + ( 1.41421356 - 2.0 ) * std::min( dx, dy );
    };

    std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<AStarNode>> pq;

    for( const RawPathStep& st : starts )
    {
        int32_t idx = static_cast<int32_t>( grid.cellIdx( st.l, st.x, st.y ) );
        gScore[idx] = 0.0;
        pq.push( { heuristic( st.x, st.y ), 0.0, idx, -1 } );
    }

    static const int    dx8[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static const int    dy8[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
    static const double cost8[8] = { 1.0, 1.0, 1.0, 1.0, 1.41421356, 1.41421356, 1.41421356, 1.41421356 };

    const double viaCost = 6.5;
    const double bendPenalty = 0.15;
    const double softEntryPenalty = 500.0;
    const double softStayPenalty = 18.0;
    const double viaSoftPenalty = 650.0;

    int32_t foundGoal = -1;

    while( !pq.empty() )
    {
        AStarNode cur = pq.top();
        pq.pop();

        if( closed[cur.state] )
            continue;
        closed[cur.state] = 1;

        if( isGoal[cur.state] )
        {
            foundGoal = cur.state;
            break;
        }

        int layerSize = grid.rows * grid.cols;
        int l = cur.state / layerSize;
        int rem = cur.state % layerSize;
        int y = rem / grid.cols;
        int x = rem % grid.cols;

        int32_t curSoft = grid.soft[cur.state];
        int     curSoftNet = ( curSoft >= 0 ) ? grid.softItems[curSoft].netCode : 0;

        // 8-connected planar moves
        for( int d = 0; d < 8; ++d )
        {
            int nx = x + dx8[d];
            int ny = y + dy8[d];
            if( nx < 0 || nx >= grid.cols || ny < 0 || ny >= grid.rows )
                continue;

            int32_t nState = static_cast<int32_t>( grid.cellIdx( l, nx, ny ) );
            if( closed[nState] )
                continue;

            if( grid.hard[nState] && !isGoal[nState] )
                continue;

            // Avoid diagonal corner-cutting through hard obstacles
            if( d >= 4 )
            {
                size_t adj1 = grid.cellIdx( l, nx, y );
                size_t adj2 = grid.cellIdx( l, x, ny );
                if( grid.hard[adj1] && grid.hard[adj2] )
                    continue;
            }

            int32_t nSoft = grid.soft[nState];
            if( !allowSoft && nSoft >= 0 && !isGoal[nState] )
                continue;

            double stepCost = cost8[d];
            if( cur.dir >= 0 && cur.dir != d )
                stepCost += bendPenalty;

            if( nSoft >= 0 && !isGoal[nState] )
            {
                const SoftItemEntry& se = grid.softItems[nSoft];
                if( se.netCode != curSoftNet )
                {
                    // Prefer cutting small local signal nets over large power/ground nets
                    double netWeight = 40.0 * std::min( se.netSegCount, 50 );
                    stepCost += softEntryPenalty + netWeight;
                }
                else
                    stepCost += softStayPenalty;
            }

            double ng = cur.g + stepCost;
            if( ng < gScore[nState] )
            {
                gScore[nState] = ng;
                parent[nState] = cur.state;
                pq.push( { ng + heuristic( nx, ny ), ng, nState, static_cast<int8_t>( d ) } );
            }
        }

        // Layer transition via through-via
        if( grid.numLayers > 1 )
        {
            size_t xy = grid.xyIdx( x, y );
            bool   viaHard = grid.viaHard[xy] != 0;
            int32_t vSoft = grid.viaSoft[xy];

            if( !viaHard && ( allowSoft || vSoft < 0 ) )
            {
                for( int nl = 0; nl < grid.numLayers; ++nl )
                {
                    if( nl == l )
                        continue;

                    int32_t nState = static_cast<int32_t>( grid.cellIdx( nl, x, y ) );
                    if( closed[nState] )
                        continue;
                    if( grid.hard[nState] && !isGoal[nState] )
                        continue;
                    if( !allowSoft && grid.soft[nState] >= 0 && !isGoal[nState] )
                        continue;

                    double stepCost = viaCost;
                    if( vSoft >= 0 )
                        stepCost += viaSoftPenalty;
                    if( grid.soft[nState] >= 0 && !isGoal[nState] )
                        stepCost += softEntryPenalty;

                    double ng = cur.g + stepCost;
                    if( ng < gScore[nState] )
                    {
                        gScore[nState] = ng;
                        parent[nState] = cur.state;
                        pq.push( { ng + heuristic( x, y ), ng, nState, -1 } );
                    }
                }
            }
        }
    }

    if( foundGoal < 0 )
        return false;

    outPath.clear();
    int layerSize = grid.rows * grid.cols;
    for( int32_t cur = foundGoal; cur >= 0; cur = parent[cur] )
    {
        int l = cur / layerSize;
        int rem = cur % layerSize;
        int y = rem / grid.cols;
        int x = rem % grid.cols;
        outPath.push_back( { x, y, l } );
    }
    std::reverse( outPath.begin(), outPath.end() );
    return true;
}

bool lineOfSightClear( const GridModel& grid, int l, int x0, int y0, int x1, int y1, bool allowSoft )
{
    int dx = std::abs( x1 - x0 );
    int dy = std::abs( y1 - y0 );
    int steps = std::max( dx, dy );
    if( steps <= 1 )
        return true;

    for( int i = 1; i < steps; ++i )
    {
        double t = static_cast<double>( i ) / static_cast<double>( steps );
        int    x = static_cast<int>( std::llround( x0 + ( x1 - x0 ) * t ) );
        int    y = static_cast<int>( std::llround( y0 + ( y1 - y0 ) * t ) );
        size_t idx = grid.cellIdx( l, x, y );
        if( grid.hard[idx] )
            return false;
        if( !allowSoft && grid.soft[idx] >= 0 )
            return false;
    }
    return true;
}

std::vector<RouteWaypoint> simplifyPathToWaypoints( const GridModel& grid,
                                                    const std::vector<RawPathStep>& raw,
                                                    const VECTOR2I& exactStart,
                                                    const VECTOR2I& exactEnd,
                                                    bool allowSoft )
{
    std::vector<RouteWaypoint> out;
    if( raw.empty() )
        return out;

    // Split raw path into same-layer runs and apply greedy line-of-sight simplification per run.
    std::vector<RawPathStep> kept;
    size_t                   i = 0;

    while( i < raw.size() )
    {
        int    runLayer = raw[i].l;
        size_t j = i;
        while( j + 1 < raw.size() && raw[j + 1].l == runLayer )
            ++j;

        // Simplify raw[i..j] on layer runLayer
        size_t anchor = i;
        kept.push_back( raw[anchor] );

        while( anchor < j )
        {
            size_t farthest = anchor + 1;
            for( size_t k = j; k > anchor + 1; --k )
            {
                if( lineOfSightClear( grid, runLayer, raw[anchor].x, raw[anchor].y,
                                      raw[k].x, raw[k].y, allowSoft ) )
                {
                    farthest = k;
                    break;
                }
            }
            kept.push_back( raw[farthest] );
            anchor = farthest;
        }

        i = j + 1;
    }

    // Convert to world coordinates, snapping endpoints to exactStart / exactEnd
    out.reserve( kept.size() );
    for( size_t k = 0; k < kept.size(); ++k )
    {
        VECTOR2I     p = grid.cellCenter( kept[k].x, kept[k].y );
        PCB_LAYER_ID lid = grid.layers[kept[k].l];
        if( k == 0 )
            p = exactStart;
        else if( k + 1 == kept.size() )
            p = exactEnd;

        // Deduplicate identical consecutive (pos, layer)
        if( !out.empty() && out.back().pos == p && out.back().layer == lid )
            continue;
        out.push_back( { p, lid } );
    }

    // If last waypoint switched layer right at the exact endpoint, keep exactEnd on final layer
    if( !out.empty() )
        out.back().pos = exactEnd;

    return out;
}

} // namespace

PathfinderResult PnsPathfinder::analyzeAndFindPath( BOARD& board, PNS::ROUTER&, PNS_HEADLESS_IFACE&,
                                                    const HandleRegistry& handles,
                                                    const ResolvedAnchor& from,
                                                    const ResolvedAnchor& to,
                                                    const PathfinderOptions& opts )
{
    PathfinderResult res;

    // 1. Determine track width, clearance, via dimensions from netclass / board rules
    const BOARD_DESIGN_SETTINGS& bds = board.GetDesignSettings();
    NETINFO_ITEM*                netItem = from.netCode > 0 ? board.FindNet( from.netCode ) : nullptr;
    const NETCLASS*              nc = netItem ? netItem->GetNetClass() : nullptr;

    int trackW = opts.trackWidthNm > 0
                         ? opts.trackWidthNm
                         : ( nc ? nc->GetTrackWidth() : bds.GetCurrentTrackWidth() );
    if( trackW <= 0 )
        trackW = nmFromMm( 0.20 );

    int clearance = opts.clearanceNm > 0
                            ? opts.clearanceNm
                            : ( nc ? nc->GetClearance() : bds.m_MinClearance );
    if( clearance <= 0 )
        clearance = nmFromMm( 0.15 );

    int viaDia = opts.viaDiaNm > 0
                         ? opts.viaDiaNm
                         : ( nc ? nc->GetViaDiameter() : bds.GetCurrentViaSize() );
    if( viaDia <= 0 )
        viaDia = nmFromMm( 0.60 );

    int edgeClear = std::max( bds.m_CopperEdgeClearance, nmFromMm( 0.20 ) );

    // 2. Select active copper layers
    LSET                      enabledCu = board.GetEnabledLayers() & LSET::AllCuMask();
    std::vector<PCB_LAYER_ID> layers;
    if( !opts.preferLayers.empty() )
    {
        for( PCB_LAYER_ID lid : opts.preferLayers )
            if( enabledCu[lid] && std::find( layers.begin(), layers.end(), lid ) == layers.end() )
                layers.push_back( lid );
    }
    else
    {
        for( PCB_LAYER_ID lid : enabledCu.Seq() )
            layers.push_back( lid );
    }

    // Ensure at least one start and one target layer are included
    auto ensureLayer = [&]( PCB_LAYER_ID lid ) {
        if( enabledCu[lid] && std::find( layers.begin(), layers.end(), lid ) == layers.end() )
            layers.push_back( lid );
    };
    if( !from.layers.empty() )
        ensureLayer( from.layers.front() );
    if( !to.layers.empty() )
        ensureLayer( to.layers.front() );
    if( layers.empty() )
        layers.push_back( F_Cu );

    // 3. Compute local padded bounding box
    double distMm = mmFromNm( static_cast<int64_t>( std::llround( ( to.pos - from.pos ).EuclideanNorm() ) ) );
    double padMm = opts.paddingMm > 0.0
                           ? opts.paddingMm
                           : std::clamp( distMm * 0.45 + 4.5, 6.0, 20.0 );
    int    padNm = nmFromMm( padMm );

    int minX = std::min( from.pos.x, to.pos.x ) - padNm;
    int maxX = std::max( from.pos.x, to.pos.x ) + padNm;
    int minY = std::min( from.pos.y, to.pos.y ) - padNm;
    int maxY = std::max( from.pos.y, to.pos.y ) + padNm;

    BOX2I boardBox = board.GetBoardEdgesBoundingBox();
    if( boardBox.GetWidth() > 0 && boardBox.GetHeight() > 0 )
    {
        int margin = nmFromMm( 1.0 );
        minX = std::max( minX, boardBox.GetLeft() - margin );
        maxX = std::min( maxX, boardBox.GetRight() + margin );
        minY = std::max( minY, boardBox.GetTop() - margin );
        maxY = std::min( maxY, boardBox.GetBottom() + margin );
    }

    // Ensure endpoints are inside bbox
    minX = std::min( { minX, from.pos.x - nmFromMm( 1.0 ), to.pos.x - nmFromMm( 1.0 ) } );
    maxX = std::max( { maxX, from.pos.x + nmFromMm( 1.0 ), to.pos.x + nmFromMm( 1.0 ) } );
    minY = std::min( { minY, from.pos.y - nmFromMm( 1.0 ), to.pos.y - nmFromMm( 1.0 ) } );
    maxY = std::max( { maxY, from.pos.y + nmFromMm( 1.0 ), to.pos.y + nmFromMm( 1.0 ) } );

    res.searchBbox = BOX2I( VECTOR2I( minX, minY ), VECTOR2I( maxX - minX, maxY - minY ) );

    // 4. Choose adaptive grid resolution (fine enough for 0.4mm-pitch QFN/BGA fanout)
    double widthMm = mmFromNm( maxX - minX );
    double heightMm = mmFromNm( maxY - minY );
    double stepMm = opts.gridStepMm > 0.0 ? opts.gridStepMm
                                          : ( ( widthMm * heightMm < 300.0 ) ? 0.10 : 0.16 );
    int    maxCells = std::max( 12000, opts.maxCellsPerLayer );

    while( ( widthMm / stepMm ) * ( heightMm / stepMm ) > static_cast<double>( maxCells ) )
        stepMm *= 1.12;

    int stepNm = std::max( nmFromMm( 0.05 ), nmFromMm( stepMm ) );
    res.gridStepMm = mmFromNm( stepNm );

    GridModel grid;
    grid.stepNm = stepNm;
    grid.origin = VECTOR2I( minX, minY );
    grid.cols = std::max( 4, static_cast<int>( std::ceil( static_cast<double>( maxX - minX ) / stepNm ) ) );
    grid.rows = std::max( 4, static_cast<int>( std::ceil( static_cast<double>( maxY - minY ) / stepNm ) ) );
    grid.layers = layers;
    grid.numLayers = static_cast<int>( layers.size() );
    for( int li = 0; li < grid.numLayers; ++li )
        grid.layerToIdx[static_cast<int>( layers[li] )] = li;

    size_t totalCells = static_cast<size_t>( grid.numLayers ) * grid.rows * grid.cols;
    size_t xyCells = static_cast<size_t>( grid.rows ) * grid.cols;
    grid.hard.assign( totalCells, 0 );
    grid.soft.assign( totalCells, -1 );
    grid.viaHard.assign( xyCells, 0 );
    grid.viaSoft.assign( xyCells, -1 );

    int halfTrack = trackW / 2;
    // Keep pad inflation exact (no extra grid bloat) so fine-pitch QFN/IC fanout channels stay open;
    // KiCad's native PNS router enforces exact nanometer DRC clearances during execution.
    int padInflate = std::max( clearance / 2, clearance + halfTrack - stepNm / 2 );
    int trackInflate = clearance + halfTrack;
    int viaExtra = std::max( 0, viaDia / 2 - halfTrack );
    int targetNet = from.netCode > 0 ? from.netCode : to.netCode;

    // 5. Mark outside board outline as hard obstacle
    SHAPE_POLY_SET boardOutline;
    if( board.GetBoardPolygonOutlines( boardOutline, false ) && boardOutline.OutlineCount() > 0 )
    {
        for( int y = 0; y < grid.rows; ++y )
        {
            for( int x = 0; x < grid.cols; ++x )
            {
                VECTOR2I p = grid.cellCenter( x, y );
                if( !boardOutline.Contains( p ) )
                {
                    grid.viaHard[grid.xyIdx( x, y )] = 1;
                    for( int l = 0; l < grid.numLayers; ++l )
                        grid.hard[grid.cellIdx( l, x, y )] = 1;
                }
            }
        }
        // Inflate outline edges by edgeClear + halfTrack
        int edgeInf = edgeClear + halfTrack;
        for( int oi = 0; oi < boardOutline.OutlineCount(); ++oi )
        {
            const SHAPE_LINE_CHAIN& lc = boardOutline.COutline( oi );
            int                     sc = lc.SegmentCount();
            for( int si = 0; si < sc; ++si )
            {
                const SEG& s = lc.CSegment( si );
                for( int l = 0; l < grid.numLayers; ++l )
                    grid.markSegment( l, s.A, s.B, edgeInf, true, -1, viaExtra );
            }
        }
    }

    // 6. Mark keepout rule areas
    for( ZONE* z : board.Zones() )
    {
        if( !z->GetIsRuleArea() )
            continue;
        bool noTracks = z->GetDoNotAllowTracks();
        bool noVias = z->GetDoNotAllowVias();
        if( !noTracks && !noVias )
            continue;

        const SHAPE_POLY_SET* poly = z->Outline();
        if( !poly || poly->OutlineCount() == 0 )
            continue;

        BOX2I zb = z->GetBoundingBox();
        if( !zb.Intersects( res.searchBbox ) )
            continue;

        int x0 = grid.clampX( zb.GetLeft() - trackInflate );
        int x1 = grid.clampX( zb.GetRight() + trackInflate );
        int y0 = grid.clampY( zb.GetTop() - trackInflate );
        int y1 = grid.clampY( zb.GetBottom() + trackInflate );

        for( int y = y0; y <= y1; ++y )
        {
            for( int x = x0; x <= x1; ++x )
            {
                VECTOR2I p = grid.cellCenter( x, y );
                if( poly->Contains( p ) )
                {
                    if( noVias )
                        grid.viaHard[grid.xyIdx( x, y )] = 1;
                    if( noTracks )
                    {
                        for( int l = 0; l < grid.numLayers; ++l )
                        {
                            if( z->IsOnLayer( grid.layers[l] ) )
                                grid.hard[grid.cellIdx( l, x, y )] = 1;
                        }
                    }
                }
            }
        }
    }

    // 7. Mark other-net pads & holes as hard obstacles
    BOX2I queryBbox = res.searchBbox;
    queryBbox.Inflate( nmFromMm( 3.0 ) );

    for( FOOTPRINT* fp : board.Footprints() )
    {
        if( !fp->GetBoundingBox( false ).Intersects( queryBbox ) )
            continue;

        for( PAD* pad : fp->Pads() )
        {
            int  padNet = pad->GetNetCode();
            bool sameNet = ( targetNet > 0 && padNet == targetNet )
                           || ( opts.partnerNetCode > 0 && padNet == opts.partnerNetCode );
            if( sameNet )
                continue;

            BOX2I pb = pad->GetBoundingBox();
            if( !pb.Intersects( queryBbox ) )
                continue;

            bool hasHole = pad->GetDrillSize().x > 0 || pad->GetDrillSize().y > 0;
            if( hasHole )
            {
                int holeR = std::max( pad->GetDrillSize().x, pad->GetDrillSize().y ) / 2
                            + std::max( clearance, bds.m_HoleClearance ) + halfTrack;
                grid.markViaCircleHard( pad->GetPosition(), holeR + viaExtra );
            }

            for( int l = 0; l < grid.numLayers; ++l )
            {
                if( pad->IsOnLayer( grid.layers[l] ) )
                {
                    grid.markBoxHard( l, pb, padInflate );
                    grid.markViaBoxHard( pb, trackInflate + viaExtra );
                }
            }
        }
    }

    // Count segments per net for blocker reporting
    std::unordered_map<int, int> netSegCounts;
    for( PCB_TRACK* tr : board.Tracks() )
    {
        if( tr->GetNetCode() > 0 )
            netSegCounts[tr->GetNetCode()]++;
    }

    // 8. Mark other-net tracks, arcs, and vias (locked => hard; unlocked => soft)
    for( PCB_TRACK* tr : board.Tracks() )
    {
        int trNet = tr->GetNetCode();
        if( ( targetNet > 0 && trNet == targetNet )
            || ( opts.partnerNetCode > 0 && trNet == opts.partnerNetCode ) )
            continue;

        BOX2I tb = tr->GetBoundingBox();
        if( !tb.Intersects( queryBbox ) )
            continue;

        bool    isLocked = tr->IsLocked();
        int32_t softIdx = -1;

        if( !isLocked )
        {
            SoftItemEntry se;
            se.item = tr;
            se.uuid = tr->m_Uuid.AsStdString();
            se.handle = handles.handleForUuid( se.uuid );
            if( se.handle.empty() )
                se.handle = se.uuid.substr( 0, 8 );
            se.netCode = tr->GetNetCode();
            se.net = tr->GetNetname().ToStdString();
            se.locked = false;
            auto scIt = netSegCounts.find( se.netCode );
            se.netSegCount = scIt != netSegCounts.end() ? scIt->second : 0;

            if( tr->Type() == PCB_VIA_T )
            {
                se.kind = "via";
                se.layer = F_Cu;
            }
            else if( tr->Type() == PCB_ARC_T )
            {
                se.kind = "arc";
                se.layer = tr->GetLayer();
            }
            else
            {
                se.kind = "segment";
                se.layer = tr->GetLayer();
            }
            softIdx = static_cast<int32_t>( grid.softItems.size() );
            grid.softItems.push_back( std::move( se ) );
        }

        if( tr->Type() == PCB_VIA_T )
        {
            PCB_VIA* via = static_cast<PCB_VIA*>( tr );
            int      vr = via->GetWidth( F_Cu ) / 2 + trackInflate;
            VECTOR2I vp = via->GetPosition();

            for( int l = 0; l < grid.numLayers; ++l )
            {
                if( via->IsOnLayer( grid.layers[l] ) )
                {
                    if( isLocked )
                        grid.markCircleHard( l, vp, vr );
                    else
                    {
                        int    x0 = grid.clampX( vp.x - vr );
                        int    x1 = grid.clampX( vp.x + vr );
                        int    y0 = grid.clampY( vp.y - vr );
                        int    y1 = grid.clampY( vp.y + vr );
                        double rSq = static_cast<double>( vr ) * static_cast<double>( vr );
                        for( int y = y0; y <= y1; ++y )
                            for( int x = x0; x <= x1; ++x )
                            {
                                VECTOR2I p = grid.cellCenter( x, y );
                                double   dx = p.x - vp.x, dy = p.y - vp.y;
                                if( dx * dx + dy * dy <= rSq )
                                    grid.markSoft( l, x, y, softIdx );
                            }
                    }
                }
            }

            int vvr = vr + viaExtra;
            if( isLocked )
                grid.markViaCircleHard( vp, vvr );
            else
            {
                int    x0 = grid.clampX( vp.x - vvr );
                int    x1 = grid.clampX( vp.x + vvr );
                int    y0 = grid.clampY( vp.y - vvr );
                int    y1 = grid.clampY( vp.y + vvr );
                double rSq = static_cast<double>( vvr ) * static_cast<double>( vvr );
                for( int y = y0; y <= y1; ++y )
                    for( int x = x0; x <= x1; ++x )
                    {
                        VECTOR2I p = grid.cellCenter( x, y );
                        double   dx = p.x - vp.x, dy = p.y - vp.y;
                        if( dx * dx + dy * dy <= rSq && grid.viaSoft[grid.xyIdx( x, y )] < 0 )
                            grid.viaSoft[grid.xyIdx( x, y )] = softIdx;
                    }
            }
        }
        else if( tr->Type() == PCB_ARC_T )
        {
            PCB_ARC* arc = static_cast<PCB_ARC*>( tr );
            auto     lit = grid.layerToIdx.find( static_cast<int>( arc->GetLayer() ) );
            if( lit == grid.layerToIdx.end() )
                continue;
            int r = arc->GetWidth() / 2 + trackInflate;
            // Approximate arc with 2 chords through midpoint
            grid.markSegment( lit->second, arc->GetStart(), arc->GetMid(), r, isLocked, softIdx, viaExtra );
            grid.markSegment( lit->second, arc->GetMid(), arc->GetEnd(), r, isLocked, softIdx, viaExtra );
        }
        else
        {
            auto lit = grid.layerToIdx.find( static_cast<int>( tr->GetLayer() ) );
            if( lit == grid.layerToIdx.end() )
                continue;
            int r = tr->GetWidth() / 2 + trackInflate;
            grid.markSegment( lit->second, tr->GetStart(), tr->GetEnd(), r, isLocked, softIdx, viaExtra );
        }
    }

    // 9. Build start and goal cells (unblock full start/goal pad interior so fine-pitch SMD pads can escape)
    std::vector<RawPathStep> starts;
    std::vector<RawPathStep> goals;
    int                      sx = grid.clampX( from.pos.x );
    int                      sy = grid.clampY( from.pos.y );
    int                      gx = grid.clampX( to.pos.x );
    int                      gy = grid.clampY( to.pos.y );

    auto seedAnchorCells = [&]( const ResolvedAnchor& anc, int cx, int cy,
                                std::vector<RawPathStep>& dest ) {
        std::vector<int> layerIndices;
        for( PCB_LAYER_ID lid : anc.layers )
        {
            auto it = grid.layerToIdx.find( static_cast<int>( lid ) );
            if( it != grid.layerToIdx.end() )
                layerIndices.push_back( it->second );
        }
        if( layerIndices.empty() )
            layerIndices.push_back( 0 );

        for( int li : layerIndices )
        {
            dest.push_back( { cx, cy, li } );
            grid.hard[grid.cellIdx( li, cx, cy )] = 0;

            if( anc.item && anc.item->Type() == PCB_PAD_T )
            {
                BOX2I pb = anc.item->GetBoundingBox();
                int   x0 = grid.clampX( pb.GetLeft() );
                int   x1 = grid.clampX( pb.GetRight() );
                int   y0 = grid.clampY( pb.GetTop() );
                int   y1 = grid.clampY( pb.GetBottom() );
                for( int y = y0; y <= y1; ++y )
                {
                    for( int x = x0; x <= x1; ++x )
                    {
                        grid.hard[grid.cellIdx( li, x, y )] = 0;
                        if( x != cx || y != cy )
                            dest.push_back( { x, y, li } );
                    }
                }
            }
        }
    };

    seedAnchorCells( from, sx, sy, starts );
    seedAnchorCells( to, gx, gy, goals );

    // 10. Phase 1: fast 0-crossing A*
    std::vector<RawPathStep> rawPath;
    if( runGridAStar( grid, starts, goals, false, rawPath ) )
    {
        res.found = true;
        res.freePathFound = true;
        res.waypoints = simplifyPathToWaypoints( grid, rawPath, from.pos, to.pos, false );
        res.note = "Clear channel found without crossing any existing tracks.";
    }
    else if( opts.allowMinCut && runGridAStar( grid, starts, goals, true, rawPath ) )
    {
        // Phase 2: weighted min-cut bottleneck path
        res.found = true;
        res.freePathFound = false;
        res.waypoints = simplifyPathToWaypoints( grid, rawPath, from.pos, to.pos, true );

        std::unordered_set<int32_t>     seenItems;
        std::unordered_set<std::string> seenNets;

        auto recordSoft = [&]( int32_t si, const VECTOR2I& pos ) {
            if( si < 0 || seenItems.count( si ) )
                return;
            seenItems.insert( si );
            const SoftItemEntry& se = grid.softItems[si];
            BlockerInfo          bi;
            bi.handle = se.handle;
            bi.uuid = se.uuid;
            bi.kind = se.kind;
            bi.net = se.net;
            bi.netCode = se.netCode;
            bi.layer = se.layer;
            bi.layerName = layerNameOf( board, se.layer );
            bi.crossingPos = pos;
            bi.locked = se.locked;
            auto scIt = netSegCounts.find( se.netCode );
            bi.netSegmentCount = scIt != netSegCounts.end() ? scIt->second : 0;
            res.blockers.push_back( std::move( bi ) );

            if( !se.net.empty() && !seenNets.count( se.net ) )
            {
                seenNets.insert( se.net );
                res.minCutNets.push_back( se.net );
            }
        };

        for( size_t i = 0; i < rawPath.size(); ++i )
        {
            const RawPathStep& st = rawPath[i];
            size_t             idx = grid.cellIdx( st.l, st.x, st.y );
            VECTOR2I           pos = grid.cellCenter( st.x, st.y );

            if( grid.soft[idx] >= 0 )
                recordSoft( grid.soft[idx], pos );

            auto exIt = grid.extraSoft.find( idx );
            if( exIt != grid.extraSoft.end() )
            {
                for( int32_t si : exIt->second )
                    recordSoft( si, pos );
            }

            if( i > 0 && rawPath[i - 1].l != st.l )
            {
                int32_t vs = grid.viaSoft[grid.xyIdx( st.x, st.y )];
                if( vs >= 0 )
                    recordSoft( vs, pos );
            }
        }

        if( res.minCutNets.empty() )
            res.note = "No 0-crossing path found; blocked by nearby obstacles or tight pad pitch.";
        else
            res.note = "No free channel; minimal cut crosses " + std::to_string( res.blockers.size() )
                       + " unlocked item(s) across " + std::to_string( res.minCutNets.size() ) + " net(s).";
    }
    else
    {
        res.found = false;
        res.freePathFound = false;
        res.note = "Completely walled in by hard obstacles (locked tracks, pads, holes, keepouts, or board edge).";
    }

    // Compute via count & path length
    int    vias = 0;
    double lenMm = 0.0;
    for( size_t i = 1; i < res.waypoints.size(); ++i )
    {
        if( res.waypoints[i].layer != res.waypoints[i - 1].layer )
            ++vias;
        lenMm += mmFromNm( static_cast<int64_t>(
                std::llround( ( res.waypoints[i].pos - res.waypoints[i - 1].pos ).EuclideanNorm() ) ) );
    }
    res.viaCount = vias;
    res.pathLengthMm = lenMm;

    return res;
}

std::vector<ViaSpot> PnsPathfinder::findViaSpots( BOARD& board, PNS::ROUTER& router,
                                                  PNS_HEADLESS_IFACE& iface,
                                                  const VECTOR2I& centerPos, int netCode,
                                                  int viaDiaNm, int viaDrillNm,
                                                  double maxRadiusMm, int topK )
{
    std::vector<ViaSpot> out;
    PNS::NODE*           world = router.GetWorld();
    if( !world || topK <= 0 )
        return out;

    const BOARD_DESIGN_SETTINGS& bds = board.GetDesignSettings();
    NETINFO_ITEM*                ni = netCode > 0 ? board.FindNet( netCode ) : nullptr;
    const NETCLASS*              nc = ni ? ni->GetNetClass() : nullptr;
    if( viaDiaNm <= 0 )
        viaDiaNm = nc ? nc->GetViaDiameter() : bds.GetCurrentViaSize();
    if( viaDiaNm <= 0 )
        viaDiaNm = nmFromMm( 0.60 );
    if( viaDrillNm <= 0 )
        viaDrillNm = nc ? nc->GetViaDrill() : bds.GetCurrentViaDrill();
    if( viaDrillNm <= 0 )
        viaDrillNm = nmFromMm( 0.30 );

    int             edgeClear = std::max( bds.m_CopperEdgeClearance, nmFromMm( 0.20 ) );
    PNS::NET_HANDLE netHandle = netCode > 0 ? board.FindNet( netCode ) : nullptr;

    int pnsTop = iface.GetPNSLayerFromBoardLayer( F_Cu );
    int pnsBot = iface.GetPNSLayerFromBoardLayer( B_Cu );
    if( pnsTop > pnsBot )
        std::swap( pnsTop, pnsBot );
    PNS_LAYER_RANGE layerRange( pnsTop, pnsBot );

    SHAPE_POLY_SET boardOutline;
    bool           hasOutline = board.GetBoardPolygonOutlines( boardOutline, false )
                      && boardOutline.OutlineCount() > 0;

    // Candidate offsets on concentric grid
    const double stepMm = std::clamp( mmFromNm( viaDiaNm ) * 0.45, 0.20, 0.50 );
    const int    steps = std::max( 2, static_cast<int>( std::ceil( maxRadiusMm / stepMm ) ) );
    const int    stepNm = nmFromMm( stepMm );
    const double maxRadSq = static_cast<double>( nmFromMm( maxRadiusMm ) )
                            * static_cast<double>( nmFromMm( maxRadiusMm ) );

    struct Cand
    {
        VECTOR2I pos;
        double   distSq;
    };
    std::vector<Cand> cands;
    cands.reserve( ( 2 * steps + 1 ) * ( 2 * steps + 1 ) );

    for( int dy = -steps; dy <= steps; ++dy )
    {
        for( int dx = -steps; dx <= steps; ++dx )
        {
            if( dx == 0 && dy == 0 )
                continue;
            VECTOR2I p( centerPos.x + dx * stepNm, centerPos.y + dy * stepNm );
            double   ddx = p.x - centerPos.x;
            double   ddy = p.y - centerPos.y;
            double   dSq = ddx * ddx + ddy * ddy;
            if( dSq <= maxRadSq )
                cands.push_back( { p, dSq } );
        }
    }

    std::sort( cands.begin(), cands.end(),
               []( const Cand& a, const Cand& b ) { return a.distSq < b.distSq; } );

    int minSpacingNm = viaDiaNm + std::max( bds.m_MinClearance, nmFromMm( 0.20 ) );
    double minSpacingSq = static_cast<double>( minSpacingNm ) * static_cast<double>( minSpacingNm );

    for( const Cand& c : cands )
    {
        if( static_cast<int>( out.size() ) >= topK )
            break;

        if( hasOutline )
        {
            if( !boardOutline.Contains( c.pos ) )
                continue;
            // Ensure edge clearance margin
            int edgeMargin = edgeClear + viaDiaNm / 2;
            if( !boardOutline.Contains( VECTOR2I( c.pos.x + edgeMargin, c.pos.y ) )
                || !boardOutline.Contains( VECTOR2I( c.pos.x - edgeMargin, c.pos.y ) )
                || !boardOutline.Contains( VECTOR2I( c.pos.x, c.pos.y + edgeMargin ) )
                || !boardOutline.Contains( VECTOR2I( c.pos.x, c.pos.y - edgeMargin ) ) )
                continue;
        }

        if( world->QueryEdgeExclusions( c.pos ) )
            continue;

        // Enforce spacing from already-accepted spots so topK gives diverse options
        bool tooClose = false;
        for( const ViaSpot& prev : out )
        {
            double dx = prev.pos.x - c.pos.x;
            double dy = prev.pos.y - c.pos.y;
            if( dx * dx + dy * dy < minSpacingSq )
            {
                tooClose = true;
                break;
            }
        }
        if( tooClose )
            continue;

        PNS::VIA testVia( c.pos, layerRange, viaDiaNm, viaDrillNm, netHandle, VIATYPE::THROUGH );
        if( !world->CheckColliding( &testVia ).has_value() )
        {
            out.push_back( { c.pos, mmFromNm( static_cast<int64_t>( std::llround( std::sqrt( c.distSq ) ) ) ) } );
        }
    }

    return out;
}

std::vector<ViaSpot> PnsPathfinder::findDiffPairViaSpots( BOARD& board, PNS::ROUTER& router,
                                                          PNS_HEADLESS_IFACE& iface,
                                                          const VECTOR2I& centerPos,
                                                          int pNetCode, int nNetCode,
                                                          int viaDiaNm, int viaDrillNm, int viaGapNm,
                                                          double maxRadiusMm, int topK )
{
    std::vector<ViaSpot> out;
    PNS::NODE*           world = router.GetWorld();
    if( !world || topK <= 0 )
        return out;

    const BOARD_DESIGN_SETTINGS& bds = board.GetDesignSettings();
    NETINFO_ITEM*                pNi = pNetCode > 0 ? board.FindNet( pNetCode ) : nullptr;
    const NETCLASS*              nc = pNi ? pNi->GetNetClass() : nullptr;
    if( viaDiaNm <= 0 )
        viaDiaNm = nc ? nc->GetViaDiameter() : bds.GetCurrentViaSize();
    if( viaDiaNm <= 0 )
        viaDiaNm = nmFromMm( 0.60 );
    if( viaDrillNm <= 0 )
        viaDrillNm = nc ? nc->GetViaDrill() : bds.GetCurrentViaDrill();
    if( viaDrillNm <= 0 )
        viaDrillNm = nmFromMm( 0.30 );
    if( viaGapNm <= 0 )
        viaGapNm = nc ? nc->GetDiffPairGap() : bds.m_MinClearance;
    if( viaGapNm <= 0 )
        viaGapNm = nmFromMm( 0.15 );

    int             edgeClear = std::max( bds.m_CopperEdgeClearance, nmFromMm( 0.20 ) );
    PNS::NET_HANDLE pHandle = pNetCode > 0 ? board.FindNet( pNetCode ) : nullptr;
    PNS::NET_HANDLE nHandle = nNetCode > 0 ? board.FindNet( nNetCode ) : nullptr;

    int pnsTop = iface.GetPNSLayerFromBoardLayer( F_Cu );
    int pnsBot = iface.GetPNSLayerFromBoardLayer( B_Cu );
    if( pnsTop > pnsBot )
        std::swap( pnsTop, pnsBot );
    PNS_LAYER_RANGE layerRange( pnsTop, pnsBot );

    SHAPE_POLY_SET boardOutline;
    bool           hasOutline = board.GetBoardPolygonOutlines( boardOutline, false )
                      && boardOutline.OutlineCount() > 0;

    int minPairPitchNm = std::max( viaDiaNm + viaGapNm, viaDrillNm + std::max( bds.m_HoleToHoleMin, nmFromMm( 0.20 ) ) );
    int halfPitchNm = ( minPairPitchNm + 1 ) / 2;
    int diagHalfNm = static_cast<int>( std::llround( halfPitchNm * 0.70710678 ) );
    const VECTOR2I offsets[4] = {
        { halfPitchNm, 0 },
        { 0, halfPitchNm },
        { diagHalfNm, diagHalfNm },
        { diagHalfNm, -diagHalfNm }
    };

    const double stepMm = std::clamp( mmFromNm( viaDiaNm ) * 0.50, 0.20, 0.50 );
    const int    steps = std::max( 2, static_cast<int>( std::ceil( maxRadiusMm / stepMm ) ) );
    const int    stepNm = nmFromMm( stepMm );
    const double maxRadSq = static_cast<double>( nmFromMm( maxRadiusMm ) )
                            * static_cast<double>( nmFromMm( maxRadiusMm ) );

    struct Cand
    {
        VECTOR2I pos;
        double   distSq;
    };
    std::vector<Cand> cands;
    cands.reserve( ( 2 * steps + 1 ) * ( 2 * steps + 1 ) );

    for( int dy = -steps; dy <= steps; ++dy )
    {
        for( int dx = -steps; dx <= steps; ++dx )
        {
            VECTOR2I p( centerPos.x + dx * stepNm, centerPos.y + dy * stepNm );
            double   ddx = p.x - centerPos.x;
            double   ddy = p.y - centerPos.y;
            double   dSq = ddx * ddx + ddy * ddy;
            if( dSq <= maxRadSq )
                cands.push_back( { p, dSq } );
        }
    }

    std::sort( cands.begin(), cands.end(),
               []( const Cand& a, const Cand& b ) { return a.distSq < b.distSq; } );

    int    edgeMargin = edgeClear + viaDiaNm / 2;
    int    minSpacingNm = minPairPitchNm + std::max( bds.m_MinClearance, nmFromMm( 0.20 ) );
    double minSpacingSq = static_cast<double>( minSpacingNm ) * static_cast<double>( minSpacingNm );

    auto pointInsideOutline = [&]( const VECTOR2I& pt ) -> bool {
        if( !hasOutline )
            return true;
        return boardOutline.Contains( pt )
               && boardOutline.Contains( VECTOR2I( pt.x + edgeMargin, pt.y ) )
               && boardOutline.Contains( VECTOR2I( pt.x - edgeMargin, pt.y ) )
               && boardOutline.Contains( VECTOR2I( pt.x, pt.y + edgeMargin ) )
               && boardOutline.Contains( VECTOR2I( pt.x, pt.y - edgeMargin ) );
    };

    for( const Cand& c : cands )
    {
        if( static_cast<int>( out.size() ) >= topK )
            break;

        bool tooClose = false;
        for( const ViaSpot& prev : out )
        {
            double dx = prev.pos.x - c.pos.x;
            double dy = prev.pos.y - c.pos.y;
            if( dx * dx + dy * dy < minSpacingSq )
            {
                tooClose = true;
                break;
            }
        }
        if( tooClose )
            continue;

        bool pairFits = false;
        for( const VECTOR2I& off : offsets )
        {
            VECTOR2I pPos = c.pos + off;
            VECTOR2I nPos = c.pos - off;
            if( !pointInsideOutline( pPos ) || !pointInsideOutline( nPos ) )
                continue;
            if( world->QueryEdgeExclusions( pPos ) || world->QueryEdgeExclusions( nPos ) )
                continue;
            PNS::VIA viaP( pPos, layerRange, viaDiaNm, viaDrillNm, pHandle, VIATYPE::THROUGH );
            if( world->CheckColliding( &viaP ).has_value() )
                continue;
            PNS::VIA viaN( nPos, layerRange, viaDiaNm, viaDrillNm, nHandle, VIATYPE::THROUGH );
            if( world->CheckColliding( &viaN ).has_value() )
                continue;
            pairFits = true;
            break;
        }

        if( pairFits )
        {
            out.push_back( { c.pos, mmFromNm( static_cast<int64_t>( std::llround( std::sqrt( c.distSq ) ) ) ) } );
        }
    }

    return out;
}
