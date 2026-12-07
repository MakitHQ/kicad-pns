/*
 * Built-in zoomed focus Cairo PNG renderer for headless KiCad 10.0.4 boards.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include "pns_render.h"

#include <base_units.h>
#include <board.h>
#include <footprint.h>
#include <geometry/shape_poly_set.h>
#include <pad.h>
#include <pcb_track.h>
#include <zone.h>

#include <cairo/cairo.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <unordered_set>

namespace
{

inline double mmFromNm( int64_t nm )
{
    return static_cast<double>( nm ) / 1e6;
}

struct RGB
{
    double r, g, b;
};

RGB layerColor( PCB_LAYER_ID lid )
{
    switch( lid )
    {
    case F_Cu:   return { 0.90, 0.34, 0.34 }; // coral red
    case B_Cu:   return { 0.32, 0.62, 0.96 }; // sky blue
    case In1_Cu: return { 0.24, 0.78, 0.48 }; // emerald
    case In2_Cu: return { 0.95, 0.66, 0.16 }; // amber
    case In3_Cu: return { 0.72, 0.48, 0.96 }; // violet
    case In4_Cu: return { 0.24, 0.80, 0.82 }; // teal
    default:     return { 0.70, 0.72, 0.76 }; // neutral gray
    }
}

struct PlacedLabel
{
    double x0, y0, x1, y1;
};

bool overlapsAny( const PlacedLabel& cand, const std::vector<PlacedLabel>& placed )
{
    for( const PlacedLabel& p : placed )
    {
        if( cand.x0 < p.x1 && cand.x1 > p.x0 && cand.y0 < p.y1 && cand.y1 > p.y0 )
            return true;
    }
    return false;
}

void drawBadge( cairo_t* cr, double cx, double cy, const std::string& text,
                const RGB& bg, const RGB& fg, const RGB& border,
                std::vector<PlacedLabel>& placed, double plotLeft, double plotTop,
                double plotRight, double plotBottom )
{
    if( text.empty() )
        return;

    cairo_select_font_face( cr, "monospace", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_BOLD );
    cairo_set_font_size( cr, 10.5 );
    cairo_text_extents_t ext;
    cairo_text_extents( cr, text.c_str(), &ext );

    const double padX = 4.0;
    const double padY = 2.5;
    const double bw = ext.width + padX * 2.0;
    const double bh = std::max( 13.0, ext.height + padY * 2.0 );

    // Try several small offsets around (cx, cy) to avoid overlapping existing badges
    static const double offsets[9][2] = {
        { 0, -14 }, { 0, 14 }, { 18, -12 }, { -18, -12 },
        { 18, 12 }, { -18, 12 }, { 0, -28 }, { 0, 28 }, { 28, 0 }
    };

    double bx = cx - bw * 0.5;
    double by = cy - bh * 0.5 - 14.0;
    bool   foundSlot = false;

    for( int oi = 0; oi < 9; ++oi )
    {
        double tx = std::clamp( cx + offsets[oi][0] - bw * 0.5, plotLeft + 2.0, plotRight - bw - 2.0 );
        double ty = std::clamp( cy + offsets[oi][1] - bh * 0.5, plotTop + 2.0, plotBottom - bh - 2.0 );
        PlacedLabel cand{ tx - 2.0, ty - 2.0, tx + bw + 2.0, ty + bh + 2.0 };
        if( !overlapsAny( cand, placed ) )
        {
            bx = tx;
            by = ty;
            placed.push_back( cand );
            foundSlot = true;
            break;
        }
    }

    if( !foundSlot )
    {
        if( placed.size() > 36 )
            return; // avoid clutter when dense
        bx = std::clamp( bx, plotLeft + 2.0, plotRight - bw - 2.0 );
        by = std::clamp( by, plotTop + 2.0, plotBottom - bh - 2.0 );
        placed.push_back( { bx - 1.0, by - 1.0, bx + bw + 1.0, by + bh + 1.0 } );
    }

    // Subtle leader line from anchor to badge
    double lcx = bx + bw * 0.5;
    double lcy = by + bh * 0.5;
    if( std::hypot( lcx - cx, lcy - cy ) > 8.0 )
    {
        cairo_set_source_rgba( cr, border.r, border.g, border.b, 0.65 );
        cairo_set_line_width( cr, 1.0 );
        cairo_move_to( cr, cx, cy );
        cairo_line_to( cr, lcx, lcy );
        cairo_stroke( cr );
    }

    // Rounded pill box
    cairo_set_source_rgba( cr, bg.r, bg.g, bg.b, 0.92 );
    cairo_rectangle( cr, bx, by, bw, bh );
    cairo_fill( cr );

    cairo_set_source_rgba( cr, border.r, border.g, border.b, 0.95 );
    cairo_set_line_width( cr, 1.0 );
    cairo_rectangle( cr, bx, by, bw, bh );
    cairo_stroke( cr );

    cairo_set_source_rgba( cr, fg.r, fg.g, fg.b, 1.0 );
    cairo_move_to( cr, bx + padX - ext.x_bearing, by + ( bh + ext.height ) * 0.5 );
    cairo_show_text( cr, text.c_str() );
    cairo_new_path( cr );
}

double chooseNiceTickStep( double spanMm )
{
    static const double steps[] = { 0.25, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0 };
    for( double s : steps )
    {
        if( spanMm / s <= 11.0 )
            return s;
    }
    return 100.0;
}

} // namespace

RenderViewResult PnsRenderer::renderPng( BOARD& board, const HandleRegistry& handles,
                                         const RenderViewOptions& opts,
                                         const std::string& outputPath )
{
    RenderViewResult res;
    res.path = outputPath;

    BOX2I bbox = opts.bbox;
    if( bbox.GetWidth() <= 0 || bbox.GetHeight() <= 0 )
    {
        bbox = board.GetBoardEdgesBoundingBox();
        if( bbox.GetWidth() <= 0 || bbox.GetHeight() <= 0 )
            bbox = board.GetBoundingBox();
    }

    double minXMm = mmFromNm( bbox.GetLeft() );
    double maxXMm = mmFromNm( bbox.GetRight() );
    double minYMm = mmFromNm( bbox.GetTop() );
    double maxYMm = mmFromNm( bbox.GetBottom() );

    double spanX = std::max( 2.0, maxXMm - minXMm );
    double spanY = std::max( 2.0, maxYMm - minYMm );

    // Layout geometry
    const int headerH = 34;
    const int marginL = 52;
    const int marginR = 52;
    const int marginT = headerH + 26;
    const int marginB = 34;

    int imgW = std::clamp( opts.widthPx, 480, 1600 );
    int plotW = imgW - marginL - marginR;
    double scale = static_cast<double>( plotW ) / spanX; // px per mm
    int plotH = std::clamp( static_cast<int>( std::llround( spanY * scale ) ), 300, 1100 );

    // Recompute uniform scale & center world bbox inside (plotW, plotH)
    scale = std::min( static_cast<double>( plotW ) / spanX, static_cast<double>( plotH ) / spanY );
    int imgH = marginT + plotH + marginB;

    double centerXMm = 0.5 * ( minXMm + maxXMm );
    double centerYMm = 0.5 * ( minYMm + maxYMm );
    double plotCenterX = marginL + plotW * 0.5;
    double plotCenterY = marginT + plotH * 0.5;

    auto toPxX = [&]( double xMm ) { return plotCenterX + ( xMm - centerXMm ) * scale; };
    auto toPxY = [&]( double yMm ) { return plotCenterY + ( yMm - centerYMm ) * scale; };
    auto toPx = [&]( const VECTOR2I& v ) -> std::pair<double, double> {
        return { toPxX( mmFromNm( v.x ) ), toPxY( mmFromNm( v.y ) ) };
    };

    double viewMinXMm = centerXMm - ( plotW * 0.5 ) / scale;
    double viewMaxXMm = centerXMm + ( plotW * 0.5 ) / scale;
    double viewMinYMm = centerYMm - ( plotH * 0.5 ) / scale;
    double viewMaxYMm = centerYMm + ( plotH * 0.5 ) / scale;

    cairo_surface_t* surface = cairo_image_surface_create( CAIRO_FORMAT_ARGB32, imgW, imgH );
    if( cairo_surface_status( surface ) != CAIRO_STATUS_SUCCESS )
    {
        res.error = "Failed to create Cairo surface";
        return res;
    }

    cairo_t* cr = cairo_create( surface );
    cairo_set_antialias( cr, CAIRO_ANTIALIAS_GOOD );

    // 1. Dark canvas background
    cairo_set_source_rgb( cr, 0.067, 0.082, 0.110 );
    cairo_paint( cr );

    // Plot area background
    cairo_set_source_rgb( cr, 0.095, 0.115, 0.150 );
    cairo_rectangle( cr, marginL, marginT, plotW, plotH );
    cairo_fill( cr );

    // 2. Coordinate grid & millimeter rulers on all 4 edges
    double tickStep = chooseNiceTickStep( std::max( viewMaxXMm - viewMinXMm, viewMaxYMm - viewMinYMm ) );

    cairo_select_font_face( cr, "monospace", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_NORMAL );
    cairo_set_font_size( cr, 10.0 );

    double xStart = std::ceil( viewMinXMm / tickStep ) * tickStep;
    for( double xm = xStart; xm <= viewMaxXMm + 1e-6; xm += tickStep )
    {
        double px = toPxX( xm );
        if( px < marginL - 1 || px > marginL + plotW + 1 )
            continue;

        // Vertical grid line
        cairo_set_source_rgba( cr, 1.0, 1.0, 1.0, 0.08 );
        cairo_set_line_width( cr, 1.0 );
        cairo_move_to( cr, px, marginT );
        cairo_line_to( cr, px, marginT + plotH );
        cairo_stroke( cr );

        // Top & bottom tick marks + labels
        cairo_set_source_rgba( cr, 0.72, 0.78, 0.86, 0.85 );
        cairo_move_to( cr, px, marginT - 4 );
        cairo_line_to( cr, px, marginT );
        cairo_move_to( cr, px, marginT + plotH );
        cairo_line_to( cr, px, marginT + plotH + 4 );
        cairo_stroke( cr );

        char buf[32];
        std::snprintf( buf, sizeof( buf ), tickStep < 1.0 ? "%.1f" : "%.0f", xm );
        cairo_text_extents_t ext;
        cairo_text_extents( cr, buf, &ext );
        cairo_move_to( cr, px - ext.width * 0.5, marginT - 7 );
        cairo_show_text( cr, buf );
        cairo_move_to( cr, px - ext.width * 0.5, marginT + plotH + 16 );
        cairo_show_text( cr, buf );
    }

    double yStart = std::ceil( viewMinYMm / tickStep ) * tickStep;
    for( double ym = yStart; ym <= viewMaxYMm + 1e-6; ym += tickStep )
    {
        double py = toPxY( ym );
        if( py < marginT - 1 || py > marginT + plotH + 1 )
            continue;

        // Horizontal grid line
        cairo_set_source_rgba( cr, 1.0, 1.0, 1.0, 0.08 );
        cairo_set_line_width( cr, 1.0 );
        cairo_move_to( cr, marginL, py );
        cairo_line_to( cr, marginL + plotW, py );
        cairo_stroke( cr );

        // Left & right tick marks + labels
        cairo_set_source_rgba( cr, 0.72, 0.78, 0.86, 0.85 );
        cairo_move_to( cr, marginL - 4, py );
        cairo_line_to( cr, marginL, py );
        cairo_move_to( cr, marginL + plotW, py );
        cairo_line_to( cr, marginL + plotW + 4, py );
        cairo_stroke( cr );

        char buf[32];
        std::snprintf( buf, sizeof( buf ), tickStep < 1.0 ? "%.1f" : "%.0f", ym );
        cairo_text_extents_t ext;
        cairo_text_extents( cr, buf, &ext );
        cairo_move_to( cr, marginL - 7 - ext.width, py + ext.height * 0.35 );
        cairo_show_text( cr, buf );
        cairo_move_to( cr, marginL + plotW + 7, py + ext.height * 0.35 );
        cairo_show_text( cr, buf );
    }

    // Unit tag "mm"
    cairo_set_source_rgba( cr, 0.55, 0.62, 0.72, 0.9 );
    cairo_move_to( cr, 8, marginT - 7 );
    cairo_show_text( cr, "mm" );

    // Clip to plot box for PCB content
    cairo_save( cr );
    cairo_rectangle( cr, marginL, marginT, plotW, plotH );
    cairo_clip( cr );

    // Build layer filter set
    LSET enabledCu = board.GetEnabledLayers() & LSET::AllCuMask();
    std::unordered_set<int> visibleLayers;
    if( !opts.layerFilter.empty() )
    {
        for( PCB_LAYER_ID lid : opts.layerFilter )
            visibleLayers.insert( static_cast<int>( lid ) );
    }
    else
    {
        for( PCB_LAYER_ID lid : enabledCu.Seq() )
            visibleLayers.insert( static_cast<int>( lid ) );
    }

    auto layerVisible = [&]( PCB_LAYER_ID lid ) {
        return visibleLayers.count( static_cast<int>( lid ) ) > 0;
    };

    // 3. Board outline (Edge.Cuts)
    SHAPE_POLY_SET boardOutline;
    if( board.GetBoardPolygonOutlines( boardOutline, false ) )
    {
        cairo_set_source_rgba( cr, 0.85, 0.88, 0.92, 0.85 );
        cairo_set_line_width( cr, 1.5 );
        for( int oi = 0; oi < boardOutline.OutlineCount(); ++oi )
        {
            const SHAPE_LINE_CHAIN& lc = boardOutline.COutline( oi );
            if( lc.PointCount() < 2 )
                continue;
            auto [x0, y0] = toPx( lc.CPoint( 0 ) );
            cairo_move_to( cr, x0, y0 );
            for( int i = 1; i < lc.PointCount(); ++i )
            {
                auto [xi, yi] = toPx( lc.CPoint( i ) );
                cairo_line_to( cr, xi, yi );
            }
            cairo_close_path( cr );
            cairo_stroke( cr );
        }
    }

    // 4. Keepout zones (subtle hatched red-orange)
    for( ZONE* z : board.Zones() )
    {
        if( !z->GetIsRuleArea() )
            continue;
        const SHAPE_POLY_SET* poly = z->Outline();
        if( !poly || poly->OutlineCount() == 0 )
            continue;
        cairo_set_source_rgba( cr, 0.95, 0.35, 0.20, 0.14 );
        for( int oi = 0; oi < poly->OutlineCount(); ++oi )
        {
            const SHAPE_LINE_CHAIN& lc = poly->COutline( oi );
            if( lc.PointCount() < 3 )
                continue;
            auto [x0, y0] = toPx( lc.CPoint( 0 ) );
            cairo_move_to( cr, x0, y0 );
            for( int i = 1; i < lc.PointCount(); ++i )
            {
                auto [xi, yi] = toPx( lc.CPoint( i ) );
                cairo_line_to( cr, xi, yi );
            }
            cairo_close_path( cr );
            cairo_fill_preserve( cr );
            cairo_set_source_rgba( cr, 0.95, 0.35, 0.20, 0.5 );
            cairo_set_line_width( cr, 1.0 );
            cairo_stroke( cr );
        }
    }

    BOX2I cullBox = bbox;
    cullBox.Inflate( pcbIUScale.mmToIU( 2.0 ) );

    bool hasHighlights = !opts.targetNetCodes.empty() || !opts.blockerHandles.empty()
                         || !opts.focusHandles.empty();

    std::vector<PlacedLabel> placedLabels;

    // Helper to draw a track segment or arc
    auto drawTrack = [&]( PCB_TRACK* tr, const RGB& col, double alpha, double extraWidthPx ) {
        double wPx = std::max( 1.5, mmFromNm( tr->GetWidth() ) * scale ) + extraWidthPx;
        cairo_set_source_rgba( cr, col.r, col.g, col.b, alpha );
        cairo_set_line_width( cr, wPx );
        cairo_set_line_cap( cr, CAIRO_LINE_CAP_ROUND );
        cairo_set_line_join( cr, CAIRO_LINE_JOIN_ROUND );

        auto [x1, y1] = toPx( tr->GetStart() );
        auto [x2, y2] = toPx( tr->GetEnd() );
        if( tr->Type() == PCB_ARC_T )
        {
            PCB_ARC* arc = static_cast<PCB_ARC*>( tr );
            auto [xm, ym] = toPx( arc->GetMid() );
            cairo_move_to( cr, x1, y1 );
            cairo_line_to( cr, xm, ym );
            cairo_line_to( cr, x2, y2 );
            cairo_stroke( cr );
        }
        else
        {
            cairo_move_to( cr, x1, y1 );
            cairo_line_to( cr, x2, y2 );
            cairo_stroke( cr );
        }
    };

    // 5. Draw background (non-highlighted) tracks first, then highlighted tracks on top!
    std::vector<std::pair<PCB_TRACK*, std::string>> targetTracks;
    std::vector<std::pair<PCB_TRACK*, std::string>> blockerTracks;
    std::vector<std::pair<PCB_TRACK*, std::string>> focusTracks;
    std::vector<std::pair<PCB_VIA*, std::string>>   allVias;

    for( PCB_TRACK* tr : board.Tracks() )
    {
        if( !tr->GetBoundingBox().Intersects( cullBox ) )
            continue;

        std::string h = handles.handleForItem( tr );
        if( tr->Type() == PCB_VIA_T )
        {
            allVias.push_back( { static_cast<PCB_VIA*>( tr ), h } );
            continue;
        }

        if( !layerVisible( tr->GetLayer() ) )
            continue;

        if( opts.blockerHandles.count( h ) )
            blockerTracks.push_back( { tr, h } );
        else if( opts.focusHandles.count( h ) )
            focusTracks.push_back( { tr, h } );
        else if( opts.targetNetCodes.count( tr->GetNetCode() ) )
            targetTracks.push_back( { tr, h } );
        else
        {
            RGB    c = layerColor( tr->GetLayer() );
            double a = hasHighlights ? 0.28 : 0.72;
            drawTrack( tr, c, a, 0.0 );
        }
    }

    // 6. Draw pads (dim unrelated, brighten target pads)
    struct PadBadge
    {
        double      x, y;
        std::string label;
        bool        isTarget;
    };
    std::vector<PadBadge> padBadges;

    for( FOOTPRINT* fp : board.Footprints() )
    {
        if( !fp->GetBoundingBox( false ).Intersects( cullBox ) )
            continue;
        std::string ref = fp->GetReference().ToStdString();

        for( PAD* pad : fp->Pads() )
        {
            if( !pad->GetBoundingBox().Intersects( cullBox ) )
                continue;

            bool isTarget = opts.targetNetCodes.count( pad->GetNetCode() ) > 0;
            std::string refPin = ref + "." + pad->GetNumber().ToStdString();
            bool isFocus = opts.focusHandles.count( refPin ) > 0;

            LSET pCu = pad->GetLayerSet() & enabledCu;
            bool anyVis = false;
            PCB_LAYER_ID repLayer = F_Cu;
            for( PCB_LAYER_ID lid : pCu.Seq() )
            {
                if( layerVisible( lid ) )
                {
                    if( !anyVis )
                        repLayer = lid;
                    anyVis = true;
                }
            }
            if( !anyVis )
                continue;

            VECTOR2I pos = pad->GetPosition();
            VECTOR2I sz = pad->GetSize( repLayer );
            auto [px, py] = toPx( pos );
            double wPx = std::max( 3.0, mmFromNm( sz.x ) * scale );
            double hPx = std::max( 3.0, mmFromNm( sz.y ) * scale );

            RGB col = isTarget ? RGB{ 1.0, 0.88, 0.28 }
                               : ( isFocus ? RGB{ 1.0, 0.45, 0.22 }
                                           : ( pCu.count() > 1 ? RGB{ 0.76, 0.72, 0.48 } : layerColor( repLayer ) ) );
            double alpha = ( isTarget || isFocus ) ? 0.95 : ( hasHighlights ? 0.35 : 0.78 );

            cairo_save( cr );
            cairo_translate( cr, px, py );
            cairo_rotate( cr, -pad->GetOrientation().AsRadians() );

            cairo_set_source_rgba( cr, col.r, col.g, col.b, alpha );
            if( pad->GetShape( repLayer ) == PAD_SHAPE::CIRCLE )
            {
                cairo_arc( cr, 0, 0, 0.5 * std::max( wPx, hPx ), 0, 2.0 * M_PI );
            }
            else
            {
                cairo_rectangle( cr, -wPx * 0.5, -hPx * 0.5, wPx, hPx );
            }
            cairo_fill( cr );

            if( isTarget || isFocus )
            {
                cairo_set_source_rgba( cr, 1.0, 1.0, 1.0, 0.9 );
                cairo_set_line_width( cr, 1.3 );
                if( pad->GetShape( repLayer ) == PAD_SHAPE::CIRCLE )
                    cairo_arc( cr, 0, 0, 0.5 * std::max( wPx, hPx ) + 1.0, 0, 2.0 * M_PI );
                else
                    cairo_rectangle( cr, -wPx * 0.5 - 1.0, -hPx * 0.5 - 1.0, wPx + 2.0, hPx + 2.0 );
                cairo_stroke( cr );
            }

            // Drill hole
            VECTOR2I drill = pad->GetDrillSize();
            if( drill.x > 0 )
            {
                double dr = std::max( 1.5, mmFromNm( drill.x ) * scale * 0.5 );
                cairo_set_source_rgb( cr, 0.08, 0.10, 0.13 );
                cairo_arc( cr, 0, 0, dr, 0, 2.0 * M_PI );
                cairo_fill( cr );
            }
            cairo_restore( cr );

            if( isTarget || isFocus || opts.showAllLocalHandles )
            {
                padBadges.push_back( { px, py, refPin, isTarget || isFocus } );
            }
        }
    }

    // 7. Highlighted tracks (target net in vivid yellow, blockers in vivid magenta, focus in orange)
    for( const auto& [tr, h] : targetTracks )
    {
        drawTrack( tr, { 1.0, 0.88, 0.28 }, 0.95, 1.5 );
    }
    for( const auto& [tr, h] : focusTracks )
    {
        drawTrack( tr, { 1.0, 0.50, 0.18 }, 0.95, 1.8 );
    }
    for( const auto& [tr, h] : blockerTracks )
    {
        // Soft magenta halo + core line
        drawTrack( tr, { 1.0, 0.23, 0.60 }, 0.35, 5.0 );
        drawTrack( tr, { 1.0, 0.23, 0.60 }, 0.98, 1.8 );
    }

    // 8. Vias
    for( const auto& [via, h] : allVias )
    {
        bool isBlocker = opts.blockerHandles.count( h ) > 0;
        bool isTarget = opts.targetNetCodes.count( via->GetNetCode() ) > 0;
        bool isFocus = opts.focusHandles.count( h ) > 0;

        auto [px, py] = toPx( via->GetPosition() );
        double rOuter = std::max( 2.8, mmFromNm( via->GetWidth( F_Cu ) ) * scale * 0.5 );
        double rDrill = std::max( 1.3, mmFromNm( via->GetDrillValue() ) * scale * 0.5 );

        RGB col = isBlocker ? RGB{ 1.0, 0.23, 0.60 }
                            : ( isTarget ? RGB{ 1.0, 0.88, 0.28 }
                                         : ( isFocus ? RGB{ 1.0, 0.50, 0.18 }
                                                     : RGB{ 0.78, 0.82, 0.88 } ) );
        double alpha = ( isBlocker || isTarget || isFocus ) ? 0.98 : ( hasHighlights ? 0.35 : 0.85 );

        if( isBlocker )
        {
            cairo_new_path( cr );
            cairo_set_source_rgba( cr, 1.0, 0.23, 0.60, 0.35 );
            cairo_arc( cr, px, py, rOuter + 4.0, 0, 2.0 * M_PI );
            cairo_fill( cr );
        }

        cairo_new_path( cr );
        cairo_set_source_rgba( cr, col.r, col.g, col.b, alpha );
        cairo_arc( cr, px, py, rOuter, 0, 2.0 * M_PI );
        cairo_fill( cr );

        cairo_new_path( cr );
        cairo_set_source_rgb( cr, 0.08, 0.10, 0.13 );
        cairo_arc( cr, px, py, rDrill, 0, 2.0 * M_PI );
        cairo_fill( cr );
    }

    // 9. Proposed A* path (bright dashed lime green)
    if( opts.proposedPath.size() >= 2 )
    {
        const double dashes[] = { 6.0, 4.0 };
        cairo_set_dash( cr, dashes, 2, 0.0 );
        cairo_set_source_rgba( cr, 0.36, 1.0, 0.54, 0.92 );
        cairo_set_line_width( cr, 2.4 );
        cairo_set_line_cap( cr, CAIRO_LINE_CAP_ROUND );

        auto [x0, y0] = toPx( opts.proposedPath[0].pos );
        cairo_move_to( cr, x0, y0 );
        for( size_t i = 1; i < opts.proposedPath.size(); ++i )
        {
            auto [xi, yi] = toPx( opts.proposedPath[i].pos );
            cairo_line_to( cr, xi, yi );
        }
        cairo_stroke( cr );
        cairo_set_dash( cr, nullptr, 0, 0.0 );

        // Highlight layer-transition via nodes along proposed path
        for( size_t i = 1; i < opts.proposedPath.size(); ++i )
        {
            if( opts.proposedPath[i].layer != opts.proposedPath[i - 1].layer )
            {
                auto [vx, vy] = toPx( opts.proposedPath[i].pos );
                cairo_set_source_rgba( cr, 0.36, 1.0, 0.54, 0.95 );
                cairo_set_line_width( cr, 2.0 );
                cairo_arc( cr, vx, vy, 5.5, 0, 2.0 * M_PI );
                cairo_stroke( cr );
            }
        }
    }

    // 10. Open ratsnest edge (bright dashed cyan)
    if( opts.hasRatsnestEdge )
    {
        auto [fx, fy] = toPx( opts.ratsnestFrom );
        auto [tx, ty] = toPx( opts.ratsnestTo );

        const double dashes[] = { 7.0, 5.0 };
        cairo_set_dash( cr, dashes, 2, 0.0 );
        cairo_set_source_rgba( cr, 0.0, 0.90, 1.0, 0.95 );
        cairo_set_line_width( cr, 2.2 );
        cairo_move_to( cr, fx, fy );
        cairo_line_to( cr, tx, ty );
        cairo_stroke( cr );
        cairo_set_dash( cr, nullptr, 0, 0.0 );

        // Endpoint rings
        for( auto [ex, ey] : { std::pair{ fx, fy }, std::pair{ tx, ty } } )
        {
            cairo_new_path( cr );
            cairo_set_source_rgba( cr, 0.0, 0.90, 1.0, 0.95 );
            cairo_set_line_width( cr, 2.2 );
            cairo_arc( cr, ex, ey, 7.0, 0, 2.0 * M_PI );
            cairo_stroke( cr );
        }
    }

    // 11. Legal via spots (bright green target rings)
    for( size_t i = 0; i < opts.viaSpots.size(); ++i )
    {
        auto [vx, vy] = toPx( opts.viaSpots[i].pos );
        cairo_new_path( cr );
        cairo_set_source_rgba( cr, 0.13, 1.0, 0.53, 0.95 );
        cairo_set_line_width( cr, 1.8 );
        cairo_arc( cr, vx, vy, 6.0, 0, 2.0 * M_PI );
        cairo_stroke( cr );
        cairo_new_path( cr );
        cairo_move_to( cr, vx - 8, vy );
        cairo_line_to( cr, vx + 8, vy );
        cairo_move_to( cr, vx, vy - 8 );
        cairo_line_to( cr, vx, vy + 8 );
        cairo_stroke( cr );

        drawBadge( cr, vx, vy, "VS" + std::to_string( i + 1 ),
                   { 0.06, 0.24, 0.14 }, { 0.55, 1.0, 0.72 }, { 0.13, 1.0, 0.53 },
                   placedLabels, marginL, marginT, marginL + plotW, marginT + plotH );
    }

    // 12. DRC marker (vivid red-orange X + ring)
    if( opts.hasMarker )
    {
        auto [mx, my] = toPx( opts.markerPos );
        cairo_new_path( cr );
        cairo_set_source_rgba( cr, 1.0, 0.25, 0.18, 0.95 );
        cairo_set_line_width( cr, 2.5 );
        cairo_arc( cr, mx, my, 10.0, 0, 2.0 * M_PI );
        cairo_stroke( cr );
        cairo_move_to( cr, mx - 7, my - 7 );
        cairo_line_to( cr, mx + 7, my + 7 );
        cairo_move_to( cr, mx + 7, my - 7 );
        cairo_line_to( cr, mx - 7, my + 7 );
        cairo_stroke( cr );

        if( !opts.markerLabel.empty() )
        {
            drawBadge( cr, mx, my, opts.markerLabel,
                       { 0.36, 0.08, 0.08 }, { 1.0, 0.92, 0.92 }, { 1.0, 0.28, 0.20 },
                       placedLabels, marginL, marginT, marginL + plotW, marginT + plotH );
        }
    }

    // 13. Badges for blockers, focus items, target pads, ratsnest labels
    for( const auto& [tr, h] : blockerTracks )
    {
        VECTOR2I mid = ( tr->GetStart() + tr->GetEnd() ) / 2;
        auto [mx, my] = toPx( mid );
        drawBadge( cr, mx, my, h, { 0.34, 0.07, 0.22 }, { 1.0, 0.90, 0.96 }, { 1.0, 0.23, 0.60 },
                   placedLabels, marginL, marginT, marginL + plotW, marginT + plotH );
    }

    for( const auto& [tr, h] : focusTracks )
    {
        VECTOR2I mid = ( tr->GetStart() + tr->GetEnd() ) / 2;
        auto [mx, my] = toPx( mid );
        drawBadge( cr, mx, my, h, { 0.34, 0.16, 0.05 }, { 1.0, 0.94, 0.86 }, { 1.0, 0.50, 0.18 },
                   placedLabels, marginL, marginT, marginL + plotW, marginT + plotH );
    }

    for( const auto& [via, h] : allVias )
    {
        bool isBlocker = opts.blockerHandles.count( h ) > 0;
        bool isFocus = opts.focusHandles.count( h ) > 0;
        bool isTarget = opts.targetNetCodes.count( via->GetNetCode() ) > 0;
        if( isBlocker || isFocus || isTarget )
        {
            auto [vx, vy] = toPx( via->GetPosition() );
            RGB bg = isBlocker ? RGB{ 0.34, 0.07, 0.22 } : RGB{ 0.16, 0.20, 0.26 };
            RGB bd = isBlocker ? RGB{ 1.0, 0.23, 0.60 } : RGB{ 1.0, 0.88, 0.28 };
            drawBadge( cr, vx, vy, h, bg, { 1.0, 0.98, 0.90 }, bd,
                       placedLabels, marginL, marginT, marginL + plotW, marginT + plotH );
        }
    }

    if( opts.hasRatsnestEdge )
    {
        if( !opts.ratsnestFromLabel.empty() )
        {
            auto [fx, fy] = toPx( opts.ratsnestFrom );
            drawBadge( cr, fx, fy, opts.ratsnestFromLabel,
                       { 0.05, 0.22, 0.28 }, { 0.86, 0.98, 1.0 }, { 0.0, 0.90, 1.0 },
                       placedLabels, marginL, marginT, marginL + plotW, marginT + plotH );
        }
        if( !opts.ratsnestToLabel.empty() )
        {
            auto [tx, ty] = toPx( opts.ratsnestTo );
            drawBadge( cr, tx, ty, opts.ratsnestToLabel,
                       { 0.05, 0.22, 0.28 }, { 0.86, 0.98, 1.0 }, { 0.0, 0.90, 1.0 },
                       placedLabels, marginL, marginT, marginL + plotW, marginT + plotH );
        }
    }

    for( const PadBadge& pb : padBadges )
    {
        if( pb.label == opts.ratsnestFromLabel || pb.label == opts.ratsnestToLabel )
            continue;
        if( pb.isTarget )
            drawBadge( cr, pb.x, pb.y, pb.label,
                       { 0.26, 0.22, 0.06 }, { 1.0, 0.96, 0.72 }, { 1.0, 0.88, 0.28 },
                       placedLabels, marginL, marginT, marginL + plotW, marginT + plotH );
    }

    cairo_restore( cr ); // end plot clip

    // Plot frame border
    cairo_set_source_rgba( cr, 0.45, 0.52, 0.62, 0.85 );
    cairo_set_line_width( cr, 1.2 );
    cairo_rectangle( cr, marginL, marginT, plotW, plotH );
    cairo_stroke( cr );

    // 14. Header title & compact legend bar
    cairo_set_source_rgb( cr, 0.11, 0.14, 0.19 );
    cairo_rectangle( cr, 0, 0, imgW, headerH );
    cairo_fill( cr );

    cairo_select_font_face( cr, "sans-serif", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_BOLD );
    cairo_set_font_size( cr, 13.0 );
    cairo_set_source_rgb( cr, 0.94, 0.96, 0.98 );
    std::string title = opts.title.empty() ? "kicad-pns focus view" : opts.title;
    cairo_move_to( cr, 14, 22 );
    cairo_show_text( cr, title.c_str() );

    // Legend swatches on right side of header
    struct LegendItem
    {
        const char* name;
        RGB         col;
    };
    static const LegendItem legend[] = {
        { "F.Cu", { 0.90, 0.34, 0.34 } },
        { "B.Cu", { 0.32, 0.62, 0.96 } },
        { "Target", { 1.0, 0.88, 0.28 } },
        { "Blocker", { 1.0, 0.23, 0.60 } },
        { "Open", { 0.0, 0.90, 1.0 } },
        { "ViaSpot", { 0.13, 1.0, 0.53 } }
    };

    cairo_select_font_face( cr, "monospace", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_NORMAL );
    cairo_set_font_size( cr, 10.5 );
    double lx = imgW - 14.0;
    for( int i = 5; i >= 0; --i )
    {
        cairo_text_extents_t ext;
        cairo_text_extents( cr, legend[i].name, &ext );
        lx -= ( ext.width + 20.0 );
        if( lx < imgW * 0.42 )
            break;

        cairo_set_source_rgb( cr, legend[i].col.r, legend[i].col.g, legend[i].col.b );
        cairo_rectangle( cr, lx, 12, 9, 9 );
        cairo_fill( cr );

        cairo_set_source_rgb( cr, 0.82, 0.86, 0.92 );
        cairo_move_to( cr, lx + 13, 20 );
        cairo_show_text( cr, legend[i].name );
    }

    cairo_status_t writeStatus = cairo_surface_write_to_png( surface, outputPath.c_str() );
    cairo_destroy( cr );
    cairo_surface_destroy( surface );

    if( writeStatus != CAIRO_STATUS_SUCCESS )
    {
        res.error = std::string( "Failed to write PNG: " ) + cairo_status_to_string( writeStatus );
        return res;
    }

    res.ok = true;
    res.widthPx = imgW;
    res.heightPx = imgH;
    return res;
}
