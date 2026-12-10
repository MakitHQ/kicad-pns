/*
 * Native KiCad 10.0.4 authoring commands for headless kicad-pns:
 *   - place_footprints: batch footprint placement, rotation, flip, silkscreen
 *     text visibility/offset, and Edge.Cuts board outline replacement.
 *   - sync_netlist: headless "Update PCB from Schematic" using KiCad's native
 *     KICAD_NETLIST_READER, NETLIST, LIBRARY_TABLE, and PCB_IO_KICAD_SEXPR.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include "pns_session.h"

#include <pns_router.h>

#include <base_units.h>
#include <board.h>
#include <board_design_settings.h>
#include <component_classes/component_class.h>
#include <component_classes/component_class_manager.h>
#include <connectivity/connectivity_data.h>
#include <eda_shape.h>
#include <footprint.h>
#include <libraries/library_table.h>
#include <netinfo.h>
#include <netlist_reader/netlist_reader.h>
#include <netlist_reader/pcb_netlist.h>
#include <pad.h>
#include <pcb_field.h>
#include <pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <richio.h>
#include <stroke_params.h>
#include <template_fieldnames.h>
#include <zone.h>

#include <wx/filename.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using json = nlohmann::json;
namespace fs = std::filesystem;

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

std::string toLowerAscii( std::string s )
{
    std::transform( s.begin(), s.end(), s.begin(),
                    []( unsigned char c ) { return static_cast<char>( std::tolower( c ) ); } );
    return s;
}

std::string getEnvStr( const char* name )
{
    const char* val = std::getenv( name );
    return val ? std::string( val ) : std::string();
}

// Parse side string into bool wantBottom ("top"/"front"/"F.Cu" -> false, "bottom"/"back"/"B.Cu" -> true)
bool parseSideToBottom( const std::string& raw )
{
    std::string s = toLowerAscii( raw );
    if( s == "top" || s == "front" || s == "f.cu" )
        return false;
    if( s == "bottom" || s == "back" || s == "b.cu" )
        return true;

    throw std::runtime_error( "Invalid footprint side '" + raw
                              + "' (expected \"top\" or \"bottom\")" );
}

struct PlacementSpec
{
    std::string                 ref;
    std::optional<double>       xMm;
    std::optional<double>       yMm;
    std::optional<double>       rotationDeg;
    std::optional<bool>         wantBottom;
    std::optional<bool>         refVisible;
    std::optional<bool>         valueVisible;
    std::optional<VECTOR2I>     refOffsetNm;
};

struct OutlineSpec
{
    bool                  present = false;
    std::string           kind; // "rect" | "polygon"
    double                minX = 0.0;
    double                minY = 0.0;
    double                maxX = 0.0;
    double                maxY = 0.0;
    double                cornerRadius = 0.0;
    std::vector<VECTOR2I> polygonPts;
};

OutlineSpec parseOutlineSpec( const json& outlineJson )
{
    OutlineSpec spec;
    if( outlineJson.is_null() )
        return spec;

    if( !outlineJson.is_object() || !outlineJson.contains( "kind" ) || !outlineJson["kind"].is_string() )
        throw std::runtime_error( "'board_outline' must be an object with string field 'kind' (\"rect\" | \"polygon\")" );

    spec.present = true;
    spec.kind = toLowerAscii( outlineJson["kind"].get<std::string>() );

    if( spec.kind == "rect" )
    {
        for( const char* k : { "min_x_mm", "min_y_mm", "max_x_mm", "max_y_mm" } )
        {
            if( !outlineJson.contains( k ) || !outlineJson[k].is_number() )
                throw std::runtime_error( std::string( "Rect board_outline requires numeric field '" ) + k + "'" );
        }

        spec.minX = outlineJson["min_x_mm"].get<double>();
        spec.minY = outlineJson["min_y_mm"].get<double>();
        spec.maxX = outlineJson["max_x_mm"].get<double>();
        spec.maxY = outlineJson["max_y_mm"].get<double>();

        if( !( spec.maxX > spec.minX ) || !( spec.maxY > spec.minY ) )
            throw std::runtime_error( "Rect board_outline requires max_x_mm > min_x_mm and max_y_mm > min_y_mm" );

        if( outlineJson.contains( "corner_radius_mm" ) && !outlineJson["corner_radius_mm"].is_null() )
        {
            if( !outlineJson["corner_radius_mm"].is_number() )
                throw std::runtime_error( "Rect board_outline 'corner_radius_mm' must be a number" );
            spec.cornerRadius = outlineJson["corner_radius_mm"].get<double>();
            double maxRadius = 0.5 * std::min( spec.maxX - spec.minX, spec.maxY - spec.minY );
            if( spec.cornerRadius < 0.0 || spec.cornerRadius > maxRadius + 1e-6 )
                throw std::runtime_error( "Rect board_outline 'corner_radius_mm' must be between 0 and half the shorter side" );
            if( spec.cornerRadius > maxRadius )
                spec.cornerRadius = maxRadius;
        }
    }
    else if( spec.kind == "polygon" )
    {
        if( !outlineJson.contains( "points_mm" ) || !outlineJson["points_mm"].is_array() )
            throw std::runtime_error( "Polygon board_outline requires array field 'points_mm'" );

        for( const json& pt : outlineJson["points_mm"] )
        {
            if( !pt.is_array() || pt.size() != 2 || !pt[0].is_number() || !pt[1].is_number() )
                throw std::runtime_error( "Each entry in board_outline.points_mm must be [x_mm, y_mm]" );

            VECTOR2I v( nmFromMm( pt[0].get<double>() ), nmFromMm( pt[1].get<double>() ) );
            if( spec.polygonPts.empty() || spec.polygonPts.back() != v )
                spec.polygonPts.push_back( v );
        }

        if( spec.polygonPts.size() >= 2 && spec.polygonPts.front() == spec.polygonPts.back() )
            spec.polygonPts.pop_back();

        if( spec.polygonPts.size() < 3 )
            throw std::runtime_error( "Polygon board_outline requires at least 3 distinct vertices" );
    }
    else
    {
        throw std::runtime_error( "Unknown board_outline kind '" + spec.kind + "' (expected \"rect\" or \"polygon\")" );
    }

    return spec;
}

void replaceBoardOutline( BOARD* board, const OutlineSpec& spec )
{
    std::vector<BOARD_ITEM*> oldEdges;
    for( BOARD_ITEM* item : board->Drawings() )
    {
        if( item && item->Type() == PCB_SHAPE_T && item->GetLayer() == Edge_Cuts )
            oldEdges.push_back( item );
    }

    for( BOARD_ITEM* item : oldEdges )
    {
        board->Remove( item );
        delete item;
    }

    const int edgeStrokeNm = nmFromMm( 0.05 );

    auto addSeg = [&]( const VECTOR2I& a, const VECTOR2I& b ) {
        if( a == b )
            return;
        PCB_SHAPE* seg = new PCB_SHAPE( board, SHAPE_T::SEGMENT );
        seg->SetLayer( Edge_Cuts );
        seg->SetStart( a );
        seg->SetEnd( b );
        seg->SetStroke( STROKE_PARAMS( edgeStrokeNm, LINE_STYLE::SOLID ) );
        seg->SetFillMode( FILL_T::NO_FILL );
        board->Add( seg, ADD_MODE::APPEND );
    };

    auto addArc = [&]( const VECTOR2I& start, const VECTOR2I& mid, const VECTOR2I& end ) {
        PCB_SHAPE* arc = new PCB_SHAPE( board, SHAPE_T::ARC );
        arc->SetLayer( Edge_Cuts );
        arc->SetArcGeometry( start, mid, end );
        arc->SetStroke( STROKE_PARAMS( edgeStrokeNm, LINE_STYLE::SOLID ) );
        arc->SetFillMode( FILL_T::NO_FILL );
        board->Add( arc, ADD_MODE::APPEND );
    };

    if( spec.kind == "rect" )
    {
        int x0 = nmFromMm( spec.minX );
        int y0 = nmFromMm( spec.minY );
        int x1 = nmFromMm( spec.maxX );
        int y1 = nmFromMm( spec.maxY );
        int r = nmFromMm( spec.cornerRadius );

        if( r <= 0 )
        {
            addSeg( VECTOR2I( x0, y0 ), VECTOR2I( x1, y0 ) );
            addSeg( VECTOR2I( x1, y0 ), VECTOR2I( x1, y1 ) );
            addSeg( VECTOR2I( x1, y1 ), VECTOR2I( x0, y1 ) );
            addSeg( VECTOR2I( x0, y1 ), VECTOR2I( x0, y0 ) );
        }
        else
        {
            const int d = static_cast<int>( std::llround( static_cast<double>( r ) / std::sqrt( 2.0 ) ) );

            // Top edge & top-right corner arc (KiCad coordinates: +x right, +y down)
            addSeg( VECTOR2I( x0 + r, y0 ), VECTOR2I( x1 - r, y0 ) );
            addArc( VECTOR2I( x1 - r, y0 ), VECTOR2I( x1 - r + d, y0 + r - d ), VECTOR2I( x1, y0 + r ) );

            // Right edge & bottom-right corner arc
            addSeg( VECTOR2I( x1, y0 + r ), VECTOR2I( x1, y1 - r ) );
            addArc( VECTOR2I( x1, y1 - r ), VECTOR2I( x1 - r + d, y1 - r + d ), VECTOR2I( x1 - r, y1 ) );

            // Bottom edge & bottom-left corner arc
            addSeg( VECTOR2I( x1 - r, y1 ), VECTOR2I( x0 + r, y1 ) );
            addArc( VECTOR2I( x0 + r, y1 ), VECTOR2I( x0 + r - d, y1 - r + d ), VECTOR2I( x0, y1 - r ) );

            // Left edge & top-left corner arc
            addSeg( VECTOR2I( x0, y1 - r ), VECTOR2I( x0, y0 + r ) );
            addArc( VECTOR2I( x0, y0 + r ), VECTOR2I( x0 + r - d, y0 + r - d ), VECTOR2I( x0 + r, y0 ) );
        }
    }
    else if( spec.kind == "polygon" )
    {
        const size_t n = spec.polygonPts.size();
        for( size_t i = 0; i < n; ++i )
            addSeg( spec.polygonPts[i], spec.polygonPts[( i + 1 ) % n] );
    }

    board->UpdateBoardOutline();
}

// ---------------------------------------------------------------------------
// Headless Footprint Library Resolver for sync_netlist
// ---------------------------------------------------------------------------

bool hasPrettyLibraries( const fs::path& dir )
{
    std::error_code ec;
    if( dir.empty() || !fs::is_directory( dir, ec ) )
        return false;
    for( const auto& entry : fs::directory_iterator( dir, ec ) )
    {
        if( entry.is_directory( ec ) && entry.path().extension() == ".pretty" )
            return true;
    }
    return false;
}

class FootprintResolver
{
public:
    FootprintResolver( const std::string& projectDir,
                       const std::vector<std::string>& fpLibTablePaths,
                       const std::vector<std::string>& searchDirs )
        : m_projectDir( projectDir )
    {
        // Seed path expansion variables from environment and project_dir.
        if( !m_projectDir.empty() )
            m_vars["KIPRJMOD"] = m_projectDir;

        // Only inherit KICAD*_FOOTPRINT_DIR from process environment if it actually points
        // to an existing directory containing *.pretty libraries (PGM_BASE::InitPgm auto-sets
        // KICAD10_FOOTPRINT_DIR to <bundle>/Contents/SharedSupport/footprints even when the
        // optional stdlibs pack is installed elsewhere).
        for( const char* varName : { "KICAD10_FOOTPRINT_DIR", "KICAD9_FOOTPRINT_DIR",
                                     "KICAD8_FOOTPRINT_DIR", "KICAD7_FOOTPRINT_DIR",
                                     "KICAD6_FOOTPRINT_DIR", "KICAD_FOOTPRINT_DIR" } )
        {
            std::string val = getEnvStr( varName );
            if( !val.empty() && hasPrettyLibraries( fs::path( val ) ) )
                m_vars[varName] = val;
        }

        // Record fallback search directories (including direct .pretty roots).
        auto addSearchDir = [&]( const fs::path& dir ) {
            std::error_code ec;
            if( dir.empty() || !fs::exists( dir, ec ) || !fs::is_directory( dir, ec ) )
                return;
            fs::path norm = fs::weakly_canonical( dir, ec );
            std::string key = ec ? dir.string() : norm.string();
            if( m_seenSearchDirs.insert( key ).second )
                m_searchDirs.push_back( key );
        };

        for( const std::string& d : searchDirs )
        {
            fs::path p( d );
            addSearchDir( p );
            addSearchDir( p / "footprints" );
            addSearchDir( p / "lib" );
        }

        if( !m_projectDir.empty() )
        {
            fs::path p( m_projectDir );
            addSearchDir( p );
            addSearchDir( p / "lib" );
            addSearchDir( p / "footprints" );
        }

        for( const char* varName : { "KICAD10_FOOTPRINT_DIR", "KICAD_FOOTPRINT_DIR" } )
        {
            auto it = m_vars.find( varName );
            if( it != m_vars.end() )
                addSearchDir( fs::path( it->second ) );
        }

        // Infer KICAD10_FOOTPRINT_DIR from fp_lib_table_path or searchDirs if unset/empty.
        if( !m_vars.count( "KICAD10_FOOTPRINT_DIR" ) )
        {
            for( const std::string& tbl : fpLibTablePaths )
            {
                fs::path tblDir = fs::path( tbl ).parent_path();
                if( hasPrettyLibraries( tblDir / "footprints" ) )
                {
                    fs::path fpDir = tblDir / "footprints";
                    m_vars["KICAD10_FOOTPRINT_DIR"] = fpDir.string();
                    addSearchDir( fpDir );
                    break;
                }
                if( tblDir.filename() == "template"
                    && hasPrettyLibraries( tblDir.parent_path() / "footprints" ) )
                {
                    fs::path fpDir = tblDir.parent_path() / "footprints";
                    m_vars["KICAD10_FOOTPRINT_DIR"] = fpDir.string();
                    addSearchDir( fpDir );
                    break;
                }
            }
        }
        if( !m_vars.count( "KICAD10_FOOTPRINT_DIR" ) )
        {
            for( const std::string& d : m_searchDirs )
            {
                fs::path p( d );
                if( hasPrettyLibraries( p ) )
                {
                    m_vars["KICAD10_FOOTPRINT_DIR"] = p.string();
                    break;
                }
            }
        }
        if( auto it10 = m_vars.find( "KICAD10_FOOTPRINT_DIR" ); it10 != m_vars.end() )
        {
            for( const char* alias : { "KICAD9_FOOTPRINT_DIR", "KICAD8_FOOTPRINT_DIR", "KICAD_FOOTPRINT_DIR" } )
            {
                if( !m_vars.count( alias ) )
                    m_vars[alias] = it10->second;
            }
        }

        // Load fp-lib-table files in priority order (explicit -> project -> searchDirs -> config).
        std::vector<std::string> tableCandidates;
        for( const std::string& tbl : fpLibTablePaths )
            tableCandidates.push_back( tbl );

        if( !m_projectDir.empty() )
            tableCandidates.push_back( ( fs::path( m_projectDir ) / "fp-lib-table" ).string() );

        for( const std::string& d : searchDirs )
        {
            fs::path p( d );
            tableCandidates.push_back( ( p / "fp-lib-table" ).string() );
            tableCandidates.push_back( ( p / "template" / "fp-lib-table" ).string() );
        }

        std::string cfgHome = getEnvStr( "KICAD_CONFIG_HOME" );
        if( cfgHome.empty() )
        {
            std::string xdg = getEnvStr( "XDG_CONFIG_HOME" );
            if( !xdg.empty() )
                cfgHome = ( fs::path( xdg ) / "kicad" ).string();
        }
        if( !cfgHome.empty() )
        {
            tableCandidates.push_back( ( fs::path( cfgHome ) / "10.0" / "fp-lib-table" ).string() );
            tableCandidates.push_back( ( fs::path( cfgHome ) / "fp-lib-table" ).string() );
        }

        std::unordered_set<std::string> loadedTables;
        for( const std::string& tblPath : tableCandidates )
        {
            std::error_code ec;
            if( tblPath.empty() || !fs::is_regular_file( tblPath, ec ) )
                continue;
            fs::path norm = fs::weakly_canonical( tblPath, ec );
            std::string key = ec ? tblPath : norm.string();
            if( !loadedTables.insert( key ).second )
                continue;

            loadTableFile( key );
        }
    }

    FOOTPRINT* loadFootprint( const LIB_ID& fpid, std::string& outError )
    {
        if( fpid.empty() )
        {
            outError = "No footprint assigned";
            return nullptr;
        }

        const std::string libNick = std::string( fpid.GetLibNickname() );
        const std::string fpName = std::string( fpid.GetLibItemName() );

        if( fpName.empty() )
        {
            outError = "Empty footprint item name in '" + std::string( fpid.Format() ) + "'";
            return nullptr;
        }

        std::string prettyDir;
        if( !libNick.empty() )
        {
            prettyDir = resolveLibraryDir( libNick );
            if( prettyDir.empty() )
            {
                outError = "Footprint library '" + libNick + "' not found in fp-lib-table or search dirs";
                return nullptr;
            }
        }
        else
        {
            // Legacy FPID without library nickname: scan known libraries & search dirs.
            prettyDir = findLegacyFootprintDir( fpName );
            if( prettyDir.empty() )
            {
                outError = "Legacy footprint '" + fpName + "' not found in any configured library";
                return nullptr;
            }
        }

        return loadFromPrettyDir( prettyDir, fpName, outError );
    }

    const std::vector<std::string>& warnings() const { return m_warnings; }

private:
    std::string expandVars( const std::string& raw, const fs::path& tableParentDir ) const
    {
        std::string result = raw;

        for( int pass = 0; pass < 8; ++pass )
        {
            size_t pos = result.find( "${" );
            if( pos == std::string::npos )
                break;

            bool replacedAny = false;
            std::string next;
            size_t cur = 0;

            while( cur < result.size() )
            {
                size_t open = result.find( "${", cur );
                if( open == std::string::npos )
                {
                    next.append( result, cur, std::string::npos );
                    break;
                }
                next.append( result, cur, open - cur );
                size_t close = result.find( '}', open + 2 );
                if( close == std::string::npos )
                {
                    next.append( result, open, std::string::npos );
                    break;
                }

                std::string varName = result.substr( open + 2, close - ( open + 2 ) );
                std::string val;
                auto it = m_vars.find( varName );
                if( it != m_vars.end() )
                {
                    val = it->second;
                    replacedAny = true;
                }
                else
                {
                    std::string envVal = getEnvStr( varName.c_str() );
                    if( !envVal.empty() )
                    {
                        val = envVal;
                        replacedAny = true;
                    }
                    else
                    {
                        val = result.substr( open, close - open + 1 );
                    }
                }

                next.append( val );
                cur = close + 1;
            }

            result = std::move( next );
            if( !replacedAny )
                break;
        }

        fs::path p( result );
        if( p.is_relative() )
        {
            if( !tableParentDir.empty() )
                p = tableParentDir / p;
            else if( !m_projectDir.empty() )
                p = fs::path( m_projectDir ) / p;
        }
        return p.lexically_normal().string();
    }

    void loadTableFile( const std::string& tablePath )
    {
        try
        {
            LIBRARY_TABLE tbl( wxFileName( wxString::FromUTF8( tablePath ) ),
                               LIBRARY_TABLE_SCOPE::PROJECT,
                               LIBRARY_TABLE_TYPE::FOOTPRINT );
            if( !tbl.IsOk() )
            {
                m_warnings.push_back( "Could not parse fp-lib-table '" + tablePath + "': "
                                      + tbl.ErrorDescription().ToStdString() );
                return;
            }

            fs::path tblDir = fs::path( tablePath ).parent_path();

            for( const LIBRARY_TABLE_ROW& row : tbl.Rows() )
            {
                if( row.Disabled() )
                    continue;

                std::string nick = row.Nickname().ToStdString();
                if( nick.empty() || m_libPaths.count( nick ) )
                    continue;

                std::string expanded = expandVars( row.URI().ToStdString(), tblDir );
                m_libPaths[nick] = expanded;
            }
        }
        catch( const std::exception& e )
        {
            m_warnings.push_back( "Error reading fp-lib-table '" + tablePath + "': " + e.what() );
        }
    }

    std::string resolveLibraryDir( const std::string& libNick ) const
    {
        std::error_code ec;

        auto it = m_libPaths.find( libNick );
        if( it != m_libPaths.end() && fs::is_directory( it->second, ec ) )
            return it->second;

        const std::string prettyName = libNick + ".pretty";
        for( const std::string& root : m_searchDirs )
        {
            fs::path rp( root );
            if( rp.filename() == prettyName && fs::is_directory( rp, ec ) )
                return rp.string();
            fs::path candidate = rp / prettyName;
            if( fs::is_directory( candidate, ec ) )
                return candidate.string();
        }

        // Also check direct path if libNick was already registered but didn't exist at first check
        if( it != m_libPaths.end() )
            return it->second;

        return std::string();
    }

    std::string findLegacyFootprintDir( const std::string& fpName ) const
    {
        std::error_code ec;
        const std::string modFile = fpName + ".kicad_mod";

        for( const auto& [nick, dir] : m_libPaths )
        {
            if( fs::is_regular_file( fs::path( dir ) / modFile, ec ) )
                return dir;
        }

        for( const std::string& root : m_searchDirs )
        {
            fs::path rp( root );
            if( rp.extension() == ".pretty" && fs::is_regular_file( rp / modFile, ec ) )
                return rp.string();

            if( !fs::is_directory( rp, ec ) )
                continue;

            for( const auto& entry : fs::directory_iterator( rp, ec ) )
            {
                if( entry.is_directory( ec ) && entry.path().extension() == ".pretty" )
                {
                    if( fs::is_regular_file( entry.path() / modFile, ec ) )
                        return entry.path().string();
                }
            }
        }

        return std::string();
    }

    FOOTPRINT* loadFromPrettyDir( const std::string& prettyDir,
                                  const std::string& fpName,
                                  std::string& outError )
    {
        const std::string cacheKey = prettyDir + "\n" + fpName;
        auto cit = m_fpCache.find( cacheKey );
        if( cit != m_fpCache.end() )
        {
            FOOTPRINT* dup = static_cast<FOOTPRINT*>( cit->second->Duplicate( IGNORE_PARENT_GROUP ) );
            dup->SetParent( nullptr );
            return dup;
        }

        std::error_code ec;
        fs::path modPath = fs::path( prettyDir ) / ( fpName + ".kicad_mod" );

        if( fs::is_regular_file( modPath, ec ) )
        {
            std::ifstream ifs( modPath, std::ios::binary );
            if( !ifs.is_open() )
            {
                outError = "Failed to open footprint file: " + modPath.string();
                return nullptr;
            }

            std::ostringstream oss;
            oss << ifs.rdbuf();
            std::string raw = oss.str();

            // Decode explicitly as UTF-8 so env -i / C locale never breaks symbols like 'µ' or '±'.
            wxString wxContent = wxString::FromUTF8( raw.data(), raw.size() );
            if( wxContent.IsEmpty() && !raw.empty() )
                wxContent = wxString( raw.c_str(), wxConvISO8859_1 );

            try
            {
                BOARD_ITEM* parsed = m_io.Parse( wxContent );
                if( !parsed )
                {
                    outError = "Parser returned null for footprint file: " + modPath.string();
                    return nullptr;
                }
                if( parsed->Type() != PCB_FOOTPRINT_T )
                {
                    delete parsed;
                    outError = "File did not contain a footprint: " + modPath.string();
                    return nullptr;
                }

                std::unique_ptr<FOOTPRINT> cached( static_cast<FOOTPRINT*>( parsed ) );
                FOOTPRINT* dup = static_cast<FOOTPRINT*>( cached->Duplicate( IGNORE_PARENT_GROUP ) );
                dup->SetParent( nullptr );
                m_fpCache.emplace( cacheKey, std::move( cached ) );
                return dup;
            }
            catch( const IO_ERROR& ioe )
            {
                outError = "Parse error in '" + modPath.string() + "': " + ioe.What().ToStdString();
                return nullptr;
            }
            catch( const std::exception& e )
            {
                outError = "Error parsing '" + modPath.string() + "': " + e.what();
                return nullptr;
            }
        }

        // Fallback to KiCad's FootprintLoad (handles case-insensitive / alternative cache matching).
        try
        {
            FOOTPRINT* loaded = m_io.FootprintLoad( wxString::FromUTF8( prettyDir ),
                                                    wxString::FromUTF8( fpName ),
                                                    false );
            if( loaded )
            {
                loaded->SetParent( nullptr );
                return loaded;
            }
        }
        catch( const IO_ERROR& ioe )
        {
            outError = ioe.What().ToStdString();
            return nullptr;
        }
        catch( const std::exception& e )
        {
            outError = e.what();
            return nullptr;
        }

        outError = "Footprint '" + fpName + ".kicad_mod' not found in '" + prettyDir + "'";
        return nullptr;
    }

    std::string                                               m_projectDir;
    std::unordered_map<std::string, std::string>              m_vars;
    std::unordered_map<std::string, std::string>              m_libPaths;
    std::vector<std::string>                                  m_searchDirs;
    std::unordered_set<std::string>                           m_seenSearchDirs;
    std::unordered_map<std::string, std::unique_ptr<FOOTPRINT>> m_fpCache;
    std::vector<std::string>                                  m_warnings;
    PCB_IO_KICAD_SEXPR                                        m_io;
};

bool fpidMatches( const LIB_ID& boardFpid, const LIB_ID& expectedFpid )
{
    if( expectedFpid.IsLegacy() )
        return boardFpid.GetLibItemName() == expectedFpid.GetLibItemName();
    return boardFpid == expectedFpid;
}

KIID_PATH componentFullPath( const COMPONENT* comp )
{
    KIID_PATH p = comp->GetPath();
    if( !comp->GetKIIDs().empty() )
        p.push_back( comp->GetKIIDs().front() );
    return p;
}

bool footprintMatchesComponentPath( const FOOTPRINT* fp, const COMPONENT* comp )
{
    const KIID_PATH& fpPath = fp->GetPath();
    if( fpPath.empty() )
        return false;

    if( comp->GetKIIDs().empty() )
        return fpPath == comp->GetPath();

    for( const KIID& uuid : comp->GetKIIDs() )
    {
        KIID_PATH candidate = comp->GetPath();
        candidate.push_back( uuid );
        if( fpPath == candidate )
            return true;
    }
    return false;
}

// Synchronize footprint metadata, fields, attributes, component class, and pad nets from a netlist COMPONENT.
bool syncFootprintFromComponent( BOARD* board,
                                 FOOTPRINT* fp,
                                 COMPONENT* comp,
                                 bool updateFields,
                                 bool removeExtraFields,
                                 const std::set<wxString>& schematicNetNames,
                                 std::map<wxString, wxString>& oldToNewNets,
                                 std::vector<std::string>& warnings )
{
    bool changed = false;

    if( fp->GetReference() != comp->GetReference() )
    {
        fp->SetReference( comp->GetReference() );
        changed = true;
    }

    if( fp->GetValue() != comp->GetValue() )
    {
        fp->SetValue( comp->GetValue() );
        changed = true;
    }

    KIID_PATH newPath = componentFullPath( comp );
    if( fp->GetPath() != newPath )
    {
        fp->SetPath( newPath );
        changed = true;
    }

    // Sheetname, sheetfile, and footprint filters
    wxString sheetname;
    wxString sheetfile;
    wxString fpFilters;

    wxString humanPath = comp->GetHumanReadablePath();
    if( !humanPath.empty() )
        sheetname = humanPath;
    else if( comp->GetProperties().count( wxT( "Sheetname" ) ) > 0 )
        sheetname = comp->GetProperties().at( wxT( "Sheetname" ) );

    if( comp->GetProperties().count( wxT( "Sheetfile" ) ) > 0 )
        sheetfile = comp->GetProperties().at( wxT( "Sheetfile" ) );

    if( comp->GetProperties().count( wxT( "ki_fp_filters" ) ) > 0 )
        fpFilters = comp->GetProperties().at( wxT( "ki_fp_filters" ) );

    if( sheetname != fp->GetSheetname() )
    {
        fp->SetSheetname( sheetname );
        changed = true;
    }
    if( sheetfile != fp->GetSheetfile() )
    {
        fp->SetSheetfile( sheetfile );
        changed = true;
    }
    if( fpFilters != fp->GetFilters() )
    {
        fp->SetFilters( fpFilters );
        changed = true;
    }

    // Fields (Datasheet, Description, LCSC, MPN, and all user fields)
    nlohmann::ordered_map<wxString, wxString> compFields = comp->GetFields();
    compFields.erase( GetCanonicalFieldName( FIELD_T::REFERENCE ) );
    compFields.erase( GetCanonicalFieldName( FIELD_T::VALUE ) );
    compFields.erase( GetCanonicalFieldName( FIELD_T::FOOTPRINT ) );
    compFields.erase( wxT( "Component Class" ) );

    if( updateFields )
    {
        for( const auto& [name, value] : compFields )
        {
            if( fp->HasField( name ) )
            {
                PCB_FIELD* existing = fp->GetField( name );
                if( existing && existing->GetText() != value )
                {
                    existing->SetText( value );
                    changed = true;
                }
            }
            else
            {
                PCB_FIELD* newField = new PCB_FIELD( fp, FIELD_T::USER );
                fp->Add( newField );
                newField->SetName( name );
                newField->SetText( value );
                newField->SetVisible( false );
                newField->SetLayer( fp->GetLayer() == F_Cu ? F_Fab : B_Fab );
                newField->SetPosition( fp->GetPosition() );
                newField->Rotate( fp->GetPosition(), fp->GetOrientation() );
                newField->StyleFromSettings( board->GetDesignSettings(), true );
                changed = true;
            }
        }
    }

    if( removeExtraFields )
    {
        std::vector<PCB_FIELD*> fieldList;
        fp->GetFields( fieldList, false );
        for( PCB_FIELD* field : fieldList )
        {
            if( !field || field->IsMandatory() )
                continue;
            if( compFields.count( field->GetName() ) == 0 )
            {
                fp->Remove( field );
                delete field;
                changed = true;
            }
        }
    }

    // Fabrication attributes (DNP, exclude_from_bom, exclude_from_pos_files)
    if( updateFields )
    {
        auto syncAttrFlag = [&]( const wxString& propKey, int flagBit ) {
            bool want = comp->GetProperties().count( propKey ) > 0;
            bool have = ( fp->GetAttributes() & flagBit ) != 0;
            if( want != have )
            {
                int attrs = fp->GetAttributes();
                if( want )
                    attrs |= flagBit;
                else
                    attrs &= ~flagBit;
                fp->SetAttributes( attrs );
                changed = true;
            }
        };

        syncAttrFlag( wxT( "exclude_from_bom" ), FP_EXCLUDE_FROM_BOM );
        syncAttrFlag( wxT( "dnp" ), FP_DNP );
        syncAttrFlag( wxT( "exclude_from_pos_files" ), FP_EXCLUDE_FROM_POS_FILES );

        if( comp->GetDuplicatePadNumbersAreJumpers() != fp->GetDuplicatePadNumbersAreJumpers() )
        {
            fp->SetDuplicatePadNumbersAreJumpers( comp->GetDuplicatePadNumbersAreJumpers() );
            changed = true;
        }
        if( comp->JumperPadGroups() != fp->JumperPadGroups() )
        {
            fp->JumperPadGroups() = comp->JumperPadGroups();
            changed = true;
        }
    }

    // Component class
    COMPONENT_CLASS* newClass = board->GetComponentClassManager().GetEffectiveStaticComponentClass(
            comp->GetComponentClassNames() );
    if( newClass && fp->GetStaticComponentClass() != newClass )
    {
        fp->SetStaticComponentClass( newClass );
        changed = true;
    }

    // Multi-unit info
    if( !comp->GetUnitInfo().empty() )
    {
        std::vector<FOOTPRINT::FP_UNIT_INFO> units;
        units.reserve( comp->GetUnitInfo().size() );
        for( const COMPONENT::UNIT_INFO& u : comp->GetUnitInfo() )
            units.push_back( { u.m_unitName, u.m_pins } );
        fp->SetUnitInfo( units );
    }

    // Pad nets, pin functions, and pin types
    std::set<wxString> ncPadNetnames;

    for( PAD* pad : fp->Pads() )
    {
        const COMPONENT_NET& net = comp->GetNet( pad->GetNumber() );
        wxString pinFunction = net.IsValid() ? net.GetPinFunction() : wxString();
        wxString pinType = net.IsValid() ? net.GetPinType() : wxString();

        if( pad->GetPinFunction() != pinFunction )
        {
            pad->SetPinFunction( pinFunction );
            changed = true;
        }
        if( pad->GetPinType() != pinType )
        {
            pad->SetPinType( pinType );
            changed = true;
        }

        if( !net.IsValid() || !pad->IsOnCopperLayer() )
        {
            if( !pad->GetNetname().IsEmpty() )
            {
                pad->SetNetCode( NETINFO_LIST::UNCONNECTED );
                pad->SetPinFunction( wxEmptyString );
                changed = true;
            }
            else if( pad->IsOnCopperLayer() && !pad->GetNumber().IsEmpty() )
            {
                warnings.push_back( "No net found for component " + fp->GetReference().ToStdString()
                                    + " pad " + pad->GetNumber().ToStdString() );
                pad->SetNetCode( NETINFO_LIST::UNCONNECTED );
            }
            else
            {
                pad->SetNetCode( NETINFO_LIST::UNCONNECTED );
            }
            continue;
        }

        wxString netName = net.GetNetName();
        if( pad->IsNoConnectPad() )
        {
            for( int jj = 1;
                 !ncPadNetnames.insert( netName ).second
                     || ( netName != net.GetNetName() && schematicNetNames.count( netName ) );
                 ++jj )
            {
                netName = wxString::Format( wxS( "%s_%d" ), net.GetNetName(), jj );
            }
        }

        NETINFO_ITEM* netinfo = board->FindNet( netName );
        if( !netinfo )
        {
            netinfo = new NETINFO_ITEM( board, netName );
            board->Add( netinfo, ADD_MODE::APPEND );
            changed = true;
        }
        netinfo->SetIsCurrent( true );

        if( pad->GetNetname() != netName )
        {
            if( !pad->GetNetname().IsEmpty() )
                oldToNewNets[pad->GetNetname()] = netName;

            pad->SetNet( netinfo );
            changed = true;
        }
    }

    fp->InvalidateGeometryCaches();
    return changed;
}

// Replace an existing footprint on the board in-place while preserving placement, orientation,
// side, lock state, UUIDs, and text visibility.
void exchangeFootprintInPlace( BOARD* board, FOOTPRINT* oldFp, FOOTPRINT* newFp )
{
    newFp->SetParent( board );
    newFp->FixUpPadsForBoard( board );
    newFp->ApplyDefaultSettings( *board, true, false, false, false, false );
    newFp->FixUuids();

    newFp->SetPosition( oldFp->GetPosition() );
    if( newFp->GetLayer() != oldFp->GetLayer() )
        newFp->Flip( newFp->GetPosition(), FLIP_DIRECTION::LEFT_RIGHT );
    if( newFp->GetOrientation() != oldFp->GetOrientation() )
        newFp->SetOrientation( oldFp->GetOrientation() );

    newFp->SetLocked( oldFp->IsLocked() );
    newFp->Reference().SetVisible( oldFp->Reference().IsVisible() );
    newFp->Value().SetVisible( oldFp->Value().IsVisible() );

    const_cast<KIID&>( newFp->m_Uuid ) = oldFp->m_Uuid;
    const_cast<KIID&>( newFp->Reference().m_Uuid ) = oldFp->Reference().m_Uuid;
    const_cast<KIID&>( newFp->Value().m_Uuid ) = oldFp->Value().m_Uuid;

    // Preserve existing pad UUIDs & existing net assignments (net sync updates nets right after).
    std::unordered_map<std::string, PAD*> oldPadByNum;
    for( PAD* op : oldFp->Pads() )
    {
        std::string num = op->GetNumber().ToStdString();
        if( !num.empty() && !oldPadByNum.count( num ) )
            oldPadByNum[num] = op;
    }

    for( PAD* np : newFp->Pads() )
    {
        auto it = oldPadByNum.find( np->GetNumber().ToStdString() );
        if( it != oldPadByNum.end() )
        {
            const_cast<KIID&>( np->m_Uuid ) = it->second->m_Uuid;
            np->SetLocalRatsnestVisible( it->second->GetLocalRatsnestVisible() );
            np->SetPinFunction( it->second->GetPinFunction() );
            np->SetPinType( it->second->GetPinType() );
            if( np->IsOnCopperLayer() )
                np->SetNetCode( it->second->GetNetCode() );
            else
                np->SetNetCode( NETINFO_LIST::UNCONNECTED );
        }
        else
        {
            np->SetNetCode( NETINFO_LIST::UNCONNECTED );
        }
    }

    // Preserve user fields from oldFp before component field sync runs.
    for( PCB_FIELD* oldField : oldFp->GetFields() )
    {
        if( !oldField || oldField->IsMandatory() )
            continue;
        if( !newFp->HasField( oldField->GetName() ) )
        {
            PCB_FIELD* copy = oldField->CloneField();
            copy->SetParent( newFp );
            newFp->Add( copy );
        }
    }

    board->Remove( oldFp );
    delete oldFp;
    board->Add( newFp, ADD_MODE::APPEND );
}

// Arrange newly added footprints into a deterministic, non-overlapping staging grid outside
// the board edge (or starting at the origin if the board has no Edge.Cuts outline yet).
void placeNewFootprintsInStagingGrid( BOARD* board,
                                      std::vector<FOOTPRINT*>& newFootprints,
                                      const std::unordered_set<FOOTPRINT*>& existingKept )
{
    if( newFootprints.empty() )
        return;

    std::sort( newFootprints.begin(), newFootprints.end(),
               []( const FOOTPRINT* a, const FOOTPRINT* b ) {
                   return a->GetReference() < b->GetReference();
               } );

    const int gap = nmFromMm( 2.0 );
    const int margin = nmFromMm( 10.0 );

    BOX2I edgeBbox = board->GetBoardEdgesBoundingBox();
    bool  hasOutline = ( edgeBbox.GetWidth() > 0 && edgeBbox.GetHeight() > 0 );

    int startX = 0;
    int startY = 0;
    int maxRowWidth = nmFromMm( 100.0 );

    if( hasOutline )
    {
        startX = edgeBbox.GetLeft();
        startY = edgeBbox.GetBottom() + margin;
        maxRowWidth = std::max<int>( static_cast<int>( edgeBbox.GetWidth() ), nmFromMm( 80.0 ) );

        // If any kept pre-existing footprint already extends below the board edge,
        // start below all of them to guarantee zero overlap.
        for( FOOTPRINT* fp : existingKept )
        {
            BOX2I fb = fp->GetBoundingBox( false );
            if( fb.GetBottom() + gap > startY )
                startY = fb.GetBottom() + gap;
        }
    }
    else if( !existingKept.empty() )
    {
        int minLeft = 0;
        int maxBottom = 0;
        bool first = true;
        for( FOOTPRINT* fp : existingKept )
        {
            BOX2I fb = fp->GetBoundingBox( false );
            if( first )
            {
                minLeft = fb.GetLeft();
                maxBottom = fb.GetBottom();
                first = false;
            }
            else
            {
                minLeft = std::min( minLeft, fb.GetLeft() );
                maxBottom = std::max( maxBottom, fb.GetBottom() );
            }
        }
        startX = minLeft;
        startY = maxBottom + margin;
    }

    int curX = startX;
    int curY = startY;
    int rowHeight = 0;

    for( FOOTPRINT* fp : newFootprints )
    {
        fp->InvalidateGeometryCaches();
        BOX2I fb = fp->GetBoundingBox( false );
        if( fb.GetWidth() <= 0 && fb.GetHeight() <= 0 )
            fb = fp->GetBoundingBox( true );

        int w = std::max<int>( static_cast<int>( fb.GetWidth() ), nmFromMm( 2.0 ) );
        int h = std::max<int>( static_cast<int>( fb.GetHeight() ), nmFromMm( 2.0 ) );

        if( curX > startX && ( curX - startX + w ) > maxRowWidth )
        {
            curX = startX;
            curY += rowHeight + gap;
            rowHeight = 0;
        }

        VECTOR2I delta( curX - fb.GetLeft(), curY - fb.GetTop() );
        fp->SetPosition( fp->GetPosition() + delta );
        fp->InvalidateGeometryCaches();

        curX += w + gap;
        rowHeight = std::max( rowHeight, h );
    }
}

} // namespace

// ---------------------------------------------------------------------------
// Command: place_footprints
// ---------------------------------------------------------------------------

json PnsSession::cmdPlaceFootprints( const json& req )
{
    ensureLoaded();

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();
    m_interactiveRouting = false;

    // 1. Validate entire request before mutating the board (atomic validation).
    std::vector<PlacementSpec> specs;

    if( req.contains( "placements" ) && !req["placements"].is_null() )
    {
        if( !req["placements"].is_array() )
            throw std::runtime_error( "'place_footprints' field 'placements' must be an array" );

        specs.reserve( req["placements"].size() );
        for( const json& entry : req["placements"] )
        {
            if( !entry.is_object() || !entry.contains( "ref" ) || !entry["ref"].is_string()
                || entry["ref"].get<std::string>().empty() )
            {
                throw std::runtime_error( "Each entry in 'placements' must be an object with non-empty string 'ref'" );
            }

            PlacementSpec ps;
            ps.ref = entry["ref"].get<std::string>();

            bool hasX = entry.contains( "x_mm" ) && !entry["x_mm"].is_null();
            bool hasY = entry.contains( "y_mm" ) && !entry["y_mm"].is_null();
            if( hasX != hasY )
                throw std::runtime_error( "Placement for '" + ps.ref + "' must specify both 'x_mm' and 'y_mm'" );
            if( hasX )
            {
                if( !entry["x_mm"].is_number() || !entry["y_mm"].is_number() )
                    throw std::runtime_error( "Placement 'x_mm' and 'y_mm' for '" + ps.ref + "' must be numbers" );
                ps.xMm = entry["x_mm"].get<double>();
                ps.yMm = entry["y_mm"].get<double>();
            }

            if( entry.contains( "rotation_deg" ) && !entry["rotation_deg"].is_null() )
            {
                if( !entry["rotation_deg"].is_number() )
                    throw std::runtime_error( "Placement 'rotation_deg' for '" + ps.ref + "' must be a number" );
                ps.rotationDeg = entry["rotation_deg"].get<double>();
            }

            if( entry.contains( "side" ) && !entry["side"].is_null() )
            {
                if( !entry["side"].is_string() )
                    throw std::runtime_error( "Placement 'side' for '" + ps.ref + "' must be a string" );
                ps.wantBottom = parseSideToBottom( entry["side"].get<std::string>() );
            }

            if( entry.contains( "ref_visible" ) && !entry["ref_visible"].is_null() )
            {
                if( !entry["ref_visible"].is_boolean() )
                    throw std::runtime_error( "Placement 'ref_visible' for '" + ps.ref + "' must be a boolean" );
                ps.refVisible = entry["ref_visible"].get<bool>();
            }

            if( entry.contains( "value_visible" ) && !entry["value_visible"].is_null() )
            {
                if( !entry["value_visible"].is_boolean() )
                    throw std::runtime_error( "Placement 'value_visible' for '" + ps.ref + "' must be a boolean" );
                ps.valueVisible = entry["value_visible"].get<bool>();
            }

            if( entry.contains( "ref_offset_mm" ) && !entry["ref_offset_mm"].is_null() )
            {
                const json& off = entry["ref_offset_mm"];
                if( !off.is_array() || off.size() != 2 || !off[0].is_number() || !off[1].is_number() )
                    throw std::runtime_error( "Placement 'ref_offset_mm' for '" + ps.ref + "' must be [dx_mm, dy_mm]" );
                ps.refOffsetNm = VECTOR2I( nmFromMm( off[0].get<double>() ),
                                           nmFromMm( off[1].get<double>() ) );
            }

            specs.push_back( std::move( ps ) );
        }
    }

    OutlineSpec outlineSpec;
    if( req.contains( "board_outline" ) && !req["board_outline"].is_null() )
        outlineSpec = parseOutlineSpec( req["board_outline"] );

    bool rebuildConnectivity = req.value( "rebuild_connectivity", true );

    // 2. Apply placements atomically in deterministic order: Move -> Flip -> Rotate -> Text tweaks.
    json moved = json::array();
    json missingRefs = json::array();

    for( const PlacementSpec& ps : specs )
    {
        FOOTPRINT* fp = m_board->FindFootprintByReference( wxString::FromUTF8( ps.ref ) );
        if( !fp )
        {
            missingRefs.push_back( ps.ref );
            continue;
        }

        if( ps.xMm.has_value() && ps.yMm.has_value() )
        {
            fp->SetPosition( VECTOR2I( nmFromMm( *ps.xMm ), nmFromMm( *ps.yMm ) ) );
        }

        if( ps.wantBottom.has_value() && ( *ps.wantBottom != fp->IsFlipped() ) )
        {
            fp->Flip( fp->GetPosition(), FLIP_DIRECTION::LEFT_RIGHT );
        }

        if( ps.rotationDeg.has_value() )
        {
            fp->SetOrientationDegrees( *ps.rotationDeg );
        }

        if( ps.refVisible.has_value() )
            fp->Reference().SetVisible( *ps.refVisible );

        if( ps.valueVisible.has_value() )
            fp->Value().SetVisible( *ps.valueVisible );

        if( ps.refOffsetNm.has_value() )
            fp->Reference().SetPosition( fp->GetPosition() + *ps.refOffsetNm );

        fp->InvalidateGeometryCaches();
        moved.push_back( ps.ref );
    }

    // 3. Optionally replace Edge.Cuts board outline.
    bool outlineUpdated = false;
    if( outlineSpec.present )
    {
        replaceBoardOutline( m_board.get(), outlineSpec );
        outlineUpdated = true;
    }

    // 4. Refresh connectivity, router world, and handles.
    if( !moved.empty() || outlineUpdated )
        m_zonesStale = true;

    if( rebuildConnectivity && ( !moved.empty() || outlineUpdated ) )
    {
        m_board->SynchronizeNetsAndNetClasses( false );
        m_board->BuildConnectivity();
        resyncWorld();
        m_handles.syncTracksAndVias( *m_board );
        m_handles.refreshOpens( *m_board );
    }

    BOX2I bbox = m_board->GetBoardEdgesBoundingBox();
    if( bbox.GetWidth() == 0 && bbox.GetHeight() == 0 )
        bbox = m_board->GetBoundingBox();

    return json{
        { "ok", true },
        { "moved", moved },
        { "missing_refs", missingRefs },
        { "outline_updated", outlineUpdated },
        { "footprint_count", static_cast<int>( m_board->Footprints().size() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) },
        { "board_bbox_mm", {
            { "min_x", mmFromNm( bbox.GetLeft() ) },
            { "min_y", mmFromNm( bbox.GetTop() ) },
            { "max_x", mmFromNm( bbox.GetRight() ) },
            { "max_y", mmFromNm( bbox.GetBottom() ) }
        } }
    };
}

// ---------------------------------------------------------------------------
// Command: sync_netlist (headless "Update PCB from Schematic")
// ---------------------------------------------------------------------------

json PnsSession::cmdSyncNetlist( const json& req )
{
    ensureLoaded();

    if( !req.contains( "netlist_path" ) || !req["netlist_path"].is_string()
        || req["netlist_path"].get<std::string>().empty() )
    {
        throw std::runtime_error( "'sync_netlist' requires non-empty string field 'netlist_path'" );
    }

    const std::string netlistPath = req["netlist_path"].get<std::string>();
    wxFileName netFn( wxString::FromUTF8( netlistPath ) );
    if( !netFn.FileExists() )
        throw std::runtime_error( "Netlist file does not exist: " + netlistPath );

    if( m_router->RoutingInProgress() )
        m_router->StopRouting();
    m_interactiveRouting = false;

    // Parse options
    const bool deleteExtraFootprints = req.value( "delete_extra_footprints", true );
    const bool updateFootprints = req.value( "update_footprints", true );
    const bool relinkByRef = req.value( "relink_by_ref", false );
    const bool updateFields = req.value( "update_fields", true );
    const bool removeExtraFields = req.value( "remove_extra_fields", false );
    const bool overrideLocks = req.value( "override_locks", false );

    std::string projectDir = req.value( "project_dir", std::string() );
    if( projectDir.empty() && !m_boardPath.empty() )
        projectDir = fs::path( m_boardPath ).parent_path().string();

    std::vector<std::string> fpLibTablePaths;
    if( req.contains( "fp_lib_table_path" ) && !req["fp_lib_table_path"].is_null() )
    {
        if( req["fp_lib_table_path"].is_string() )
        {
            std::string p = req["fp_lib_table_path"].get<std::string>();
            if( !p.empty() )
                fpLibTablePaths.push_back( p );
        }
        else if( req["fp_lib_table_path"].is_array() )
        {
            for( const json& item : req["fp_lib_table_path"] )
            {
                if( item.is_string() && !item.get<std::string>().empty() )
                    fpLibTablePaths.push_back( item.get<std::string>() );
            }
        }
        else
        {
            throw std::runtime_error( "'fp_lib_table_path' must be a string or array of strings" );
        }
    }

    std::vector<std::string> librarySearchDirs;
    if( req.contains( "library_search_dirs" ) && !req["library_search_dirs"].is_null() )
    {
        if( !req["library_search_dirs"].is_array() )
            throw std::runtime_error( "'library_search_dirs' must be an array of directory strings" );
        for( const json& item : req["library_search_dirs"] )
        {
            if( item.is_string() && !item.get<std::string>().empty() )
                librarySearchDirs.push_back( item.get<std::string>() );
        }
    }

    // 1. Parse KiCad S-expression netlist via KiCad's native NETLIST_READER / KICAD_NETLIST_READER.
    NETLIST netlist;
    std::unique_ptr<NETLIST_READER> reader(
            NETLIST_READER::GetNetlistReader( &netlist, netFn.GetFullPath() ) );
    if( !reader )
        throw std::runtime_error( "Unrecognized or invalid netlist format: " + netlistPath );

    reader->LoadNetlist();

    // 2. Initialize footprint resolver (fp-lib-table + KICAD10_FOOTPRINT_DIR + search dirs).
    FootprintResolver resolver( projectDir, fpLibTablePaths, librarySearchDirs );
    std::vector<std::string> warnings = resolver.warnings();

    // 3. Prepare board net & component-class state.
    for( const auto& [code, net] : m_board->GetNetInfo().NetsByNetcode() )
    {
        if( net )
            net->SetIsCurrent( code == 0 );
    }

    m_board->GetComponentClassManager().InitNetlistUpdate();

    std::set<wxString> schematicNetNames;
    for( unsigned ii = 0; ii < netlist.GetCount(); ++ii )
    {
        COMPONENT* comp = netlist.GetComponent( ii );
        for( unsigned jj = 0; jj < comp->GetNetCount(); ++jj )
            schematicNetNames.insert( comp->GetNet( jj ).GetNetName() );
    }

    std::vector<FOOTPRINT*> preexistingFootprints;
    preexistingFootprints.reserve( m_board->Footprints().size() );
    for( FOOTPRINT* fp : m_board->Footprints() )
        preexistingFootprints.push_back( fp );

    std::unordered_set<FOOTPRINT*> usedFootprints;
    std::unordered_set<FOOTPRINT*> keptPreexisting;
    std::vector<FOOTPRINT*>        newlyAddedFootprints;
    std::unordered_set<wxString>   sheetPaths;
    std::map<wxString, wxString>   oldToNewNets;

    json addedRefs = json::array();
    json updatedRefs = json::array();
    json removedRefs = json::array();
    json missingFootprints = json::array();

    // 4. Reconcile each schematic component against existing board footprints.
    for( unsigned i = 0; i < netlist.GetCount(); ++i )
    {
        COMPONENT* comp = netlist.GetComponent( i );
        if( !comp )
            continue;

        if( comp->GetProperties().count( wxT( "exclude_from_board" ) ) > 0 )
            continue;

        const std::string refStr = comp->GetReference().ToStdString();
        const LIB_ID&     fpid = comp->GetFPID();
        const std::string fpidStr = std::string( fpid.Format() );

        if( !fpid.empty() && fpid.IsLegacy() )
        {
            warnings.push_back( "Component " + refStr + " footprint '" + fpidStr
                                + "' is missing a library nickname (expected Library:Footprint)" );
        }

        // Find matching pre-existing footprint.
        FOOTPRINT* matchedFp = nullptr;

        if( relinkByRef )
        {
            for( FOOTPRINT* fp : preexistingFootprints )
            {
                if( usedFootprints.count( fp ) )
                    continue;
                if( fp->GetReference().CmpNoCase( comp->GetReference() ) == 0 )
                {
                    matchedFp = fp;
                    break;
                }
            }
        }
        else
        {
            // Match by schematic KIID path first.
            for( FOOTPRINT* fp : preexistingFootprints )
            {
                if( usedFootprints.count( fp ) )
                    continue;
                if( footprintMatchesComponentPath( fp, comp ) )
                {
                    matchedFp = fp;
                    break;
                }
            }
            // Fallback for unlinked footprints (empty path) with matching reference designator.
            if( !matchedFp )
            {
                for( FOOTPRINT* fp : preexistingFootprints )
                {
                    if( usedFootprints.count( fp ) )
                        continue;
                    if( fp->GetPath().empty()
                        && fp->GetReference().CmpNoCase( comp->GetReference() ) == 0 )
                    {
                        matchedFp = fp;
                        break;
                    }
                }
            }
        }

        if( matchedFp )
        {
            bool fpChanged = false;
            FOOTPRINT* activeFp = matchedFp;

            // Replace footprint in-place if FPID changed and updateFootprints is enabled.
            if( updateFootprints && !fpid.empty() && !fpidMatches( activeFp->GetFPID(), fpid ) )
            {
                if( activeFp->IsLocked() && !overrideLocks )
                {
                    warnings.push_back( "Could not replace locked footprint " + refStr + " from '"
                                        + activeFp->GetFPIDAsString().ToStdString() + "' to '" + fpidStr + "'" );
                }
                else
                {
                    std::string loadErr;
                    FOOTPRINT* replacement = resolver.loadFootprint( fpid, loadErr );
                    if( !replacement )
                    {
                        missingFootprints.push_back( {
                            { "ref", refStr },
                            { "footprint", fpidStr },
                            { "reason", loadErr }
                        } );
                        warnings.push_back( "Cannot replace footprint for " + refStr + " ('" + fpidStr + "'): " + loadErr );
                    }
                    else
                    {
                        replacement->SetFPID( fpid );
                        usedFootprints.insert( activeFp ); // mark old pointer consumed before delete
                        exchangeFootprintInPlace( m_board.get(), activeFp, replacement );
                        activeFp = replacement;
                        fpChanged = true;
                    }
                }
            }

            usedFootprints.insert( activeFp );
            keptPreexisting.insert( activeFp );

            if( syncFootprintFromComponent( m_board.get(), activeFp, comp, updateFields,
                                            removeExtraFields, schematicNetNames, oldToNewNets, warnings ) )
            {
                fpChanged = true;
            }

            sheetPaths.insert( activeFp->GetSheetname() );

            if( fpChanged )
                updatedRefs.push_back( refStr );
        }
        else
        {
            // New component: load from library and stage in non-overlapping grid.
            if( fpid.empty() )
            {
                missingFootprints.push_back( {
                    { "ref", refStr },
                    { "footprint", "" },
                    { "reason", "No footprint assigned in schematic" }
                } );
                warnings.push_back( "Cannot add " + refStr + " (no footprint assigned)" );
                continue;
            }

            std::string loadErr;
            FOOTPRINT* newFp = resolver.loadFootprint( fpid, loadErr );
            if( !newFp )
            {
                missingFootprints.push_back( {
                    { "ref", refStr },
                    { "footprint", fpidStr },
                    { "reason", loadErr }
                } );
                warnings.push_back( "Cannot add " + refStr + " ('" + fpidStr + "'): " + loadErr );
                continue;
            }

            newFp->SetParent( m_board.get() );
            newFp->SetFPID( fpid );
            newFp->FixUpPadsForBoard( m_board.get() );
            newFp->ApplyDefaultSettings( *m_board, true, false, false, false, false );
            newFp->FixUuids();
            for( PAD* pad : newFp->Pads() )
                pad->SetNetCode( NETINFO_LIST::UNCONNECTED );

            syncFootprintFromComponent( m_board.get(), newFp, comp, true, false,
                                        schematicNetNames, oldToNewNets, warnings );

            m_board->Add( newFp, ADD_MODE::APPEND );
            usedFootprints.insert( newFp );
            newlyAddedFootprints.push_back( newFp );
            sheetPaths.insert( newFp->GetSheetname() );
            addedRefs.push_back( refStr );
        }
    }

    // 5. Handle pre-existing footprints not present in the schematic netlist.
    for( FOOTPRINT* fp : preexistingFootprints )
    {
        if( usedFootprints.count( fp ) )
            continue;

        bool isBoardOnly = ( fp->GetAttributes() & FP_BOARD_ONLY ) != 0;
        bool doDelete = deleteExtraFootprints && !isBoardOnly;

        if( doDelete && fp->IsLocked() && !overrideLocks )
        {
            warnings.push_back( "Could not remove unused locked footprint " + fp->GetReference().ToStdString() );
            doDelete = false;
        }

        if( doDelete )
        {
            removedRefs.push_back( fp->GetReference().ToStdString() );
            m_board->Remove( fp );
            delete fp;
        }
        else
        {
            if( !isBoardOnly )
                fp->SetPath( KIID_PATH() );
            keptPreexisting.insert( fp );
            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetNet() )
                    pad->GetNet()->SetIsCurrent( true );
            }
        }
    }

    // 6. Place newly added footprints cleanly in a non-overlapping staging grid outside the board edge.
    placeNewFootprintsInStagingGrid( m_board.get(), newlyAddedFootprints, keptPreexisting );

    // 7. Preserve existing copper / locked track & via nets and update renamed copper zone nets.
    for( PCB_TRACK* item : m_board->Tracks() )
    {
        if( item && item->GetNet() && item->GetNetCode() > 0 )
            item->GetNet()->SetIsCurrent( true );
    }

    for( ZONE* zone : m_board->Zones() )
    {
        if( !zone || zone->GetIsRuleArea() )
            continue;

        if( zone->GetNetCode() > 0 && zone->GetNet() )
        {
            if( !zone->GetNet()->IsCurrent() )
            {
                auto it = oldToNewNets.find( zone->GetNetname() );
                if( it != oldToNewNets.end() )
                {
                    NETINFO_ITEM* renamed = m_board->FindNet( it->second );
                    if( renamed )
                    {
                        zone->SetNet( renamed );
                        renamed->SetIsCurrent( true );
                        continue;
                    }
                }
            }
            zone->GetNet()->SetIsCurrent( true );
        }
    }

    // 8. Finalize component classes, remove truly unused nets safely, and rebuild connectivity.
    m_board->GetComponentClassManager().FinishNetlistUpdate();
    if( m_board->GetProject() )
        m_board->SynchronizeComponentClasses( sheetPaths );

    std::vector<NETINFO_ITEM*> staleNets;
    for( const auto& [code, net] : m_board->GetNetInfo().NetsByNetcode() )
    {
        if( code > 0 && net && !net->IsCurrent() )
            staleNets.push_back( net );
    }
    for( NETINFO_ITEM* net : staleNets )
    {
        m_board->Remove( net );
        delete net;
    }

    m_board->SetAreasNetCodesFromNetNames();
    m_board->SynchronizeNetsAndNetClasses( false );
    m_board->BuildConnectivity();
    m_board->GetConnectivity()->RefreshNetcodeMap( m_board.get() );
    m_zonesStale = true;
    resyncWorld();
    m_handles.syncTracksAndVias( *m_board );
    m_handles.refreshOpens( *m_board );

    return json{
        { "ok", true },
        { "added", addedRefs },
        { "updated", updatedRefs },
        { "removed", removedRefs },
        { "missing_footprints", missingFootprints },
        { "warnings", warnings },
        { "footprint_count", static_cast<int>( m_board->Footprints().size() ) },
        { "net_count", static_cast<int>( m_board->GetNetCount() ) },
        { "unrouted_count", static_cast<int>( m_board->GetConnectivity()->GetUnconnectedCount( false ) ) }
    };
}
