/*
 * Standalone headless KiCad PNS router CLI & JSON-lines daemon.
 *
 * Usage:
 *   kicad-pns serve               Read JSON-line commands from stdin, write responses to stdout
 *   kicad-pns run <file.jsonl>    Execute JSON-line commands from file
 *   kicad-pns --version           Print version info
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include "pns_session.h"

#include <build_version.h>
#include <kiplatform/app.h>
#include <kiplatform/environment.h>
#include <kiway.h>
#include <pgm_base.h>
#include <settings/settings_manager.h>
#include <thread_pool.h>

#include <nlohmann/json.hpp>

#include <wx/app.h>
#include <wx/log.h>

#include <fstream>
#include <iostream>
#include <string>

using json = nlohmann::json;

extern KIWAY Kiway;

namespace
{

class PGM_PNS : public PGM_BASE
{
public:
    bool OnPgmInit()
    {
        PGM_BASE::BuildArgvUtf8();
        App().SetAppDisplayName( wxT( "kicad-pns" ) );

        if( !InitPgm( true, true ) )
            return false;

        GetSettingsManager().SetKiway( &Kiway );
        return true;
    }

    void OnPgmExit()
    {
        GetKiCadThreadPool().purge();
        GetKiCadThreadPool().wait();
        Destroy();
    }

    void MacOpenFile( const wxString& ) override {}
};

static PGM_PNS s_program;

int runStream( std::istream& in )
{
    PnsSession  session;
    std::string line;

    while( std::getline( in, line ) )
    {
        // Trim leading whitespace to skip blank lines and '#' comments
        size_t first = line.find_first_not_of( " \t\r\n" );
        if( first == std::string::npos || line[first] == '#' )
            continue;

        json resp;
        try
        {
            json req = json::parse( line );
            if( req.is_object() && req.value( "cmd", "" ) == "quit" )
            {
                resp = json{ { "ok", true }, { "bye", true } };
                if( req.contains( "id" ) )
                    resp["id"] = req["id"];
                std::cout << resp.dump() << "\n" << std::flush;
                break;
            }
            resp = session.handleCommand( req );
        }
        catch( const json::parse_error& e )
        {
            resp = json{ { "ok", false }, { "error", std::string( "JSON parse error: " ) + e.what() } };
        }

        std::cout << resp.dump() << "\n" << std::flush;
    }

    return 0;
}

void printUsage()
{
    std::cerr << "kicad-pns - standalone headless KiCad Push-and-Shove router\n\n"
              << "Usage:\n"
              << "  kicad-pns serve               JSON-lines protocol over stdin/stdout\n"
              << "  kicad-pns run <file.jsonl>    Execute JSON-line commands from file\n"
              << "  kicad-pns --version           Show version\n";
}

class APP_KICAD_PNS : public wxAppConsole
{
public:
    APP_KICAD_PNS() : wxAppConsole()
    {
        SetPgm( &s_program );
        KIPLATFORM::ENV::Init();
    }

    bool OnInit() override
    {
        // Keep stdout clean for JSON-lines output; route wxLog to stderr and mute debug asserts.
        wxDisableAsserts();
        wxLog::SetActiveTarget( new wxLogStderr( stderr ) );
        wxLog::SetLogLevel( wxLOG_Error );

        if( !KIPLATFORM::APP::Init() )
            return false;

        if( !s_program.OnPgmInit() )
        {
            s_program.OnPgmExit();
            return false;
        }

        return true;
    }

    int OnRun() override
    {
        if( argc <= 1 )
        {
            printUsage();
            return 1;
        }

        std::string arg1 = wxString( argv[1] ).ToStdString();

        if( arg1 == "--version" || arg1 == "-v" )
        {
            std::cout << "kicad-pns 0.1.0 (KiCad " << GetSemanticVersion().ToStdString() << ")\n";
            return 0;
        }

        if( arg1 == "--help" || arg1 == "-h" )
        {
            printUsage();
            return 0;
        }

        if( arg1 == "serve" )
            return runStream( std::cin );

        if( arg1 == "run" )
        {
            if( argc < 3 )
            {
                std::cerr << "Error: 'run' requires a .jsonl file path\n";
                return 1;
            }

            std::string   path = wxString( argv[2] ).ToStdString();
            std::ifstream f( path );

            if( !f.is_open() )
            {
                std::cerr << "Error: cannot open file: " << path << "\n";
                return 1;
            }

            return runStream( f );
        }

        std::cerr << "Unknown subcommand: " << arg1 << "\n";
        printUsage();
        return 1;
    }

    int OnExit() override
    {
        int ret = wxAppConsole::OnExit();
        s_program.OnPgmExit();
        return ret;
    }
};

} // namespace

IMPLEMENT_APP_CONSOLE( APP_KICAD_PNS )
