/*
 * Minimal stubs for KiCad global symbols not used in headless PNS routing.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include <3d_canvas/board_adapter.h>
#include <kiface_base.h>
#include <kiway.h>
#include <project.h>

KIGFX::COLOR4D BOARD_ADAPTER::g_DefaultBackgroundTop;
KIGFX::COLOR4D BOARD_ADAPTER::g_DefaultBackgroundBot;
KIGFX::COLOR4D BOARD_ADAPTER::g_DefaultSilkscreen;
KIGFX::COLOR4D BOARD_ADAPTER::g_DefaultSolderMask;
KIGFX::COLOR4D BOARD_ADAPTER::g_DefaultSolderPaste;
KIGFX::COLOR4D BOARD_ADAPTER::g_DefaultSurfaceFinish;
KIGFX::COLOR4D BOARD_ADAPTER::g_DefaultBoardBody;
KIGFX::COLOR4D BOARD_ADAPTER::g_DefaultComments;
KIGFX::COLOR4D BOARD_ADAPTER::g_DefaultECOs;

class HEADLESS_KIFACE : public KIFACE_BASE
{
public:
    HEADLESS_KIFACE() : KIFACE_BASE( "kicad-pns", KIWAY::KIWAY_FACE_COUNT ) {}

    bool OnKifaceStart( PGM_BASE*, int, KIWAY* ) override { return true; }
    void OnKifaceEnd() override {}
    wxWindow* CreateKiWindow( wxWindow*, int, KIWAY*, int ) override { return nullptr; }
    void* IfaceOrAddress( int ) override { return nullptr; }
};

static HEADLESS_KIFACE s_kiface;

KIFACE_BASE& Kiface()
{
    return s_kiface;
}

KIWAY Kiway( KFCTL_CPP_PROJECT_SUITE | KFCTL_CLI );

PROJECT& Prj()
{
    return Kiway.Prj();
}
