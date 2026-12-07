/*
 * Minimal stubs for KiCad global symbols not used in headless PNS routing.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include <3d_canvas/board_adapter.h>
#include <generators_mgr.h>
#include <kiface_base.h>
#include <kiway.h>
#include <pcb_generator.h>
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

// Headless passthrough for KiCad 10 "(generated (type tuning_pattern) ...)" board objects
// so boards with saved interactive tuning patterns load and round-trip without pulling in GUI dialogs.
class HEADLESS_TUNING_PATTERN : public PCB_GENERATOR
{
public:
    static inline const wxString GENERATOR_TYPE = wxT( "tuning_pattern" );
    static inline const wxString DISPLAY_NAME = wxT( "Tuning Pattern" );

    HEADLESS_TUNING_PATTERN( BOARD_ITEM* aParent = nullptr, PCB_LAYER_ID aLayer = F_Cu )
        : PCB_GENERATOR( aParent, aLayer )
    {
        m_generatorType = GENERATOR_TYPE;
    }

    EDA_ITEM* Clone() const override { return new HEADLESS_TUNING_PATTERN( *this ); }

    void EditStart( GENERATOR_TOOL*, BOARD*, BOARD_COMMIT* ) override {}
    bool Update( GENERATOR_TOOL*, BOARD*, BOARD_COMMIT* ) override { return true; }
    void EditFinish( GENERATOR_TOOL*, BOARD*, BOARD_COMMIT* ) override {}
    void EditCancel( GENERATOR_TOOL*, BOARD*, BOARD_COMMIT* ) override {}
    void Remove( GENERATOR_TOOL*, BOARD*, BOARD_COMMIT* ) override {}

    const STRING_ANY_MAP GetProperties() const override { return m_props; }
    void                 SetProperties( const STRING_ANY_MAP& aProps ) override { m_props = aProps; }

    wxString GetPluralName() const override { return wxT( "Tuning Patterns" ); }
    wxString GetCommitMessage() const override { return wxT( "Modify Tuning Pattern" ); }

private:
    STRING_ANY_MAP m_props;
};

static GENERATORS_MGR::REGISTER<HEADLESS_TUNING_PATTERN> s_registerTuningPattern;
