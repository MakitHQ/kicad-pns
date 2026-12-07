/*
 * Headless PNS router interface for standalone kicad-pns.
 *
 * Subclasses KiCad's PNS_KICAD_IFACE_BASE and applies AddItem / UpdateItem /
 * RemoveItem directly to the BOARD on Commit() without requiring a GUI tool,
 * KIGFX::VIEW, or BOARD_COMMIT undo stack.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#pragma once

#include <board_connected_item.h>
#include <eda_units.h>
#include <pns_kicad_iface.h>

#include <kiid.h>
#include <vector>

class BOARD_ITEM;
class BOARD_CONNECTED_ITEM;

class PNS_HEADLESS_IFACE : public PNS_KICAD_IFACE_BASE
{
public:
    PNS_HEADLESS_IFACE() = default;
    ~PNS_HEADLESS_IFACE() override = default;

    int      GetNetCode( PNS::NET_HANDLE aNet ) const override;
    wxString GetNetName( PNS::NET_HANDLE aNet ) const override;

    void AddItem( PNS::ITEM* aItem ) override;
    void UpdateItem( PNS::ITEM* aItem ) override;
    void RemoveItem( PNS::ITEM* aItem ) override;
    void Commit() override;

    void ClearLastCommitIds();
    const std::vector<KIID>& LastAddedIds() const { return m_lastAddedIds; }
    const std::vector<KIID>& LastRemovedIds() const { return m_lastRemovedIds; }

private:
    BOARD_CONNECTED_ITEM* createBoardItem( PNS::ITEM* aItem );
    void                  modifyBoardItem( PNS::ITEM* aItem );

    std::vector<BOARD_ITEM*>           m_pendingRemove;
    std::vector<BOARD_CONNECTED_ITEM*> m_pendingAdd;
    std::vector<KIID>                  m_lastAddedIds;
    std::vector<KIID>                  m_lastRemovedIds;
};
