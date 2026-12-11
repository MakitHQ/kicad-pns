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
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

class BOARD_ITEM;
class BOARD_CONNECTED_ITEM;

class PNS_HEADLESS_IFACE : public PNS_KICAD_IFACE_BASE
{
public:
    PNS_HEADLESS_IFACE();
    ~PNS_HEADLESS_IFACE() override;

    void                SyncWorld( PNS::NODE* aWorld ) override;
    PNS::RULE_RESOLVER* GetRuleResolver() override;
    bool                ImportSizes( PNS::SIZES_SETTINGS& aSizes, PNS::ITEM* aStartItem,
                                     PNS::NET_HANDLE aNet, VECTOR2D aStartPosition ) override;

    int      GetNetCode( PNS::NET_HANDLE aNet ) const override;
    wxString GetNetName( PNS::NET_HANDLE aNet ) const override;

    void AddItem( PNS::ITEM* aItem ) override;
    void UpdateItem( PNS::ITEM* aItem ) override;
    void RemoveItem( PNS::ITEM* aItem ) override;
    void Commit() override;

    void ClearLastCommitIds();
    const std::vector<KIID>& LastAddedIds() const { return m_lastAddedIds; }
    const std::vector<KIID>& LastRemovedIds() const { return m_lastRemovedIds; }

    // Runtime dynamic differential-pair registrations (board/session level + per-command override).
    void SetExplicitDiffPairs( std::vector<std::pair<std::string, std::string>> aPairs );
    void ClearExplicitDiffPairs();
    const std::vector<std::pair<std::string, std::string>>& ExplicitDiffPairs() const
    {
        return m_explicitDiffPairs;
    }

    void SetTempDiffPair( const std::string& aPNet, const std::string& aNNet );
    void ClearTempDiffPair();

    bool ResolveExplicitDiffPair( const std::string& aNetName, std::string& aOutPNet,
                                  std::string& aOutNNet, int& aOutPolarity ) const;

private:
    class RuleResolverProxy;

    BOARD_CONNECTED_ITEM* createBoardItem( PNS::ITEM* aItem );
    void                  modifyBoardItem( PNS::ITEM* aItem );

    std::unique_ptr<PNS::RULE_RESOLVER> m_wrappedRuleResolver;

    std::vector<std::pair<std::string, std::string>>          m_explicitDiffPairs;
    std::unordered_map<std::string, std::pair<std::string, int>> m_explicitDiffLookup;
    std::optional<std::pair<std::string, std::string>>        m_tempDiffPair;

    std::vector<BOARD_ITEM*>           m_pendingRemove;
    std::vector<BOARD_CONNECTED_ITEM*> m_pendingAdd;
    std::vector<KIID>                  m_lastAddedIds;
    std::vector<KIID>                  m_lastRemovedIds;
};
