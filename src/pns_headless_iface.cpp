/*
 * Headless PNS router interface implementation (KiCad 10.0.4).
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include "pns_headless_iface.h"

#include <pns_arc.h>
#include <pns_item.h>
#include <pns_node.h>
#include <pns_segment.h>
#include <pns_sizes_settings.h>
#include <pns_solid.h>
#include <pns_via.h>

#include <board.h>
#include <board_connected_item.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_data.h>
#include <geometry/shape_arc.h>
#include <netinfo.h>
#include <padstack.h>
#include <pcb_track.h>
#include <project/net_settings.h>

class PNS_HEADLESS_IFACE::RuleResolverProxy : public PNS::RULE_RESOLVER
{
public:
    RuleResolverProxy( PNS::RULE_RESOLVER* aBase, PNS_HEADLESS_IFACE* aIface ) :
            m_base( aBase ),
            m_iface( aIface )
    {
    }

    int Clearance( const PNS::ITEM* aA, const PNS::ITEM* aB,
                   bool aUseClearanceEpsilon = true ) override
    {
        return m_base->Clearance( aA, aB, aUseClearanceEpsilon );
    }

    bool HasUserDefinedPhysicalConstraint() override
    {
        return m_base->HasUserDefinedPhysicalConstraint();
    }

    PNS::NET_HANDLE DpCoupledNet( PNS::NET_HANDLE aNet ) override
    {
        if( aNet && m_iface && m_iface->GetBoard() )
        {
            std::string netName = m_iface->GetNetName( aNet ).ToStdString();
            std::string pNet, nNet;
            int         pol = 0;
            if( m_iface->ResolveExplicitDiffPair( netName, pNet, nNet, pol ) )
            {
                const std::string& partner = ( pol > 0 ) ? nNet : pNet;
                return m_iface->GetBoard()->FindNet( wxString::FromUTF8( partner ) );
            }
        }
        return m_base->DpCoupledNet( aNet );
    }

    int DpNetPolarity( PNS::NET_HANDLE aNet ) override
    {
        if( aNet && m_iface )
        {
            std::string netName = m_iface->GetNetName( aNet ).ToStdString();
            std::string pNet, nNet;
            int         pol = 0;
            if( m_iface->ResolveExplicitDiffPair( netName, pNet, nNet, pol ) )
                return pol;
        }
        return m_base->DpNetPolarity( aNet );
    }

    bool DpNetPair( const PNS::ITEM* aItem, PNS::NET_HANDLE& aNetP,
                    PNS::NET_HANDLE& aNetN ) override
    {
        if( aItem && aItem->Net() && m_iface && m_iface->GetBoard() )
        {
            std::string netName = m_iface->GetNetName( aItem->Net() ).ToStdString();
            std::string pNet, nNet;
            int         pol = 0;
            if( m_iface->ResolveExplicitDiffPair( netName, pNet, nNet, pol ) )
            {
                PNS::NET_HANDLE np = m_iface->GetBoard()->FindNet( wxString::FromUTF8( pNet ) );
                PNS::NET_HANDLE nn = m_iface->GetBoard()->FindNet( wxString::FromUTF8( nNet ) );
                if( np && nn )
                {
                    aNetP = np;
                    aNetN = nn;
                    return true;
                }
            }
        }
        return m_base->DpNetPair( aItem, aNetP, aNetN );
    }

    int NetCode( PNS::NET_HANDLE aNet ) override
    {
        return m_base->NetCode( aNet );
    }

    wxString NetName( PNS::NET_HANDLE aNet ) override
    {
        return m_base->NetName( aNet );
    }

    bool IsInNetTie( const PNS::ITEM* aA ) override
    {
        return m_base->IsInNetTie( aA );
    }

    bool IsNetTieExclusion( const PNS::ITEM* aItem, const VECTOR2I& aCollisionPos,
                            const PNS::ITEM* aCollidingItem ) override
    {
        return m_base->IsNetTieExclusion( aItem, aCollisionPos, aCollidingItem );
    }

    bool IsDrilledHole( const PNS::ITEM* aItem ) override
    {
        return m_base->IsDrilledHole( aItem );
    }

    bool IsNonPlatedSlot( const PNS::ITEM* aItem ) override
    {
        return m_base->IsNonPlatedSlot( aItem );
    }

    bool IsKeepout( const PNS::ITEM* aObstacle, const PNS::ITEM* aItem, bool* aEnforce ) override
    {
        return m_base->IsKeepout( aObstacle, aItem, aEnforce );
    }

    bool QueryConstraint( PNS::CONSTRAINT_TYPE aType, const PNS::ITEM* aItemA,
                          const PNS::ITEM* aItemB, int aLayer,
                          PNS::CONSTRAINT* aConstraint ) override
    {
        return m_base->QueryConstraint( aType, aItemA, aItemB, aLayer, aConstraint );
    }

    void ClearCacheForItems( std::vector<const PNS::ITEM*>& aItems ) override
    {
        m_base->ClearCacheForItems( aItems );
    }

    void ClearCaches() override
    {
        m_base->ClearCaches();
    }

    void ClearTemporaryCaches() override
    {
        m_base->ClearTemporaryCaches();
    }

    int ClearanceEpsilon() const override
    {
        return m_base->ClearanceEpsilon();
    }

    const SHAPE_LINE_CHAIN& HullCache( const PNS::ITEM* aItem, int aClearance,
                                       int aWalkaroundThickness, int aLayer ) override
    {
        return m_base->HullCache( aItem, aClearance, aWalkaroundThickness, aLayer );
    }

private:
    PNS::RULE_RESOLVER* m_base;
    PNS_HEADLESS_IFACE* m_iface;
};

PNS_HEADLESS_IFACE::PNS_HEADLESS_IFACE() = default;
PNS_HEADLESS_IFACE::~PNS_HEADLESS_IFACE() = default;

void PNS_HEADLESS_IFACE::SyncWorld( PNS::NODE* aWorld )
{
    PNS_KICAD_IFACE_BASE::SyncWorld( aWorld );
    PNS::RULE_RESOLVER* baseResolver = PNS_KICAD_IFACE_BASE::GetRuleResolver();
    if( baseResolver && aWorld )
    {
        m_wrappedRuleResolver = std::make_unique<RuleResolverProxy>( baseResolver, this );
        aWorld->SetRuleResolver( m_wrappedRuleResolver.get() );
    }
}

PNS::RULE_RESOLVER* PNS_HEADLESS_IFACE::GetRuleResolver()
{
    if( m_wrappedRuleResolver )
        return m_wrappedRuleResolver.get();
    return PNS_KICAD_IFACE_BASE::GetRuleResolver();
}

bool PNS_HEADLESS_IFACE::ImportSizes( PNS::SIZES_SETTINGS& aSizes, PNS::ITEM* aStartItem,
                                      PNS::NET_HANDLE aNet, VECTOR2D aStartPosition )
{
    bool ok = PNS_KICAD_IFACE_BASE::ImportSizes( aSizes, aStartItem, aNet, aStartPosition );

    if( !ok || !m_board || !aStartItem || !aStartItem->Net() )
        return ok;

    PNS::RULE_RESOLVER* resolver = GetRuleResolver();
    if( !resolver )
        return ok;

    std::string netName = GetNetName( aStartItem->Net() ).ToStdString();
    std::string pNet, nNet;
    int         pol = 0;
    if( !ResolveExplicitDiffPair( netName, pNet, nNet, pol ) )
        return ok;

    PNS::NET_HANDLE coupledNet = resolver->DpCoupledNet( aStartItem->Net() );
    if( !coupledNet )
        return ok;

    const BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    PNS::CONSTRAINT              constraint;

    if( bds.UseNetClassDiffPair() )
    {
        PNS::SEGMENT dummyTrack;
        dummyTrack.SetEnds( aStartItem->Anchor( 0 ), aStartItem->Anchor( 0 ) );
        dummyTrack.SetLayer( m_startLayer );
        dummyTrack.SetNet( static_cast<NETINFO_ITEM*>( aStartItem->Net() ) );

        PNS::SEGMENT coupledTrack;
        coupledTrack.SetEnds( aStartItem->Anchor( 0 ), aStartItem->Anchor( 0 ) );
        coupledTrack.SetLayer( m_startLayer );
        coupledTrack.SetNet( static_cast<NETINFO_ITEM*>( coupledNet ) );

        if( resolver->QueryConstraint( PNS::CONSTRAINT_TYPE::CT_WIDTH, &dummyTrack,
                                       &coupledTrack, m_startLayer, &constraint ) )
        {
            int w = std::max( bds.m_TrackMinWidth, constraint.m_Value.Opt() );
            aSizes.SetDiffPairWidth( w );
            aSizes.SetDiffPairWidthSource( constraint.m_RuleName );
        }

        if( resolver->QueryConstraint( PNS::CONSTRAINT_TYPE::CT_DIFF_PAIR_GAP, &dummyTrack,
                                       &coupledTrack, m_startLayer, &constraint ) )
        {
            int g = std::max( bds.m_MinClearance, constraint.m_Value.Opt() );
            aSizes.SetDiffPairGap( g );
            aSizes.SetDiffPairViaGap( g );
            aSizes.SetDiffPairGapSource( constraint.m_RuleName );
        }
    }

    PNS::VIA dummyVia, coupledVia;
    dummyVia.SetNet( aStartItem->Net() );
    coupledVia.SetNet( coupledNet );

    if( resolver->QueryConstraint( PNS::CONSTRAINT_TYPE::CT_HOLE_TO_HOLE, &dummyVia,
                                   &coupledVia, UNDEFINED_LAYER, &constraint ) )
    {
        aSizes.SetDiffPairHoleToHole(
                std::max( constraint.m_Value.Min(), aSizes.GetHoleToHole() ) );
    }

    return ok;
}

void PNS_HEADLESS_IFACE::SetExplicitDiffPairs( std::vector<std::pair<std::string, std::string>> aPairs )
{
    m_explicitDiffPairs.clear();
    m_explicitDiffLookup.clear();

    for( auto& [pNet, nNet] : aPairs )
    {
        if( pNet.empty() || nNet.empty() || pNet == nNet )
            continue;
        m_explicitDiffPairs.emplace_back( pNet, nNet );
        m_explicitDiffLookup[pNet] = { nNet, +1 };
        m_explicitDiffLookup[nNet] = { pNet, -1 };
    }
}

void PNS_HEADLESS_IFACE::ClearExplicitDiffPairs()
{
    m_explicitDiffPairs.clear();
    m_explicitDiffLookup.clear();
}

void PNS_HEADLESS_IFACE::SetTempDiffPair( const std::string& aPNet, const std::string& aNNet )
{
    if( aPNet.empty() || aNNet.empty() || aPNet == aNNet )
    {
        m_tempDiffPair.reset();
        return;
    }
    m_tempDiffPair = std::make_pair( aPNet, aNNet );
}

void PNS_HEADLESS_IFACE::ClearTempDiffPair()
{
    m_tempDiffPair.reset();
}

bool PNS_HEADLESS_IFACE::ResolveExplicitDiffPair( const std::string& aNetName,
                                                  std::string& aOutPNet,
                                                  std::string& aOutNNet,
                                                  int& aOutPolarity ) const
{
    if( aNetName.empty() )
        return false;

    if( m_tempDiffPair.has_value() )
    {
        if( aNetName == m_tempDiffPair->first )
        {
            aOutPNet = m_tempDiffPair->first;
            aOutNNet = m_tempDiffPair->second;
            aOutPolarity = +1;
            return true;
        }
        if( aNetName == m_tempDiffPair->second )
        {
            aOutPNet = m_tempDiffPair->first;
            aOutNNet = m_tempDiffPair->second;
            aOutPolarity = -1;
            return true;
        }
    }

    auto it = m_explicitDiffLookup.find( aNetName );
    if( it != m_explicitDiffLookup.end() )
    {
        if( it->second.second > 0 )
        {
            aOutPNet = aNetName;
            aOutNNet = it->second.first;
            aOutPolarity = +1;
        }
        else
        {
            aOutPNet = it->second.first;
            aOutNNet = aNetName;
            aOutPolarity = -1;
        }
        return true;
    }

    return false;
}

int PNS_HEADLESS_IFACE::GetNetCode( PNS::NET_HANDLE aNet ) const
{
    if( aNet )
        return static_cast<NETINFO_ITEM*>( aNet )->GetNetCode();

    return -1;
}

wxString PNS_HEADLESS_IFACE::GetNetName( PNS::NET_HANDLE aNet ) const
{
    if( aNet )
        return static_cast<NETINFO_ITEM*>( aNet )->GetNetname();

    return wxEmptyString;
}

void PNS_HEADLESS_IFACE::ClearLastCommitIds()
{
    m_lastAddedIds.clear();
    m_lastRemovedIds.clear();
}

BOARD_CONNECTED_ITEM* PNS_HEADLESS_IFACE::createBoardItem( PNS::ITEM* aItem )
{
    BOARD_CONNECTED_ITEM* newBoardItem = nullptr;
    NETINFO_ITEM*         net = static_cast<NETINFO_ITEM*>( aItem->Net() );

    if( !net )
        net = NETINFO_LIST::OrphanedItem();

    switch( aItem->Kind() )
    {
    case PNS::ITEM::ARC_T:
    {
        PNS::ARC*        arc = static_cast<PNS::ARC*>( aItem );
        const SHAPE_ARC* arcShape = static_cast<const SHAPE_ARC*>( arc->Shape( -1 ) );
        PCB_ARC*         newArc = new PCB_ARC( m_board, arcShape );

        newArc->SetWidth( arc->Width() );
        newArc->SetLayer( GetBoardLayerFromPNSLayer( arc->Layers().Start() ) );
        newArc->SetNet( net );

        if( aItem->GetSourceItem() && aItem->GetSourceItem()->IsType( { PCB_TRACE_T, PCB_ARC_T } ) )
        {
            PCB_TRACK* src = static_cast<PCB_TRACK*>( aItem->GetSourceItem() );
            newArc->SetHasSolderMask( src->HasSolderMask() );
            newArc->SetLocalSolderMaskMargin( src->GetLocalSolderMaskMargin() );
        }

        newBoardItem = newArc;
        break;
    }

    case PNS::ITEM::SEGMENT_T:
    {
        PNS::SEGMENT* seg = static_cast<PNS::SEGMENT*>( aItem );
        PCB_TRACK*    track = new PCB_TRACK( m_board );
        const SEG&    s = seg->Seg();

        track->SetStart( VECTOR2I( s.A.x, s.A.y ) );
        track->SetEnd( VECTOR2I( s.B.x, s.B.y ) );
        track->SetWidth( seg->Width() );
        track->SetLayer( GetBoardLayerFromPNSLayer( seg->Layers().Start() ) );
        track->SetNet( net );

        if( aItem->GetSourceItem() && aItem->GetSourceItem()->IsType( { PCB_TRACE_T, PCB_ARC_T } ) )
        {
            PCB_TRACK* src = static_cast<PCB_TRACK*>( aItem->GetSourceItem() );
            track->SetHasSolderMask( src->HasSolderMask() );
            track->SetLocalSolderMaskMargin( src->GetLocalSolderMaskMargin() );
        }

        newBoardItem = track;
        break;
    }

    case PNS::ITEM::VIA_T:
    {
        PCB_VIA*  viaBoard = new PCB_VIA( m_board );
        PNS::VIA* via = static_cast<PNS::VIA*>( aItem );

        viaBoard->SetPosition( VECTOR2I( via->Pos().x, via->Pos().y ) );
        viaBoard->SetWidth( PADSTACK::ALL_LAYERS, via->Diameter( 0 ) );
        viaBoard->SetDrill( via->Drill() );
        viaBoard->SetNet( net );
        viaBoard->SetViaType( via->ViaType() ); // Must precede SetLayerPair()
        viaBoard->Padstack().SetUnconnectedLayerMode( via->UnconnectedLayerMode() );
        viaBoard->SetIsFree( via->IsFree() );
        viaBoard->SetLayerPair( GetBoardLayerFromPNSLayer( via->Layers().Start() ),
                                GetBoardLayerFromPNSLayer( via->Layers().End() ) );

        PNS_LAYER_RANGE holeLayers = via->HoleLayers();

        if( holeLayers.Start() >= 0 && holeLayers.End() >= 0 )
        {
            viaBoard->SetPrimaryDrillStartLayer( GetBoardLayerFromPNSLayer( holeLayers.Start() ) );
            viaBoard->SetPrimaryDrillEndLayer( GetBoardLayerFromPNSLayer( holeLayers.End() ) );
        }

        viaBoard->SetFrontPostMachining( via->HolePostMachining() );
        viaBoard->SetSecondaryDrillSize( via->SecondaryDrill() );

        if( std::optional<PNS_LAYER_RANGE> secLayers = via->SecondaryHoleLayers() )
        {
            viaBoard->SetSecondaryDrillStartLayer( GetBoardLayerFromPNSLayer( secLayers->Start() ) );
            viaBoard->SetSecondaryDrillEndLayer( GetBoardLayerFromPNSLayer( secLayers->End() ) );
        }
        else
        {
            viaBoard->SetSecondaryDrillStartLayer( UNDEFINED_LAYER );
            viaBoard->SetSecondaryDrillEndLayer( UNDEFINED_LAYER );
        }

        if( aItem->GetSourceItem() && aItem->GetSourceItem()->Type() == PCB_VIA_T )
        {
            PCB_VIA* srcVia = static_cast<PCB_VIA*>( aItem->GetSourceItem() );
            viaBoard->SetFrontTentingMode( srcVia->GetFrontTentingMode() );
            viaBoard->SetBackTentingMode( srcVia->GetBackTentingMode() );
        }

        newBoardItem = viaBoard;
        break;
    }

    default:
        return nullptr;
    }

    if( newBoardItem )
    {
        if( net->GetNetCode() <= 0 && m_board->GetDesignSettings().m_NetSettings )
        {
            NETINFO_ITEM* newNetInfo = newBoardItem->GetNet();
            newNetInfo->SetParent( m_board );
            newNetInfo->SetNetClass( m_board->GetDesignSettings().m_NetSettings->GetDefaultNetclass() );
        }

        if( aItem->IsLocked() )
            newBoardItem->SetLocked( true );
    }

    return newBoardItem;
}

void PNS_HEADLESS_IFACE::modifyBoardItem( PNS::ITEM* aItem )
{
    BOARD_ITEM* boardItem = aItem->Parent();

    if( !boardItem )
        return;

    switch( aItem->Kind() )
    {
    case PNS::ITEM::ARC_T:
    {
        PNS::ARC*        arc = static_cast<PNS::ARC*>( aItem );
        PCB_ARC*         arcBoard = static_cast<PCB_ARC*>( boardItem );
        const SHAPE_ARC* arcShape = static_cast<const SHAPE_ARC*>( arc->Shape( -1 ) );

        arcBoard->SetStart( VECTOR2I( arcShape->GetP0() ) );
        arcBoard->SetEnd( VECTOR2I( arcShape->GetP1() ) );
        arcBoard->SetMid( VECTOR2I( arcShape->GetArcMid() ) );
        arcBoard->SetWidth( arc->Width() );
        break;
    }

    case PNS::ITEM::SEGMENT_T:
    {
        PNS::SEGMENT* seg = static_cast<PNS::SEGMENT*>( aItem );
        PCB_TRACK*    track = static_cast<PCB_TRACK*>( boardItem );
        const SEG&    s = seg->Seg();

        track->SetStart( VECTOR2I( s.A.x, s.A.y ) );
        track->SetEnd( VECTOR2I( s.B.x, s.B.y ) );
        track->SetWidth( seg->Width() );
        break;
    }

    case PNS::ITEM::VIA_T:
    {
        PCB_VIA*  viaBoard = static_cast<PCB_VIA*>( boardItem );
        PNS::VIA* via = static_cast<PNS::VIA*>( aItem );

        viaBoard->SetPosition( VECTOR2I( via->Pos().x, via->Pos().y ) );
        viaBoard->SetWidth( PADSTACK::ALL_LAYERS, via->Diameter( 0 ) );
        viaBoard->SetDrill( via->Drill() );
        viaBoard->SetNet( static_cast<NETINFO_ITEM*>( via->Net() ) );
        viaBoard->SetViaType( via->ViaType() );
        viaBoard->Padstack().SetUnconnectedLayerMode( via->UnconnectedLayerMode() );
        viaBoard->SetIsFree( via->IsFree() );
        viaBoard->SetLayerPair( GetBoardLayerFromPNSLayer( via->Layers().Start() ),
                                GetBoardLayerFromPNSLayer( via->Layers().End() ) );

        PNS_LAYER_RANGE holeLayers = via->HoleLayers();

        if( holeLayers.Start() >= 0 && holeLayers.End() >= 0 )
        {
            viaBoard->SetPrimaryDrillStartLayer( GetBoardLayerFromPNSLayer( holeLayers.Start() ) );
            viaBoard->SetPrimaryDrillEndLayer( GetBoardLayerFromPNSLayer( holeLayers.End() ) );
        }

        viaBoard->SetFrontPostMachining( via->HolePostMachining() );
        viaBoard->SetSecondaryDrillSize( via->SecondaryDrill() );

        if( std::optional<PNS_LAYER_RANGE> secLayers = via->SecondaryHoleLayers() )
        {
            viaBoard->SetSecondaryDrillStartLayer( GetBoardLayerFromPNSLayer( secLayers->Start() ) );
            viaBoard->SetSecondaryDrillEndLayer( GetBoardLayerFromPNSLayer( secLayers->End() ) );
        }
        else
        {
            viaBoard->SetSecondaryDrillStartLayer( UNDEFINED_LAYER );
            viaBoard->SetSecondaryDrillEndLayer( UNDEFINED_LAYER );
        }
        break;
    }

    default:
        break;
    }
}

void PNS_HEADLESS_IFACE::RemoveItem( PNS::ITEM* aItem )
{
    if( aItem->OfKind( PNS::ITEM::SOLID_T ) )
        return;

    if( BOARD_ITEM* parent = aItem->Parent() )
        m_pendingRemove.push_back( parent );
}

void PNS_HEADLESS_IFACE::AddItem( PNS::ITEM* aItem )
{
    BOARD_CONNECTED_ITEM* boardItem = createBoardItem( aItem );

    if( boardItem )
    {
        aItem->SetParent( boardItem );
        boardItem->ClearFlags();
        m_pendingAdd.push_back( boardItem );
    }
}

void PNS_HEADLESS_IFACE::UpdateItem( PNS::ITEM* aItem )
{
    modifyBoardItem( aItem );
}

void PNS_HEADLESS_IFACE::Commit()
{
    for( BOARD_ITEM* item : m_pendingRemove )
    {
        m_lastRemovedIds.push_back( item->m_Uuid );
        m_board->Remove( item );
        delete item;
    }
    m_pendingRemove.clear();

    for( BOARD_CONNECTED_ITEM* item : m_pendingAdd )
    {
        item->ClearFlags();
        m_lastAddedIds.push_back( item->m_Uuid );
        m_board->Add( item );
    }
    m_pendingAdd.clear();

    m_board->GetConnectivity()->Build( m_board );
}
