/*
 * Headless PNS router interface implementation (KiCad 10.0.4).
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#include "pns_headless_iface.h"

#include <pns_arc.h>
#include <pns_item.h>
#include <pns_segment.h>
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
