/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation; either version 2 of the License, or (at your option)
 * any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef _NAV_MESH_TILE_BUILDER_H
#define _NAV_MESH_TILE_BUILDER_H

#include "Define.h"
#include "MapDefines.h"
#include "TerrainBuilder.h"

#include <DetourNavMesh.h>
#include <vector>

namespace MMAP
{
    void GetNavMeshTileBounds(uint32 tileX, uint32 tileY, float const* verts, uint32 vertCount, float* bmin, float* bmax);

    // Builds one Detour navmesh tile from already-loaded terrain/vmap/GO MeshData using the
    // tile's recast config. Shared by the mmaps generator and runtime dynamic tile rebuilds.
    bool BuildNavMeshTile(MmapTileRecastConfig const& cfg, uint32 mapID, uint32 tileX, uint32 tileY,
        MeshData& meshData, float const bmin[3], float const bmax[3],
        dtNavMeshParams const* navMeshParams, std::vector<unsigned char>& outData);
}

#endif // _NAV_MESH_TILE_BUILDER_H
