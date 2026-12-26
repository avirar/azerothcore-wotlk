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

#include "NavMeshTileBuilder.h"

#include <DetourCommon.h>
#include <DetourNavMeshBuilder.h>
#include <Recast.h>

#include <cstring>
#include <memory>

namespace
{
    struct Tile
    {
        rcCompactHeightfield* chf{nullptr};
        rcHeightfield* solid{nullptr};
        rcContourSet* cset{nullptr};
        rcPolyMesh* pmesh{nullptr};
        rcPolyMeshDetail* dmesh{nullptr};

        ~Tile()
        {
            rcFreeCompactHeightfield(chf);
            rcFreeContourSet(cset);
            rcFreeHeightField(solid);
            rcFreePolyMesh(pmesh);
            rcFreePolyMeshDetail(dmesh);
        }
    };

    void modAlmostUnwalkableTriangles(float playerSlopeAngle, float const* verts, int /*nv*/,
        int const* tris, int nt, unsigned char* areas)
    {
        float const walkableThr = std::cos(playerSlopeAngle / 180.0f * static_cast<float>(M_PI));
        float norm[3];

        for (int i = 0; i < nt; ++i)
        {
            if (areas[i] == RC_NULL_AREA)
                continue;

            int const* tri = &tris[i * 3];
            float e0[3], e1[3];
            rcVsub(e0, &verts[tri[1] * 3], &verts[tri[0] * 3]);
            rcVsub(e1, &verts[tri[2] * 3], &verts[tri[0] * 3]);
            rcVcross(norm, e0, e1);
            rcVnormalize(norm);

            if (norm[1] <= walkableThr)
                areas[i] = NAV_GROUND_STEEP;
        }
    }

    rcConfig getRecastConfig(MmapTileRecastConfig const& cfg, float const bmin[3], float const bmax[3])
    {
        rcConfig config;
        memset(&config, 0, sizeof(rcConfig));

        rcVcopy(config.bmin, bmin);
        rcVcopy(config.bmax, bmax);

        config.maxVertsPerPoly = DT_VERTS_PER_POLYGON;
        config.cs = cfg.cellSizeHorizontal;
        config.ch = cfg.cellSizeVertical;
        config.walkableSlopeAngle = cfg.walkableSlopeAngle;
        config.tileSize = cfg.vertexPerTileEdge;
        config.walkableRadius = cfg.walkableRadius;
        config.borderSize = cfg.walkableRadius + 3;
        config.maxEdgeLen = cfg.vertexPerTileEdge + 1;
        config.walkableHeight = cfg.walkableHeight;
        config.walkableClimb = cfg.walkableClimb;
        config.minRegionArea = rcSqr(60);
        config.mergeRegionArea = rcSqr(50);
        config.maxSimplificationError = cfg.maxSimplificationError;
        config.detailSampleDist = config.cs * 16;
        config.detailSampleMaxError = config.ch * 1;
        return config;
    }
}

namespace MMAP
{
    void GetNavMeshTileBounds(uint32 tileX, uint32 tileY, float const* verts, uint32 vertCount, float* bmin, float* bmax)
    {
        if (verts && vertCount)
            rcCalcBounds(verts, int(vertCount), bmin, bmax);
        else
        {
            bmin[1] = FLT_MIN;
            bmax[1] = FLT_MAX;
        }

        bmax[0] = (32 - int(tileX)) * GRID_SIZE;
        bmax[2] = (32 - int(tileY)) * GRID_SIZE;
        bmin[0] = bmax[0] - GRID_SIZE;
        bmin[2] = bmax[2] - GRID_SIZE;
    }

    bool BuildNavMeshTile(MmapTileRecastConfig const& cfg, uint32 mapID, uint32 tileX, uint32 tileY,
        MeshData& meshData, float const bmin[3], float const bmax[3],
        dtNavMeshParams const* navMeshParams, std::vector<unsigned char>& outData)
    {
        outData.clear();
        (void)mapID;
        (void)tileX;
        (void)tileY;
        if (!navMeshParams)
            return false;

        float* tVerts = meshData.solidVerts.getCArray();
        int tVertCount = meshData.solidVerts.size() / 3;
        int* tTris = meshData.solidTris.getCArray();
        int tTriCount = meshData.solidTris.size() / 3;

        float* lVerts = meshData.liquidVerts.getCArray();
        int lVertCount = meshData.liquidVerts.size() / 3;
        int* lTris = meshData.liquidTris.getCArray();
        int lTriCount = meshData.liquidTris.size() / 3;
        uint8* lTriFlags = meshData.liquidType.getCArray();

        rcConfig config = getRecastConfig(cfg, bmin, bmax);
        rcCalcGridSize(config.bmin, config.bmax, config.cs, &config.width, &config.height);

        int const tilesPerMap = int(cfg.tilesPerMapEdge);
        if (tilesPerMap <= 0)
            return false;

        std::unique_ptr<Tile[]> tiles(new Tile[size_t(tilesPerMap) * tilesPerMap]);
        std::unique_ptr<rcPolyMesh*[]> pmmerge(new rcPolyMesh*[size_t(tilesPerMap) * tilesPerMap]());
        std::unique_ptr<rcPolyMeshDetail*[]> dmmerge(new rcPolyMeshDetail*[size_t(tilesPerMap) * tilesPerMap]());
        int nmerge = 0;

        rcContext context(false);

        for (int y = 0; y < tilesPerMap; ++y)
        {
            for (int x = 0; x < tilesPerMap; ++x)
            {
                Tile& tile = tiles[size_t(x) + size_t(y) * tilesPerMap];

                rcConfig tileCfg = config;
                tileCfg.width = config.tileSize + config.borderSize * 2;
                tileCfg.height = config.tileSize + config.borderSize * 2;
                tileCfg.bmin[0] = config.bmin[0] + x * float(config.tileSize * config.cs);
                tileCfg.bmin[2] = config.bmin[2] + y * float(config.tileSize * config.cs);
                tileCfg.bmax[0] = config.bmin[0] + (x + 1) * float(config.tileSize * config.cs);
                tileCfg.bmax[2] = config.bmin[2] + (y + 1) * float(config.tileSize * config.cs);
                tileCfg.bmin[0] -= tileCfg.borderSize * tileCfg.cs;
                tileCfg.bmin[2] -= tileCfg.borderSize * tileCfg.cs;
                tileCfg.bmax[0] += tileCfg.borderSize * tileCfg.cs;
                tileCfg.bmax[2] += tileCfg.borderSize * tileCfg.cs;

                tile.solid = rcAllocHeightfield();
                if (!tile.solid || !rcCreateHeightfield(&context, *tile.solid, tileCfg.width, tileCfg.height,
                        tileCfg.bmin, tileCfg.bmax, tileCfg.cs, tileCfg.ch))
                    continue;

                std::unique_ptr<unsigned char[]> triFlags(new unsigned char[size_t(tTriCount)]);
                memset(triFlags.get(), NAV_GROUND, size_t(tTriCount) * sizeof(unsigned char));
                rcClearUnwalkableTriangles(&context, tileCfg.walkableSlopeAngle, tVerts, tVertCount, tTris, tTriCount, triFlags.get());
                modAlmostUnwalkableTriangles(50.0f, tVerts, tVertCount, tTris, tTriCount, triFlags.get());
                rcRasterizeTriangles(&context, tVerts, tVertCount, tTris, triFlags.get(), tTriCount, *tile.solid, config.walkableClimb);

                rcFilterLowHangingWalkableObstacles(&context, config.walkableClimb, *tile.solid);
                rcFilterLedgeSpans(&context, tileCfg.walkableHeight, tileCfg.walkableClimb, *tile.solid);
                rcFilterWalkableLowHeightSpans(&context, tileCfg.walkableHeight, *tile.solid);

                rcRasterizeTriangles(&context, lVerts, lVertCount, lTris, lTriFlags, lTriCount, *tile.solid, config.walkableClimb);

                tile.chf = rcAllocCompactHeightfield();
                if (!tile.chf || !rcBuildCompactHeightfield(&context, tileCfg.walkableHeight, tileCfg.walkableClimb,
                        *tile.solid, *tile.chf))
                    continue;

                if (!rcErodeWalkableArea(&context, config.walkableRadius, *tile.chf))
                    continue;
                if (!rcBuildDistanceField(&context, *tile.chf))
                    continue;
                if (!rcBuildRegions(&context, *tile.chf, tileCfg.borderSize, tileCfg.minRegionArea, tileCfg.mergeRegionArea))
                    continue;

                tile.cset = rcAllocContourSet();
                if (!tile.cset || !rcBuildContours(&context, *tile.chf, tileCfg.maxSimplificationError, tileCfg.maxEdgeLen, *tile.cset))
                    continue;

                tile.pmesh = rcAllocPolyMesh();
                if (!tile.pmesh || !rcBuildPolyMesh(&context, *tile.cset, tileCfg.maxVertsPerPoly, *tile.pmesh))
                    continue;

                tile.dmesh = rcAllocPolyMeshDetail();
                if (!tile.dmesh || !rcBuildPolyMeshDetail(&context, *tile.pmesh, *tile.chf,
                        tileCfg.detailSampleDist, tileCfg.detailSampleMaxError, *tile.dmesh))
                    continue;

                rcFreeHeightField(tile.solid);
                tile.solid = nullptr;
                rcFreeCompactHeightfield(tile.chf);
                tile.chf = nullptr;
                rcFreeContourSet(tile.cset);
                tile.cset = nullptr;

                pmmerge[nmerge] = tile.pmesh;
                dmmerge[nmerge] = tile.dmesh;
                tile.pmesh = nullptr;
                tile.dmesh = nullptr;
                ++nmerge;
            }
        }

        if (!nmerge)
            return false;

        rcPolyMesh* polyMesh = rcAllocPolyMesh();
        rcPolyMeshDetail* detailMesh = rcAllocPolyMeshDetail();
        if (!polyMesh || !detailMesh || !rcMergePolyMeshes(&context, pmmerge.get(), nmerge, *polyMesh) ||
            !rcMergePolyMeshDetails(&context, dmmerge.get(), nmerge, *detailMesh))
        {
            rcFreePolyMesh(polyMesh);
            rcFreePolyMeshDetail(detailMesh);
            for (int i = 0; i < nmerge; ++i)
            {
                rcFreePolyMesh(pmmerge[i]);
                rcFreePolyMeshDetail(dmmerge[i]);
            }
            return false;
        }

        for (int i = 0; i < nmerge; ++i)
        {
            rcFreePolyMesh(pmmerge[i]);
            rcFreePolyMeshDetail(dmmerge[i]);
        }

        for (int i = 0; i < polyMesh->npolys; ++i)
            if (polyMesh->areas[i] & RC_WALKABLE_AREA)
                polyMesh->flags[i] = polyMesh->areas[i];

        dtNavMeshCreateParams params;
        memset(&params, 0, sizeof(params));
        params.verts = polyMesh->verts;
        params.vertCount = polyMesh->nverts;
        params.polys = polyMesh->polys;
        params.polyAreas = polyMesh->areas;
        params.polyFlags = polyMesh->flags;
        params.polyCount = polyMesh->npolys;
        params.nvp = polyMesh->nvp;
        params.detailMeshes = detailMesh->meshes;
        params.detailVerts = detailMesh->verts;
        params.detailVertsCount = detailMesh->nverts;
        params.detailTris = detailMesh->tris;
        params.detailTriCount = detailMesh->ntris;

        params.offMeshConVerts = meshData.offMeshConnections.size() ? meshData.offMeshConnections.getCArray() : nullptr;
        params.offMeshConCount = meshData.offMeshConnections.size() / 6;
        params.offMeshConRad = meshData.offMeshConnectionRads.size() ? meshData.offMeshConnectionRads.getCArray() : nullptr;
        params.offMeshConDir = meshData.offMeshConnectionDirs.size() ? meshData.offMeshConnectionDirs.getCArray() : nullptr;
        params.offMeshConAreas = meshData.offMeshConnectionsAreas.size() ? meshData.offMeshConnectionsAreas.getCArray() : nullptr;
        params.offMeshConFlags = meshData.offMeshConnectionsFlags.size() ? meshData.offMeshConnectionsFlags.getCArray() : nullptr;

        params.walkableHeight = cfg.baseUnitDim * config.walkableHeight;
        params.walkableRadius = cfg.baseUnitDim * config.walkableRadius;
        params.walkableClimb = cfg.baseUnitDim * config.walkableClimb;
        params.tileX = (((bmin[0] + bmax[0]) / 2) - navMeshParams->orig[0]) / GRID_SIZE;
        params.tileY = (((bmin[2] + bmax[2]) / 2) - navMeshParams->orig[2]) / GRID_SIZE;
        rcVcopy(params.bmin, bmin);
        rcVcopy(params.bmax, bmax);
        params.cs = config.cs;
        params.ch = config.ch;
        params.tileLayer = 0;
        params.buildBvTree = true;

        bool ok = false;
        if (params.nvp <= DT_VERTS_PER_POLYGON && params.vertCount < 0xffff &&
            params.vertCount && params.verts && params.polyCount && params.polys &&
            params.detailMeshes && params.detailVerts && params.detailTris)
        {
            unsigned char* navData = nullptr;
            int navDataSize = 0;
            if (dtCreateNavMeshData(&params, &navData, &navDataSize))
            {
                outData.assign(navData, navData + navDataSize);
                dtFree(navData);
                ok = true;
            }
        }

        rcFreePolyMesh(polyMesh);
        rcFreePolyMeshDetail(detailMesh);
        return ok;
    }
}
