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

#ifndef _DYNAMIC_MMAP_TILE_BUILDER_H
#define _DYNAMIC_MMAP_TILE_BUILDER_H

#include "Define.h"
#include <memory>

class GameObjectModel;
class Map;

namespace MMAP
{
    // Runtime per-map dynamic navmesh tile rebuilder. Rebuilds affected world tiles from
    // terrain + static vmaps + current enabled dynamic GO models off the map thread and swaps
    // completed tiles into the live dtNavMesh. Prior-art credit: runtime dynamic-object
    // navmesh tile rebuilding follows TrinityCore's DynamicMMapTileBuilder (Shauren 6a767c3bd6,
    // Macsimka 5f0491c8d3; GPLv2); this is an independent AC implementation.
    class DynamicMMapTileBuilder
    {
    public:
        explicit DynamicMMapTileBuilder(Map* map);
        ~DynamicMMapTileBuilder();

        DynamicMMapTileBuilder(DynamicMMapTileBuilder const&) = delete;
        DynamicMMapTileBuilder& operator=(DynamicMMapTileBuilder const&) = delete;

        void RequestTileForModel(GameObjectModel const& model);
        void Update(uint32 diff);

    private:
        struct Impl;
        std::unique_ptr<Impl> _impl;
    };
}

#endif // _DYNAMIC_MMAP_TILE_BUILDER_H
