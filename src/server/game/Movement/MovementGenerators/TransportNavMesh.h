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

#ifndef _TRANSPORT_NAV_MESH_H
#define _TRANSPORT_NAV_MESH_H

#include "Define.h"
#include <memory>

class dtNavMeshQuery;

// Per-displayId transport-local navmesh cache (mmaps/go%04u.mmtile). Prior-art credit: the
// per-displayId transport navmesh approach for boats/zeppelins/lifts follows cMaNGOS /
// vMaNGOS (GPLv2); this implementation uses AC's mmap tile format and Detour queries.
class TransportNavMeshMgr
{
public:
    static TransportNavMeshMgr* instance();

    // Returns a query for this thread/displayId, or nullptr when no transport navmesh is
    // available (missing file/disabled data). Queries are cached per thread because
    // dtNavMeshQuery is not thread-safe.
    [[nodiscard]] dtNavMeshQuery const* GetQuery(uint32 displayId);

    TransportNavMeshMgr(TransportNavMeshMgr const&) = delete;
    TransportNavMeshMgr& operator=(TransportNavMeshMgr const&) = delete;

private:
    TransportNavMeshMgr();
    ~TransportNavMeshMgr();

    struct Impl;
    std::unique_ptr<Impl> _impl;
};

#endif // _TRANSPORT_NAV_MESH_H
