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

#include "TransportNavMesh.h"

#include "Config.h"
#include "Log.h"
#include "MMapMgr.h"
#include "MapDefines.h"
#include "StringFormat.h"

#include <DetourNavMesh.h>
#include <DetourNavMeshQuery.h>

#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

struct TransportNavMeshMgr::Impl
{
    struct Entry
    {
        std::shared_ptr<dtNavMesh> Mesh;
        bool Attempted = false;
        std::unordered_map<std::thread::id, MMAP::ManagedNavMeshQuery> Queries;
    };

    std::mutex Mutex;
    std::unordered_map<uint32, Entry> Entries;

    bool Load(uint32 displayId, Entry& entry)
    {
        std::string const path = Acore::StringFormat("{}/mmaps/go{:04}.mmtile",
            sConfigMgr->GetOption<std::string>("DataDir", "."), displayId);

        FILE* file = fopen(path.c_str(), "rb");
        if (!file)
        {
            LOG_DEBUG("movement", "TransportNavMesh: no navmesh file for displayId {} ({})", displayId, path);
            return false;
        }

        MmapTileHeader header;
        if (fread(&header, sizeof(MmapTileHeader), 1, file) != 1 || header.mmapMagic != MMAP_MAGIC)
        {
            fclose(file);
            LOG_ERROR("movement", "TransportNavMesh: bad header in {}", path);
            return false;
        }

        if (header.mmapVersion != MMAP_VERSION)
        {
            fclose(file);
            LOG_ERROR("movement", "TransportNavMesh: {} was built with generator v{}, expected v{}",
                path, header.mmapVersion, MMAP_VERSION);
            return false;
        }

        if (!header.size)
        {
            fclose(file);
            LOG_ERROR("movement", "TransportNavMesh: empty tile in {}", path);
            return false;
        }

        unsigned char* data = (unsigned char*)dtAlloc(header.size, DT_ALLOC_PERM);
        if (!data)
        {
            fclose(file);
            LOG_ERROR("movement", "TransportNavMesh: failed to allocate {} bytes for {}", header.size, path);
            return false;
        }

        if (fread(data, header.size, 1, file) != 1)
        {
            fclose(file);
            dtFree(data);
            LOG_ERROR("movement", "TransportNavMesh: failed to read tile data from {}", path);
            return false;
        }
        fclose(file);

        dtNavMesh* mesh = dtAllocNavMesh();
        if (!mesh)
        {
            dtFree(data);
            LOG_ERROR("movement", "TransportNavMesh: failed to allocate navmesh for {}", path);
            return false;
        }

        dtStatus const status = mesh->init(data, int(header.size), DT_TILE_FREE_DATA);
        if (dtStatusFailed(status))
        {
            dtFreeNavMesh(mesh);
            dtFree(data);
            LOG_ERROR("movement", "TransportNavMesh: failed to initialize navmesh from {} (status {:#x})", path, uint32(status));
            return false;
        }

        entry.Mesh = std::shared_ptr<dtNavMesh>(mesh, MMAP::NavMeshDeleter());
        LOG_DEBUG("movement", "TransportNavMesh: loaded {} for displayId {}", path, displayId);
        return true;
    }
};

TransportNavMeshMgr* TransportNavMeshMgr::instance()
{
    static TransportNavMeshMgr instance;
    return &instance;
}

TransportNavMeshMgr::TransportNavMeshMgr() : _impl(std::make_unique<Impl>())
{
}

TransportNavMeshMgr::~TransportNavMeshMgr() = default;

dtNavMeshQuery const* TransportNavMeshMgr::GetQuery(uint32 displayId)
{
    if (!displayId)
        return nullptr;

    std::lock_guard<std::mutex> lock(_impl->Mutex);
    auto& entry = _impl->Entries[displayId];
    if (!entry.Attempted)
    {
        entry.Attempted = true;
        _impl->Load(displayId, entry);
    }

    if (!entry.Mesh)
        return nullptr;

    std::thread::id const threadId = std::this_thread::get_id();
    auto itr = entry.Queries.find(threadId);
    if (itr == entry.Queries.end())
    {
        dtNavMeshQuery* query = dtAllocNavMeshQuery();
        if (!query)
            return nullptr;

        dtStatus const status = query->init(entry.Mesh.get(), 2048);
        if (dtStatusFailed(status))
        {
            dtFreeNavMeshQuery(query);
            LOG_ERROR("movement", "TransportNavMesh: failed to create query for displayId {} (status {:#x})", displayId, uint32(status));
            return nullptr;
        }

        itr = entry.Queries.emplace(threadId, MMAP::ManagedNavMeshQuery(query)).first;
    }

    return itr->second.get();
}
