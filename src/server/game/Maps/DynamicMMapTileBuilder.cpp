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

#include "DynamicMMapTileBuilder.h"

#include "GameObjectModel.h"
#include "GridDefines.h"
#include "Log.h"
#include "Map.h"
#include "MapDefines.h"
#include "MapCollisionData.h"
#include "NavMeshTileBuilder.h"
#include "StringFormat.h"
#include "TerrainBuilder.h"
#include "World.h"
#include "WorldModel.h"

#include <DetourAlloc.h>
#include <DetourNavMesh.h>
#include <DetourNavMeshBuilder.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace
{
    struct ObjectSnapshot
    {
        std::shared_ptr<VMAP::WorldModel> Model;
        G3D::Vector3 Position;
        float Orientation = 0.0f;
        float Scale = 1.0f;
        bool IsWmo = false;
        uint32 DisplayId = 0;
    };

    struct WorkItem
    {
        uint32 MapId = 0;
        uint32 GridX = 0;
        uint32 GridY = 0;
        uint32 GenTileX = 0;
        uint32 GenTileY = 0;
        uint32 Revision = 0;
        uint64_t Signature = 0;
        std::string DataPath;
        MmapTileRecastConfig RecastConfig{};
        dtNavMeshParams NavParams{};
        std::vector<ObjectSnapshot> Objects;
    };

    struct JobResult
    {
        bool Success = false;
        std::vector<unsigned char> Data;
    };

    struct Job
    {
        WorkItem Item;
        std::atomic<bool> Done{false};
        std::atomic<bool> Cancelled{false};
        JobResult Result;
    };

    uint64_t CombineHash(uint64_t seed, uint64_t value)
    {
        return seed ^ (value + 0x9e3779b97f4a7c15ULL + (seed << 6) + (seed >> 2));
    }

    uint64_t SnapshotSignature(std::vector<ObjectSnapshot> const& objects)
    {
        uint64_t signature = 1469598103934665603ULL;
        for (ObjectSnapshot const& object : objects)
        {
            uint32 positionBits[3] = {};
            uint32 orientationBits = 0;
            uint32 scaleBits = 0;
            std::memcpy(positionBits, &object.Position, sizeof(positionBits));
            std::memcpy(&orientationBits, &object.Orientation, sizeof(orientationBits));
            std::memcpy(&scaleBits, &object.Scale, sizeof(scaleBits));

            signature = CombineHash(signature, object.DisplayId);
            signature = CombineHash(signature, object.IsWmo ? 1u : 0u);
            signature = CombineHash(signature, positionBits[0]);
            signature = CombineHash(signature, positionBits[1]);
            signature = CombineHash(signature, positionBits[2]);
            signature = CombineHash(signature, orientationBits);
            signature = CombineHash(signature, scaleBits);
        }
        return signature;
    }

    bool SnapshotLess(ObjectSnapshot const& a, ObjectSnapshot const& b)
    {
        if (a.DisplayId != b.DisplayId)
            return a.DisplayId < b.DisplayId;
        if (a.Position.x != b.Position.x)
            return a.Position.x < b.Position.x;
        if (a.Position.y != b.Position.y)
            return a.Position.y < b.Position.y;
        if (a.Position.z != b.Position.z)
            return a.Position.z < b.Position.z;
        if (a.Orientation != b.Orientation)
            return a.Orientation < b.Orientation;
        return a.Scale < b.Scale;
    }

    JobResult BuildJob(WorkItem const& item)
    {
        JobResult result;
        auto const start = std::chrono::steady_clock::now();

        MMAP::TerrainBuilder terrain(item.DataPath, false, {});
        MMAP::MeshData meshData;

        terrain.loadMap(item.MapId, item.GenTileX, item.GenTileY, meshData);
        terrain.loadVMap(item.MapId, item.GenTileY, item.GenTileX, meshData, false);

        for (ObjectSnapshot const& object : item.Objects)
        {
            if (!object.Model)
                continue;

            std::vector<VMAP::GroupModel> groupModels;
            object.Model->GetGroupModels(groupModels);

            G3D::Matrix3 rotation = G3D::Matrix3::fromEulerAnglesZYX(G3D::pi() - object.Orientation, 0, 0);
            G3D::Vector3 position(-object.Position.x, -object.Position.y, object.Position.z);

            for (VMAP::GroupModel& groupModel : groupModels)
            {
                std::vector<G3D::Vector3> tempVertices;
                std::vector<VMAP::MeshTriangle> tempTriangles;
                VMAP::WmoLiquid* liquid = nullptr;
                groupModel.GetMeshData(tempVertices, tempTriangles, liquid);

                std::vector<G3D::Vector3> transformedVertices;
                MMAP::TerrainBuilder::transform(tempVertices, transformedVertices, object.Scale, rotation, position);

                int const offset = int(meshData.solidVerts.size() / 3);
                MMAP::TerrainBuilder::copyVertices(transformedVertices, meshData.solidVerts);
                MMAP::TerrainBuilder::copyIndices(tempTriangles, meshData.solidTris, offset, !object.IsWmo);
            }
        }

        if (!meshData.solidVerts.size() && !meshData.liquidVerts.size())
            return result;

        MMAP::TerrainBuilder::cleanVertices(meshData.solidVerts, meshData.solidTris);
        MMAP::TerrainBuilder::cleanVertices(meshData.liquidVerts, meshData.liquidTris);

        G3D::Array<float> allVerts;
        allVerts.append(meshData.liquidVerts);
        allVerts.append(meshData.solidVerts);
        if (!allVerts.size())
            return result;

        float bmin[3], bmax[3];
        MMAP::GetNavMeshTileBounds(item.GenTileX, item.GenTileY, allVerts.getCArray(),
            uint32(allVerts.size() / 3), bmin, bmax);

        result.Success = MMAP::BuildNavMeshTile(item.RecastConfig, item.MapId, item.GenTileX, item.GenTileY,
            meshData, bmin, bmax, &item.NavParams, result.Data);

        auto const elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start).count();
        LOG_DEBUG("maps", "DynamicMMapTileBuilder: built map {} tile ({},{}) in {} ms ({} model(s), {} solid tris)",
            item.MapId, item.GridX, item.GridY, elapsedMs, item.Objects.size(),
            meshData.solidTris.size() / 3);
        return result;
    }

    class BuildWorker
    {
    public:
        static BuildWorker& Instance()
        {
            static BuildWorker worker;
            return worker;
        }

        void Enqueue(std::shared_ptr<Job> job)
        {
            {
                std::lock_guard<std::mutex> lock(_mutex);
                _queue.push_front(std::move(job));
            }
            _condition.notify_one();
        }

    private:
        BuildWorker()
        {
            unsigned int threadCount = std::thread::hardware_concurrency();
            threadCount = std::min(4u, std::max(1u, threadCount / 4u));
            _threads.reserve(threadCount);
            for (unsigned int i = 0; i < threadCount; ++i)
                _threads.emplace_back(&BuildWorker::Run, this);
        }

        ~BuildWorker()
        {
            {
                std::lock_guard<std::mutex> lock(_mutex);
                _stop = true;
            }
            _condition.notify_all();
            for (std::thread& thread : _threads)
                if (thread.joinable())
                    thread.join();
        }

        void Run()
        {
            while (true)
            {
                std::shared_ptr<Job> job;
                {
                    std::unique_lock<std::mutex> lock(_mutex);
                    _condition.wait(lock, [this] { return _stop || !_queue.empty(); });
                    if (_stop && _queue.empty())
                        return;
                    job = std::move(_queue.front());
                    _queue.pop_front();
                }

                if (!job->Cancelled.load(std::memory_order_relaxed))
                    job->Result = BuildJob(job->Item);
                job->Done.store(true, std::memory_order_release);
            }
        }

        std::mutex _mutex;
        std::condition_variable _condition;
        std::deque<std::shared_ptr<Job>> _queue;
        std::vector<std::thread> _threads;
        bool _stop = false;
    };
}

struct MMAP::DynamicMMapTileBuilder::Impl
{
    explicit Impl(Map* map) : MapPtr(map)
    {
    }

    Map* MapPtr;
    uint32 ElapsedMs = 0;
    uint32 NextRevision = 1;
    std::unordered_set<uint32> PendingTiles;
    std::unordered_map<uint32, uint32> TileRevision;
    std::unordered_map<uint32, std::shared_ptr<Job>> InFlight;
    std::unordered_map<uint32, uint64_t> LastSignature;

    static uint32 PackTile(uint32 x, uint32 y) { return (x << 16) | y; }

    bool ApplyTile(WorkItem const& item, JobResult const& result)
    {
        if (!result.Success || result.Data.size() < sizeof(dtMeshHeader))
            return false;

        dtNavMesh* navMesh = MapPtr->GetMapCollisionData().GetMMapData().GetNavMeshMutable();
        if (!navMesh)
            return false;

        dtMeshHeader const* newHeader = reinterpret_cast<dtMeshHeader const*>(result.Data.data());
        dtTileRef oldRef = navMesh->getTileRefAt(newHeader->x, newHeader->y, 0);
        if (!oldRef)
        {
            LOG_DEBUG("maps", "DynamicMMapTileBuilder: map {} tile ({},{}) not loaded, discard",
                item.MapId, item.GridX, item.GridY);
            return false;
        }

        unsigned char* data = (unsigned char*)dtAlloc(int(result.Data.size()), DT_ALLOC_PERM);
        if (!data)
            return false;
        std::memcpy(data, result.Data.data(), result.Data.size());

        navMesh->removeTile(oldRef, nullptr, nullptr);
        dtTileRef newRef = 0;
        dtStatus const status = navMesh->addTile(data, int(result.Data.size()), DT_TILE_FREE_DATA, oldRef, &newRef);
        if (dtStatusFailed(status))
        {
            dtFree(data);
            LOG_ERROR("maps", "DynamicMMapTileBuilder: failed to swap map {} tile ({},{}) status {:#x}",
                item.MapId, item.GridX, item.GridY, uint32(status));
            return false;
        }

        LOG_DEBUG("maps", "DynamicMMapTileBuilder: swapped map {} tile ({},{}) with {} dynamic model(s)",
            item.MapId, item.GridX, item.GridY, item.Objects.size());
        return true;
    }
};

MMAP::DynamicMMapTileBuilder::DynamicMMapTileBuilder(Map* map) : _impl(std::make_unique<Impl>(map))
{
}

MMAP::DynamicMMapTileBuilder::~DynamicMMapTileBuilder() = default;

void MMAP::DynamicMMapTileBuilder::RequestTileForModel(GameObjectModel const& model)
{
    if (!_impl || !_impl->MapPtr || !model.IsIncludedInNavMesh())
        return;

    G3D::AABox const& bounds = model.GetBounds();
    GridCoord const c1 = Acore::ComputeGridCoord(bounds.low().x, bounds.low().y);
    GridCoord const c2 = Acore::ComputeGridCoord(bounds.high().x, bounds.high().y);

    uint32 const minX = std::min(c1.x_coord, c2.x_coord);
    uint32 const maxX = std::max(c1.x_coord, c2.x_coord);
    uint32 const minY = std::min(c1.y_coord, c2.y_coord);
    uint32 const maxY = std::max(c1.y_coord, c2.y_coord);

    for (uint32 gx = minX; gx <= maxX && gx < MAX_NUMBER_OF_GRIDS; ++gx)
    {
        for (uint32 gy = minY; gy <= maxY && gy < MAX_NUMBER_OF_GRIDS; ++gy)
        {
            uint32 const key = Impl::PackTile(gx, gy);
            _impl->PendingTiles.insert(key);
            _impl->TileRevision[key] = _impl->NextRevision++;
            auto inFlight = _impl->InFlight.find(key);
            if (inFlight != _impl->InFlight.end() && inFlight->second)
                inFlight->second->Cancelled.store(true, std::memory_order_relaxed);
        }
    }
}

void MMAP::DynamicMMapTileBuilder::Update(uint32 diff)
{
    if (!_impl || !_impl->MapPtr)
        return;

    Impl& impl = *_impl;

    for (auto itr = impl.InFlight.begin(); itr != impl.InFlight.end();)
    {
        std::shared_ptr<Job> job = itr->second;
        if (!job->Done.load(std::memory_order_acquire))
        {
            ++itr;
            continue;
        }

        uint32 const key = itr->first;
        uint32 const currentRevision = impl.TileRevision[key];
        if (job->Item.Revision == currentRevision)
        {
            if (!job->Result.Success)
                LOG_DEBUG("maps", "DynamicMMapTileBuilder: build failed map {} tile ({},{})",
                    job->Item.MapId, job->Item.GridX, job->Item.GridY);
            else if (impl.ApplyTile(job->Item, job->Result))
                impl.LastSignature[key] = job->Item.Signature;
        }
        else
        {
            impl.PendingTiles.insert(key);
        }

        itr = impl.InFlight.erase(itr);
    }

    impl.ElapsedMs += diff;
    if (impl.ElapsedMs < 1000)
        return;
    impl.ElapsedMs = 0;

    if (impl.PendingTiles.empty())
        return;

    dtNavMesh const* navMesh = impl.MapPtr->GetMapCollisionData().GetMMapData().GetNavMesh();
    if (!navMesh)
        return;

    std::string const dataPath = sWorld->GetDataPath();
    std::vector<uint32> keys(impl.PendingTiles.begin(), impl.PendingTiles.end());
    for (uint32 key : keys)
    {
        if (impl.InFlight.count(key))
            continue;

        uint32 const gx = key >> 16;
        uint32 const gy = key & 0xFFFF;
        if (!impl.MapPtr->IsGridCreated(GridCoord(gx, gy)))
        {
            impl.PendingTiles.erase(key);
            continue;
        }

        std::string const mmapFile = Acore::StringFormat("{}/mmaps/{:03}{:02}{:02}.mmtile",
            dataPath, impl.MapPtr->GetId(), gx, gy);
        FILE* file = fopen(mmapFile.c_str(), "rb");
        if (!file)
        {
            LOG_DEBUG("maps", "DynamicMMapTileBuilder: missing source tile {}, skipped", mmapFile);
            impl.PendingTiles.erase(key);
            continue;
        }

        MmapTileHeader header;
        bool const headerOk = fread(&header, sizeof(MmapTileHeader), 1, file) == 1 &&
            header.mmapMagic == MMAP_MAGIC && header.mmapVersion == MMAP_VERSION;
        fclose(file);
        if (!headerOk)
        {
            LOG_ERROR("maps", "DynamicMMapTileBuilder: bad source tile header in {}", mmapFile);
            impl.PendingTiles.erase(key);
            continue;
        }

        std::vector<GameObjectModel const*> models;
        impl.MapPtr->GetMapCollisionData().GetDynamicTree().getModelsInGrid(gx, gy, models);

        std::vector<ObjectSnapshot> objects;
        objects.reserve(models.size());
        for (GameObjectModel const* model : models)
        {
            if (!model || !model->IsIncludedInNavMesh() || !model->isEnabled() || model->IsTransport())
                continue;

            std::shared_ptr<VMAP::WorldModel> const& worldModel = model->GetWorldModel();
            if (!worldModel)
                continue;

            ObjectSnapshot object;
            object.Model = worldModel;
            object.Position = model->GetPosition();
            object.Orientation = model->GetOrientation();
            object.Scale = model->GetScale();
            object.IsWmo = model->IsMapObject();
            object.DisplayId = model->GetDisplayId();
            objects.push_back(std::move(object));
        }

        std::sort(objects.begin(), objects.end(), SnapshotLess);
        uint64_t const signature = SnapshotSignature(objects);
        auto lastItr = impl.LastSignature.find(key);
        if (lastItr != impl.LastSignature.end() && lastItr->second == signature)
        {
            impl.PendingTiles.erase(key);
            continue;
        }

        auto job = std::make_shared<Job>();
        job->Item.MapId = impl.MapPtr->GetId();
        job->Item.GridX = gx;
        job->Item.GridY = gy;
        job->Item.GenTileX = gy;
        job->Item.GenTileY = gx;
        job->Item.Revision = impl.TileRevision[key];
        job->Item.Signature = signature;
        job->Item.DataPath = dataPath;
        job->Item.RecastConfig = header.recastConfig;
        job->Item.NavParams = *navMesh->getParams();
        job->Item.Objects = std::move(objects);

        impl.InFlight[key] = job;
        impl.PendingTiles.erase(key);
        LOG_DEBUG("maps", "DynamicMMapTileBuilder: rebuilding map {} tile ({},{}) with {} model(s)",
            job->Item.MapId, gx, gy, job->Item.Objects.size());
        BuildWorker::Instance().Enqueue(std::move(job));
    }
}
