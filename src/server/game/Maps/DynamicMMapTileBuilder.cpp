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
#include <filesystem>
#include <list>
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

    uint64_t CombineHash(uint64_t seed, uint64_t value)
    {
        return seed ^ (value + 0x9e3779b97f4a7c15ULL + (seed << 6) + (seed >> 2));
    }

    uint64_t HashBytes(uint64_t hash, void const* data, size_t size)
    {
        unsigned char const* bytes = static_cast<unsigned char const*>(data);
        for (size_t i = 0; i < size; ++i)
        {
            hash ^= bytes[i];
            hash *= 1099511628211ULL;
        }
        return hash;
    }

    struct TileCacheKey
    {
        uint32 MapId = 0;
        uint32 GridX = 0;
        uint32 GridY = 0;
        uint64 ModelSignature = 0;
        uint64 SourceHash = 0;

        bool operator==(TileCacheKey const& other) const
        {
            return MapId == other.MapId && GridX == other.GridX && GridY == other.GridY &&
                ModelSignature == other.ModelSignature && SourceHash == other.SourceHash;
        }
    };

    uint64_t TileCacheKeyHashValue(TileCacheKey const& key)
    {
        uint64 hash = 1469598103934665603ULL;
        hash = HashBytes(hash, &key.MapId, sizeof(key.MapId));
        hash = HashBytes(hash, &key.GridX, sizeof(key.GridX));
        hash = HashBytes(hash, &key.GridY, sizeof(key.GridY));
        hash = HashBytes(hash, &key.ModelSignature, sizeof(key.ModelSignature));
        hash = HashBytes(hash, &key.SourceHash, sizeof(key.SourceHash));
        return hash;
    }

    struct TileCacheKeyHash
    {
        size_t operator()(TileCacheKey const& key) const noexcept
        {
            return size_t(TileCacheKeyHashValue(key));
        }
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
        TileCacheKey CacheKey;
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

    size_t MeshDataBytes(MMAP::MeshData const& data)
    {
        return size_t(data.solidVerts.size()) * sizeof(float) +
            size_t(data.solidTris.size()) * sizeof(int) +
            size_t(data.liquidVerts.size()) * sizeof(float) +
            size_t(data.liquidTris.size()) * sizeof(int) +
            size_t(data.liquidType.size()) * sizeof(uint8);
    }

    class StaticMeshCache
    {
    public:
        static StaticMeshCache& Instance()
        {
            static StaticMeshCache cache;
            return cache;
        }

        bool GetAndCopy(uint32 mapId, uint32 genTileX, uint32 genTileY, MMAP::MeshData& out)
        {
            uint64 const key = PackKey(mapId, genTileX, genTileY);
            std::shared_ptr<MMAP::MeshData const> data;
            {
                std::lock_guard<std::mutex> lock(_mutex);
                auto itr = _entries.find(key);
                if (itr == _entries.end())
                    return false;

                _lru.splice(_lru.begin(), _lru, itr->second.LruIt);
                data = itr->second.Data;
            }

            out = *data;
            return true;
        }

        void Store(uint32 mapId, uint32 genTileX, uint32 genTileY, MMAP::MeshData const& data)
        {
            auto copy = std::make_shared<MMAP::MeshData>();
            *copy = data;
            size_t const bytes = MeshDataBytes(*copy);
            if (!bytes || bytes > MAX_BYTES)
                return;

            uint64 const key = PackKey(mapId, genTileX, genTileY);
            std::lock_guard<std::mutex> lock(_mutex);
            if (_entries.count(key))
                return;

            _lru.push_front(key);
            _entries.emplace(key, Entry{ copy, bytes, _lru.begin() });
            _bytes += bytes;

            while (_bytes > MAX_BYTES && !_lru.empty())
            {
                uint64 const evictKey = _lru.back();
                auto itr = _entries.find(evictKey);
                if (itr != _entries.end())
                {
                    _bytes -= itr->second.Bytes;
                    _entries.erase(itr);
                }

                _lru.pop_back();
            }
        }

    private:
        struct Entry
        {
            std::shared_ptr<MMAP::MeshData const> Data;
            size_t Bytes = 0;
            std::list<uint64>::iterator LruIt;
        };

        static constexpr size_t MAX_BYTES = 128 * 1024 * 1024;

        static uint64 PackKey(uint32 mapId, uint32 genTileX, uint32 genTileY)
        {
            return (uint64(mapId) << 32) | (uint64(genTileX) << 16) | genTileY;
        }

        std::mutex _mutex;
        std::list<uint64> _lru;
        std::unordered_map<uint64, Entry> _entries;
        size_t _bytes = 0;
    };

    class DynamicTileCache
    {
    public:
        static DynamicTileCache& Instance()
        {
            static DynamicTileCache cache;
            return cache;
        }

        bool Lookup(TileCacheKey const& key, std::string const& dataPath, std::vector<unsigned char>& out)
        {
            {
                std::shared_ptr<std::vector<unsigned char> const> data;
                {
                    std::lock_guard<std::mutex> lock(_mutex);
                    auto itr = _entries.find(key);
                    if (itr != _entries.end())
                    {
                        _lru.splice(_lru.begin(), _lru, itr->second.LruIt);
                        data = itr->second.Data;
                    }
                }

                if (data)
                {
                    out.assign(data->begin(), data->end());
                    return true;
                }
            }

            if (!DiskCacheEnabled())
                return false;

            std::filesystem::path const path = DiskCachePath(key, dataPath);
            FILE* file = fopen(path.string().c_str(), "rb");
            if (!file)
                return false;

            if (fseek(file, 0, SEEK_END) != 0)
            {
                fclose(file);
                return false;
            }

            long const size = ftell(file);
            if (size < long(sizeof(dtMeshHeader)) || size > 64 * 1024 * 1024)
            {
                fclose(file);
                return false;
            }

            rewind(file);
            std::vector<unsigned char> data(static_cast<size_t>(size), 0);
            bool const readOk = fread(data.data(), 1, data.size(), file) == data.size();
            fclose(file);
            if (!readOk)
                return false;

            dtMeshHeader const* header = reinterpret_cast<dtMeshHeader const*>(data.data());
            if (header->magic != DT_NAVMESH_MAGIC || header->version != DT_NAVMESH_VERSION)
            {
                LOG_DEBUG("maps", "DynamicMMapTileBuilder: ignoring invalid disk cache tile {}", path.string());
                return false;
            }

            StoreMemory(key, data);
            out = std::move(data);
            LOG_DEBUG("maps", "DynamicMMapTileBuilder: disk cache hit map {} tile ({},{})",
                key.MapId, key.GridX, key.GridY);
            return true;
        }

        void Store(TileCacheKey const& key, std::vector<unsigned char> const& data, std::string const& dataPath)
        {
            if (data.size() < sizeof(dtMeshHeader))
                return;

            dtMeshHeader const* header = reinterpret_cast<dtMeshHeader const*>(data.data());
            if (header->magic != DT_NAVMESH_MAGIC || header->version != DT_NAVMESH_VERSION)
                return;

            StoreMemory(key, data);
            if (DiskCacheEnabled())
                StoreDisk(key, dataPath, data);
        }

    private:
        struct Entry
        {
            std::shared_ptr<std::vector<unsigned char> const> Data;
            size_t Bytes = 0;
            std::list<TileCacheKey>::iterator LruIt;
        };

        static constexpr size_t MAX_MEMORY_BYTES = 256 * 1024 * 1024;

        static bool DiskCacheEnabled()
        {
            return sWorld && sWorld->getBoolConfig(CONFIG_PATHFINDER_DYNAMIC_NAVMESH_DISK_CACHE);
        }

        static std::filesystem::path DiskCachePath(TileCacheKey const& key, std::string const& dataPath)
        {
            std::filesystem::path base = dataPath.empty() ? std::filesystem::path(".") : std::filesystem::path(dataPath);
            return base / "mmaps" / "dynamic_cache" / Acore::StringFormat("{:03}", key.MapId) /
                Acore::StringFormat("{:02}{:02}_{:016x}.mmtile", key.GridX, key.GridY, TileCacheKeyHashValue(key));
        }

        void StoreMemory(TileCacheKey const& key, std::vector<unsigned char> const& data)
        {
            size_t const bytes = data.size();
            if (!bytes || bytes > MAX_MEMORY_BYTES)
                return;

            std::shared_ptr<std::vector<unsigned char> const> copy =
                std::make_shared<std::vector<unsigned char>>(data);

            std::lock_guard<std::mutex> lock(_mutex);
            if (_entries.count(key))
                return;

            _lru.push_front(key);
            _entries.emplace(key, Entry{ copy, bytes, _lru.begin() });
            _bytes += bytes;

            while (_bytes > MAX_MEMORY_BYTES && !_lru.empty())
            {
                TileCacheKey const evictKey = _lru.back();
                auto itr = _entries.find(evictKey);
                if (itr != _entries.end())
                {
                    _bytes -= itr->second.Bytes;
                    _entries.erase(itr);
                }

                _lru.pop_back();
            }
        }

        static void StoreDisk(TileCacheKey const& key, std::string const& dataPath, std::vector<unsigned char> const& data)
        {
            static std::atomic<uint64> tempCounter{0};
            std::filesystem::path const path = DiskCachePath(key, dataPath);
            std::error_code ec;
            std::filesystem::create_directories(path.parent_path(), ec);
            if (ec)
            {
                LOG_DEBUG("maps", "DynamicMMapTileBuilder: could not create disk cache dir {}: {}",
                    path.parent_path().string(), ec.message());
                return;
            }

            std::string const tempPath = path.string() + ".tmp." + std::to_string(tempCounter.fetch_add(1));
            FILE* file = fopen(tempPath.c_str(), "wb");
            if (!file)
                return;

            bool const ok = fwrite(data.data(), 1, data.size(), file) == data.size();
            fclose(file);
            if (!ok)
            {
                remove(tempPath.c_str());
                return;
            }

            if (rename(tempPath.c_str(), path.string().c_str()) != 0)
            {
                remove(path.string().c_str());
                if (rename(tempPath.c_str(), path.string().c_str()) != 0)
                    remove(tempPath.c_str());
            }
        }

        std::mutex _mutex;
        std::list<TileCacheKey> _lru;
        std::unordered_map<TileCacheKey, Entry, TileCacheKeyHash> _entries;
        size_t _bytes = 0;
    };

    bool ReadSourceTileHeaderAndHash(std::string const& path, MmapTileHeader& header, uint64& hash)
    {
        FILE* file = fopen(path.c_str(), "rb");
        if (!file)
            return false;

        unsigned char buffer[8192];
        bool haveHeader = false;
        hash = 1469598103934665603ULL;
        while (true)
        {
            size_t const count = fread(buffer, 1, sizeof(buffer), file);
            if (!count)
                break;

            if (!haveHeader && count >= sizeof(MmapTileHeader))
            {
                std::memcpy(&header, buffer, sizeof(MmapTileHeader));
                haveHeader = true;
            }

            hash = HashBytes(hash, buffer, count);
        }

        fclose(file);
        return haveHeader && header.mmapMagic == MMAP_MAGIC && header.mmapVersion == MMAP_VERSION;
    }

    JobResult BuildJob(WorkItem const& item)
    {
        JobResult result;
        auto const start = std::chrono::steady_clock::now();

        MMAP::MeshData meshData;
        bool staticCacheHit = StaticMeshCache::Instance().GetAndCopy(item.MapId, item.GenTileX, item.GenTileY, meshData);
        if (!staticCacheHit)
        {
            MMAP::TerrainBuilder terrain(item.DataPath, false, {});
            terrain.loadMap(item.MapId, item.GenTileX, item.GenTileY, meshData);
            terrain.loadVMap(item.MapId, item.GenTileY, item.GenTileX, meshData, false);
            StaticMeshCache::Instance().Store(item.MapId, item.GenTileX, item.GenTileY, meshData);
        }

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
        LOG_DEBUG("maps", "DynamicMMapTileBuilder: built map {} tile ({},{}) in {} ms ({} model(s), {} solid tris, static cache {})",
            item.MapId, item.GridX, item.GridY, elapsedMs, item.Objects.size(),
            meshData.solidTris.size() / 3, staticCacheHit ? "hit" : "miss");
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

        dtMeshHeader const* rebuiltTileHeader = reinterpret_cast<dtMeshHeader const*>(result.Data.data());
        if (rebuiltTileHeader->magic != DT_NAVMESH_MAGIC || rebuiltTileHeader->version != DT_NAVMESH_VERSION)
            return false;

        dtTileRef oldRef = navMesh->getTileRefAt(rebuiltTileHeader->x, rebuiltTileHeader->y, 0);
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
            {
                LOG_DEBUG("maps", "DynamicMMapTileBuilder: build failed map {} tile ({},{})",
                    job->Item.MapId, job->Item.GridX, job->Item.GridY);
            }
            else
            {
                DynamicTileCache::Instance().Store(job->Item.CacheKey, job->Result.Data, job->Item.DataPath);
                if (impl.ApplyTile(job->Item, job->Result))
                    impl.LastSignature[key] = job->Item.Signature;
            }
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
        if (!std::filesystem::exists(mmapFile))
        {
            LOG_DEBUG("maps", "DynamicMMapTileBuilder: missing source tile {}, skipped", mmapFile);
            impl.PendingTiles.erase(key);
            continue;
        }

        MmapTileHeader header;
        uint64 sourceHash = 0;
        if (!ReadSourceTileHeaderAndHash(mmapFile, header, sourceHash))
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

        WorkItem item;
        item.MapId = impl.MapPtr->GetId();
        item.GridX = gx;
        item.GridY = gy;
        item.GenTileX = gy;
        item.GenTileY = gx;
        item.Revision = impl.TileRevision[key];
        item.Signature = signature;
        item.CacheKey = TileCacheKey{ item.MapId, gx, gy, signature, sourceHash };
        item.DataPath = dataPath;
        item.RecastConfig = header.recastConfig;
        item.NavParams = *navMesh->getParams();
        item.Objects = std::move(objects);

        std::vector<unsigned char> cachedData;
        if (DynamicTileCache::Instance().Lookup(item.CacheKey, dataPath, cachedData))
        {
            JobResult cachedResult;
            cachedResult.Success = true;
            cachedResult.Data = std::move(cachedData);
            LOG_DEBUG("maps", "DynamicMMapTileBuilder: memory/disk cache hit map {} tile ({},{})",
                item.MapId, gx, gy);
            if (impl.ApplyTile(item, cachedResult))
                impl.LastSignature[key] = signature;

            impl.PendingTiles.erase(key);
            continue;
        }

        auto job = std::make_shared<Job>();
        job->Item = std::move(item);
        impl.InFlight[key] = job;
        impl.PendingTiles.erase(key);
        LOG_DEBUG("maps", "DynamicMMapTileBuilder: rebuilding map {} tile ({},{}) with {} model(s)",
            job->Item.MapId, gx, gy, job->Item.Objects.size());
        BuildWorker::Instance().Enqueue(std::move(job));
    }
}
