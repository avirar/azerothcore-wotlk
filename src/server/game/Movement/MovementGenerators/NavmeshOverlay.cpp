/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation; either version 2 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include "NavmeshOverlay.h"

#include "DatabaseEnv.h"
#include "Log.h"
#include "QueryResult.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>
#include <string>
#include <utility>

namespace
{
    float HorizontalDist(G3D::Vector3 const& a, G3D::Vector3 const& b)
    {
        float const dx = a.x - b.x;
        float const dy = a.y - b.y;
        return std::sqrt(dx * dx + dy * dy);
    }

    template <typename Range>
    void Append(Movement::PointsArray& route, Range const& points, float jointEps)
    {
        for (G3D::Vector3 const& p : points)
        {
            if (!route.empty() && (route.back() - p).length() < jointEps)
                continue;
            route.push_back(p);
        }
    }

    // Signed distance along the wall line where segment p1->p2 crosses it; false when
    // the segment never crosses the line (same side, or exactly on it). The line is
    // infinite, so callers pair this with the HalfLen span check.
    bool CrossAlongWall(NavmeshOverlayPatch const& patch, G3D::Vector3 const& p1, G3D::Vector3 const& p2,
        float& outDistance)
    {
        // Wall line direction: perpendicular to the crossing direction.
        float const nx = -patch.CrossDir.y;
        float const ny = patch.CrossDir.x;
        float const d1 = (p1.x - patch.Wall.x) * nx + (p1.y - patch.Wall.y) * ny;
        float const d2 = (p2.x - patch.Wall.x) * nx + (p2.y - patch.Wall.y) * ny;
        float const s1 = (p1.x - patch.Wall.x) * patch.CrossDir.x + (p1.y - patch.Wall.y) * patch.CrossDir.y;
        float const s2 = (p2.x - patch.Wall.x) * patch.CrossDir.x + (p2.y - patch.Wall.y) * patch.CrossDir.y;
        if ((s1 > 0.0f) == (s2 > 0.0f))
            return false;

        float const f = s1 / (s1 - s2);
        outDistance = d1 + (d2 - d1) * f;
        return true;
    }

    size_t ClosestIdx(std::vector<G3D::Vector3> const& pts, G3D::Vector3 const& p)
    {
        size_t best = 0;
        float bestDist = -1.0f;
        for (size_t i = 0; i < pts.size(); ++i)
        {
            float const d = HorizontalDist(pts[i], p);
            if (bestDist < 0.0f || d < bestDist)
            {
                bestDist = d;
                best = i;
            }
        }

        return best;
    }

    // "x,y,z;x,y,z;..." -> polyline.
    bool ParsePoints(std::string const& text, std::vector<G3D::Vector3>& out)
    {
        out.clear();
        size_t start = 0;
        while (start < text.size())
        {
            size_t const end = text.find(';', start);
            std::string const item = text.substr(start,
                (end == std::string::npos ? end : end) - start);
            std::istringstream stream(item);
            float x = 0.0f;
            float y = 0.0f;
            float z = 0.0f;
            char sep = 0;
            if (!(stream >> x) || (stream >> sep) || sep != ',' ||
                !(stream >> y) || (stream >> sep) || sep != ',' ||
                !(stream >> z))
                return false;

            out.emplace_back(x, y, z);
            if (end == std::string::npos)
                break;
            start = end + 1;
        }

        return !out.empty();
    }
}  // namespace

NavmeshOverlayMgr* NavmeshOverlayMgr::instance()
{
    static NavmeshOverlayMgr mgr;
    return &mgr;
}

void NavmeshOverlayMgr::Load()
{
    _patches.clear();
    _byMap.clear();

    WorldDatabasePreparedStatement* stmt = WorldDatabase.GetPreparedStatement(WORLD_SEL_NAVMESH_OVERLAY_PATCH);
    PreparedQueryResult result = WorldDatabase.Query(stmt);
    if (!result || result->GetRowCount() == 0)
        return;

    do
    {
        Field* row = result->Fetch();
        NavmeshOverlayPatch patch;
        patch.Map = row[0].Get<uint32>();
        patch.Entry = row[1].Get<uint32>();
        std::string const state = row[2].Get<std::string>();
        patch.State = state == "destroyed" ? NavmeshOverlayState::Destroyed : NavmeshOverlayState::Damaged;
        patch.Wall = G3D::Vector3(row[4].Get<float>(), row[5].Get<float>(), row[6].Get<float>());
        patch.CrossDir = G3D::Vector3(row[7].Get<float>(), row[8].Get<float>(), 0.0f);
        patch.HalfLen = row[9].Get<float>();
        patch.AnchorA = G3D::Vector3(row[10].Get<float>(), row[11].Get<float>(), row[12].Get<float>());
        patch.AnchorB = G3D::Vector3(row[13].Get<float>(), row[14].Get<float>(), row[15].Get<float>());
        if (!ParsePoints(row[16].Get<std::string>(), patch.Points))
        {
            LOG_ERROR("pathfinder.overlay", "navmesh_overlay_patch row (map {}, entry {}) has an unreadable points column",
                patch.Map, patch.Entry);
            continue;
        }

        _patches.push_back(std::move(patch));
    } while (result->NextRow());

    for (size_t i = 0; i < _patches.size(); ++i)
        _byMap[_patches[i].Map].push_back(&_patches[i]);
}

std::vector<NavmeshOverlayPatch const*> NavmeshOverlayMgr::PatchesForMap(uint32 mapId) const
{
    auto const itr = _byMap.find(mapId);
    return itr == _byMap.end() ? std::vector<NavmeshOverlayPatch const*>{} : itr->second;
}

int NavmeshOverlayMgr::Side(NavmeshOverlayPatch const& patch, G3D::Vector3 const& p)
{
    float const dot = (p.x - patch.Wall.x) * patch.CrossDir.x + (p.y - patch.Wall.y) * patch.CrossDir.y;
    return dot >= 0.0f ? 1 : -1;
}

bool NavmeshOverlayMgr::Bridges(NavmeshOverlayPatch const& patch, G3D::Vector3 const& p1,
    G3D::Vector3 const& p2)
{
    float t = 0.0f;
    return CrossAlongWall(patch, p1, p2, t) && std::fabs(t) <= patch.HalfLen;
}

bool NavmeshOverlayMgr::Oriented(NavmeshOverlayPatch const& patch, G3D::Vector3 const& p1,
    G3D::Vector3 const& p2, G3D::Vector3& near, G3D::Vector3& far, bool& reversed)
{
    if (!Bridges(patch, p1, p2))
        return false;

    int const s1 = Side(patch, p1);
    int const s2 = Side(patch, p2);
    if (s1 == s2)
        return false;

    near = patch.AnchorA;
    far = patch.AnchorB;
    reversed = s1 < 0;
    return true;
}

bool NavmeshOverlayMgr::CategoryForState(uint32 wgState, NavmeshOverlayState& out)
{
    if (wgState == 0)  // BATTLEFIELD_WG_OBJECTSTATE_NONE: unspawned, blocks like intact
        return false;

    // Faction offsets keep the modulo intact: intact = 1 mod 3, damaged = 2 mod 3,
    // destroyed = 0 mod 3 (see WintergraspGameObjectState).
    switch (wgState % 3)
    {
        case 2:
            out = NavmeshOverlayState::Damaged;
            return true;
        case 0:
            out = NavmeshOverlayState::Destroyed;
            return true;
        default:
            return false;
    }
}

bool NavmeshOverlayMgr::BuildRoute(G3D::Vector3 const& start, G3D::Vector3 const& end,
    std::vector<NavmeshOverlayPatch const*> const& patches, LegFn const& legFn,
    Movement::PointsArray& route, float jointEps)
{
    route.clear();
    G3D::Vector3 cur = start;
    std::set<NavmeshOverlayPatch const*> used;

    while (true)
    {
        NavmeshOverlayPatch const* best = nullptr;
        G3D::Vector3 bestNear{};
        bool bestReversed = false;
        for (NavmeshOverlayPatch const* patch : patches)
        {
            if (used.count(patch))
                continue;

            G3D::Vector3 near{};
            G3D::Vector3 far{};
            bool reversed = false;
            if (!Oriented(*patch, cur, end, near, far, reversed))
                continue;

            if (!best || HorizontalDist(cur, near) < HorizontalDist(cur, bestNear))
            {
                best = patch;
                bestNear = near;
                bestReversed = reversed;
            }
        }

        if (!best || best->Points.empty())
            break;

        std::vector<G3D::Vector3> pts = best->Points;
        if (bestReversed)
            std::reverse(pts.begin(), pts.end());

        // Clip to the query span so endpoints inside the anchors do not backtrack.
        size_t i0 = ClosestIdx(pts, cur);
        size_t i1 = ClosestIdx(pts, end);
        if (i0 > i1)
            std::swap(i0, i1);
        Movement::PointsArray seg(pts.begin() + i0, pts.begin() + i1 + 1);

        Movement::PointsArray leg;
        if (!legFn(cur, seg.front(), leg))
            break;

        used.insert(best);
        Append(route, leg, jointEps);
        Append(route, seg, jointEps);
        cur = seg.back();
        if (i1 < pts.size() - 1)
            break;  // the query ends inside this patch's span
    }

    Movement::PointsArray lastLeg;
    if (legFn(cur, end, lastLeg))
        Append(route, lastLeg, jointEps);

    return route.size() >= 2;
}
