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

    // Drop sub-paths between near-identical points: a greedy splice can chain
    // breaches that send the route over the same ground twice (a visible
    // circle). Revisiting a point is never optimal, so cutting it is shorter
    // and still valid.
    void RemoveLoops(Movement::PointsArray& route, float tol = 1.0f, size_t minGap = 8)
    {
        Movement::PointsArray out;
        out.reserve(route.size());
        for (G3D::Vector3 const& p : route)
        {
            bool matched = false;
            if (out.size() > minGap)
            {
                for (size_t k = out.size() - minGap; ; --k)
                {
                    if ((out[k] - p).length() < tol)
                    {
                        out.resize(k + 1);
                        matched = true;
                        break;
                    }
                    if (k == 0)
                        break;
                }
            }
            if (!matched)
                out.push_back(p);
        }
        route = std::move(out);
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

    float Dist3(G3D::Vector3 const& a, G3D::Vector3 const& b)
    {
        return (a - b).length();
    }

    float RouteLen(Movement::PointsArray const& pts)
    {
        float len = 0.0f;
        for (size_t i = 1; i < pts.size(); ++i)
            len += Dist3(pts[i - 1], pts[i]);
        return len;
    }

    float SegmentLen(std::vector<G3D::Vector3> const& pts, size_t i0, size_t i1)
    {
        float len = 0.0f;
        for (size_t i = i0 + 1; i <= i1; ++i)
            len += Dist3(pts[i - 1], pts[i]);
        return len;
    }

    // A patch polyline oriented to the query and clipped to its span.
    struct ClippedPatch
    {
        G3D::Vector3 Near;
        std::vector<G3D::Vector3> Points;
        size_t I0 = 0;
        size_t I1 = 0;
    };

    bool ClipPatch(NavmeshOverlayPatch const& patch, G3D::Vector3 const& cur, G3D::Vector3 const& end,
        ClippedPatch& out)
    {
        G3D::Vector3 far{};
        bool reversed = false;
        if (!NavmeshOverlayMgr::Oriented(patch, cur, end, out.Near, far, reversed))
            return false;

        out.Points = patch.Points;
        if (reversed)
            std::reverse(out.Points.begin(), out.Points.end());
        out.I0 = ClosestIdx(out.Points, cur);
        out.I1 = ClosestIdx(out.Points, end);
        if (out.I0 > out.I1)
            std::swap(out.I0, out.I1);
        return !out.Points.empty();
    }

    // One greedy order over the bridging patches. At every step the route so far
    // plus the plain navmesh leg to the end is a complete candidate (shortest
    // kept), so splicing stops once the plain route is already the better finish.
    bool BuildRouteWith(G3D::Vector3 const& start, G3D::Vector3 const& end,
        std::vector<NavmeshOverlayPatch const*> const& patches,
        NavmeshOverlayMgr::LegFn const& legFn, Movement::PointsArray& route, float jointEps,
        bool costBased)
    {
        route.clear();
        G3D::Vector3 cur = start;
        std::set<NavmeshOverlayPatch const*> used;
        Movement::PointsArray best;
        bool haveBest = false;

        auto consider = [&]()
        {
            Movement::PointsArray leg;
            if (!legFn(cur, end, leg))
                return;
            Movement::PointsArray full = route;
            Append(full, leg, jointEps);
            RemoveLoops(full);
            if (full.size() >= 2 && (!haveBest || RouteLen(full) < RouteLen(best)))
            {
                best = std::move(full);
                haveBest = true;
            }
        };

        struct Candidate
        {
            NavmeshOverlayPatch const* Patch = nullptr;
            float Key = 0.0f;
            ClippedPatch Clipped;
        };

        bool done = false;
        while (!done)
        {
            consider();
            // Every further splice only appends points, so once the prefix alone is
            // longer than the best finished route, no candidate can improve it.
            if (haveBest && RouteLen(route) >= RouteLen(best))
                break;

            std::vector<Candidate> cands;
            for (NavmeshOverlayPatch const* patch : patches)
            {
                if (used.count(patch))
                    continue;

                Candidate cand;
                cand.Patch = patch;
                if (!ClipPatch(*patch, cur, end, cand.Clipped))
                    continue;
                cand.Key = costBased
                    ? Dist3(cur, cand.Clipped.Points[cand.Clipped.I0])
                        + SegmentLen(cand.Clipped.Points, cand.Clipped.I0, cand.Clipped.I1)
                        + Dist3(cand.Clipped.Points[cand.Clipped.I1], end)
                    : Dist3(cur, cand.Clipped.Near);
                cands.push_back(std::move(cand));
            }
            if (cands.empty())
                break;

            std::sort(cands.begin(), cands.end(),
                [](Candidate const& a, Candidate const& b) { return a.Key < b.Key; });

            bool spliced = false;
            for (Candidate const& cand : cands)
            {
                Movement::PointsArray seg(cand.Clipped.Points.begin() + cand.Clipped.I0,
                    cand.Clipped.Points.begin() + cand.Clipped.I1 + 1);
                if (seg.empty())
                    continue;

                Movement::PointsArray leg;
                if (!legFn(cur, seg.front(), leg))
                {
                    LOG_DEBUG("pathfinder.overlay", "  [{}] skip {} (unreachable from ({:.1f},{:.1f}))",
                        costBased ? "cost" : "near", cand.Patch->Entry, cur.x, cur.y);
                    continue;  // unreachable from here; try next, do not consume
                }

                used.insert(cand.Patch);
                LOG_DEBUG("pathfinder.overlay", "  [{}] splice {} near ({:.1f},{:.1f}) route {:.1f}",
                    costBased ? "cost" : "near", cand.Patch->Entry,
                    seg.front().x, seg.front().y, RouteLen(route));
                Append(route, leg, jointEps);
                Append(route, seg, jointEps);
                cur = seg.back();
                spliced = true;
                if (cand.Clipped.I1 < cand.Clipped.Points.size() - 1)
                    done = true;  // the query ends inside this patch's span
                break;
            }
            if (!spliced)
                break;
        }
        consider();

        if (!haveBest)
            return false;
        route = std::move(best);
        return route.size() >= 2;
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
            if (!(stream >> x) || !(stream >> sep) || sep != ',' ||
                !(stream >> y) || !(stream >> sep) || sep != ',' ||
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
        patch.Map = row[0].Get<uint16>();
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

    LOG_INFO("pathfinder.overlay", "Loaded {} navmesh overlay patches across {} maps", _patches.size(), _byMap.size());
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
    // Sides, not the straight-line crossing point: a legal route through a breach
    // curves (enter at the gap, walk inside, exit at the next gap), so the query's
    // straight line usually misses the breached span even when the breach is
    // exactly what the route needs. Illegitimate splices are rejected downstream:
    // a crossing no complete navmesh leg can reach never produces a route.
    return Side(patch, p1) != Side(patch, p2);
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
    // Try two greedy orders and keep the shorter complete route: nearest-anchor
    // can pick a breach off to the side of the query, while the estimated-path
    // order can chain breaches into a zig-zag on some layouts.
    Movement::PointsArray nearestRoute;
    Movement::PointsArray costRoute;
    bool const haveNearest = BuildRouteWith(start, end, patches, legFn, nearestRoute, jointEps, false);
    bool const haveCost = BuildRouteWith(start, end, patches, legFn, costRoute, jointEps, true);
    LOG_DEBUG("pathfinder.overlay", "  nearest have {} len {:.1f}; cost have {} len {:.1f}",
        haveNearest, haveNearest ? RouteLen(nearestRoute) : 0.0f,
        haveCost, haveCost ? RouteLen(costRoute) : 0.0f);

    if (!haveNearest && !haveCost)
    {
        route.clear();
        return false;
    }
    if (!haveNearest || (haveCost && RouteLen(costRoute) < RouteLen(nearestRoute)))
        route = std::move(costRoute);
    else
        route = std::move(nearestRoute);
    return route.size() >= 2;
}
