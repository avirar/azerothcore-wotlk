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

#ifndef _NAV_MESH_OVERLAY_H
#define _NAV_MESH_OVERLAY_H

#include "MoveSplineInitArgs.h"
#include <G3D/Vector3.h>

#include <functional>
#include <unordered_map>
#include <vector>

// Which per-state patch set a structure's live state enables. Intact structures
// get no patch: they block like the static bake.
enum class NavmeshOverlayState : uint8
{
    Damaged = 0,
    Destroyed = 1,
};

// One validated crossing over a breached fortress structure, per structure state.
// Baked offline from the client's own per-state collision models; see acore-data
// scripts/wg_navmesh_overlay_baker.py and the navmesh_overlay_patch table.
struct NavmeshOverlayPatch
{
    uint32 Map;
    uint32 Entry;
    NavmeshOverlayState State;
    G3D::Vector3 Wall;
    G3D::Vector3 CrossDir;   // unit vector in the XY plane; Z is unused
    float HalfLen;           // nominal wall half-span; informational (bridging uses sides)
    G3D::Vector3 AnchorA;
    G3D::Vector3 AnchorB;
    std::vector<G3D::Vector3> Points;   // validated walkable polyline, anchor_a -> anchor_b
};

// Query-time overlay on the baked navmesh: a small patch list of crossing routes
// over breached spans, spliced into a route at query time. The baked navmesh is
// never cloned or mutated, so memory stays flat and consumers stay agnostic.
// Prior-art credit: runtime dynamic-object navmesh rebuilding is implemented in
// TrinityCore master's DynamicMMapTileBuilder (Shauren, 6a767c3bd6; Macsimka,
// 5f0491c8d3; GPLv2). This query-time overlay is an independent AzerothCore
// design; no TrinityCore code is used.
class NavmeshOverlayMgr
{
    public:
        static NavmeshOverlayMgr* instance();

        // Loads the navmesh_overlay_patch rows; caller gates on the config switch.
        void Load();

        [[nodiscard]] std::vector<NavmeshOverlayPatch const*> PatchesForMap(uint32 mapId) const;

        // Pure geometry, unit-testable. Side returns +1 / -1 for which side of the
        // wall line the point lies on. Bridges is true when the segment endpoints
        // lie on opposite sides of the wall line: a legal route through a breach
        // curves, so the query's straight line usually misses the breached span
        // even when the breach is what the route needs. Oriented flips the patch
        // polyline so `near` is on p1's side and `far` on p2's.
        [[nodiscard]] static int Side(NavmeshOverlayPatch const& patch, G3D::Vector3 const& p);
        [[nodiscard]] static bool Bridges(NavmeshOverlayPatch const& patch, G3D::Vector3 const& p1,
            G3D::Vector3 const& p2);
        [[nodiscard]] static bool Oriented(NavmeshOverlayPatch const& patch, G3D::Vector3 const& p1,
            G3D::Vector3 const& p2, G3D::Vector3& near, G3D::Vector3& far, bool& reversed);

        // A leg is a plain navmesh query between two points; false = no leg possible.
        using LegFn = std::function<bool(G3D::Vector3 const& from, G3D::Vector3 const& to,
            Movement::PointsArray& out)>;

        // Splices active patches that bridge the query. Two greedy orders are
        // tried (nearest anchor, shortest estimated path) and the shorter complete
        // route wins, so a side breach cannot force a detour. An unreachable
        // approach tries the next candidate without consuming it (it may become
        // reachable once another breach moves the current point). After each
        // splice the plain navmesh route from the current point to the end is also
        // considered, so splicing stops once that is the better finish; loops the
        // greedy chain leaves are cut. False when no complete route was built (the
        // caller keeps the plain navmesh route).
        static bool BuildRoute(G3D::Vector3 const& start, G3D::Vector3 const& end,
            std::vector<NavmeshOverlayPatch const*> const& patches, LegFn const& legFn,
            Movement::PointsArray& route, float jointEps = 0.75f);

        // Maps a live WintergraspGameObjectState onto the patch category it enables;
        // false for intact or unspawned (NONE). Faction offsets keep the modulo:
        // intact = 1 mod 3, damaged = 2 mod 3, destroyed = 0 mod 3 (state != NONE).
        [[nodiscard]] static bool CategoryForState(uint32 wgState, NavmeshOverlayState& out);

    private:
        NavmeshOverlayMgr() = default;

        std::vector<NavmeshOverlayPatch> _patches;
        std::unordered_map<uint32, std::vector<NavmeshOverlayPatch const*>> _byMap;
};

#endif  // _NAV_MESH_OVERLAY_H
