/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include "PathGenerator.h"
#include "BattlefieldMgr.h"
#include "BattlefieldWG.h"
#include "Creature.h"
#include "DetourCommon.h"
#include "GameObjectModel.h"
#include "Geometry.h"
#include "Log.h"
#include "MMapMgr.h"
#include "Map.h"
#include "Metric.h"
#include "NavmeshOverlay.h"
#include "ObjectMgr.h"
#include "Player.h"
#include "Timer.h"
#include "Transport.h"
#include "TransportNavMesh.h"
#include "World.h"
#include "WorldSession.h"

#include <algorithm>
#include <cstring>

// Blades Edge Arena Ropes normalization
namespace
{
    // Navmesh overlay patches and validated crossings compare route lengths; one helper
    // for both so the comparison cannot drift.
    float PolylineLength(Movement::PointsArray const& pts)
    {
        float len = 0.0f;
        for (size_t i = 1; i < pts.size(); ++i)
            len += (pts[i] - pts[i - 1]).length();
        return len;
    }

    constexpr float BLADE_EDGE_ROPE_SNAP_DIST = 1.5f;
    constexpr float BLADE_EDGE_ROPE_SNAP_DIST2 = BLADE_EDGE_ROPE_SNAP_DIST * BLADE_EDGE_ROPE_SNAP_DIST;

    struct BladeEdgeArenaRope
    {
        G3D::Vector3 Start;
        G3D::Vector3 End;
        float Sag;
    };

    static const std::array<BladeEdgeArenaRope, 2> BladeEdgeArenaRopes =
    {{
        {
            {6243.1523f, 267.53094f, 10.929295f},
            {6245.9717f, 271.29346f, 10.879172f},
            0.43f
        },
        {
            {6234.3213f, 256.29733f, 11.002348f},
            {6231.3247f, 252.58781f, 10.976968f},
            0.46f
        }
    }};

    bool IsOutsideExpandedXYBounds(G3D::Vector3 const& point, BladeEdgeArenaRope const& rope)
    {
        float const minX = std::min(rope.Start.x, rope.End.x) - BLADE_EDGE_ROPE_SNAP_DIST;
        float const maxX = std::max(rope.Start.x, rope.End.x) + BLADE_EDGE_ROPE_SNAP_DIST;
        float const minY = std::min(rope.Start.y, rope.End.y) - BLADE_EDGE_ROPE_SNAP_DIST;
        float const maxY = std::max(rope.Start.y, rope.End.y) + BLADE_EDGE_ROPE_SNAP_DIST;

        return point.x < minX || point.x > maxX || point.y < minY || point.y > maxY;
    }

    bool GetClosestPointOnBladeEdgeArenaRope(G3D::Vector3 const& point, BladeEdgeArenaRope const& rope, G3D::Vector3& closestPoint)
    {
        G3D::Vector3 const ropeVector = rope.End - rope.Start;

        float const ropeLength2XY = ropeVector.x * ropeVector.x + ropeVector.y * ropeVector.y;
        if (ropeLength2XY < 0.00001f)
            return false;

        G3D::Vector3 const pointVector = point - rope.Start;

        float t = (pointVector.x * ropeVector.x + pointVector.y * ropeVector.y) / ropeLength2XY;
        t = std::clamp(t, 0.0f, 1.0f);

        float const closestX = rope.Start.x + ropeVector.x * t;
        float const closestY = rope.Start.y + ropeVector.y * t;

        float const dx = point.x - closestX;
        float const dy = point.y - closestY;

        // If the point is already too far in XY, it cannot be within the 3D snap radius.
        if (dx * dx + dy * dy >= BLADE_EDGE_ROPE_SNAP_DIST2)
            return false;

        float const linearZ = rope.Start.z + (rope.End.z - rope.Start.z) * t;
        float const sagZ = rope.Sag * std::sin(M_PI * t);

        closestPoint = { closestX, closestY, linearZ - sagZ };
        return true;
    }

    bool TrySnapToBladeEdgeArenaRope(G3D::Vector3& point)
    {
        bool snapped = false;
        float bestDist2 = BLADE_EDGE_ROPE_SNAP_DIST2;
        G3D::Vector3 bestPoint;

        for (BladeEdgeArenaRope const& rope : BladeEdgeArenaRopes)
        {
            if (IsOutsideExpandedXYBounds(point, rope))
                continue;

            G3D::Vector3 closestPoint;
            if (!GetClosestPointOnBladeEdgeArenaRope(point, rope, closestPoint))
                continue;

            float const dist2 = (point - closestPoint).squaredLength();
            if (dist2 < bestDist2)
            {
                bestDist2 = dist2;
                bestPoint = closestPoint;
                snapped = true;
            }
        }

        if (snapped)
            point = bestPoint;

        return snapped;
    }

    // Dynamic-collision crossing fallback (Pathfinder.DynamicCrossing): sampling geometry used
    // to validate a straight-line route over ground that only dynamic game object collision
    // provides (runtime-deployed bridges, trapdoors, ramps the baked navmesh never saw).
    constexpr float DYNAMIC_CROSSING_STEP = 0.5f;        // horizontal sample spacing, yards
    constexpr float DYNAMIC_CROSSING_PROBE_DIST = 6.0f;  // ground probe reach below its start, yards
    // The game client lifts its capsule over a ledge up to its step-up height (~2 yd) and walks
    // slopes below ~50-80 deg, so a breached wall's rubble - a mound whose edge is exactly such a
    // ledge - is walkable. Rising is bounded by the step-up height; falling is easier, so it gets
    // a slightly larger bound.
    constexpr float DYNAMIC_CROSSING_MAX_STEP_UP = 2.0f;   // largest ground rise between samples, yards
    constexpr float DYNAMIC_CROSSING_MAX_STEP_DOWN = 2.5f; // largest ground fall between samples, yards
    // Obstacle ray at the step-up height: it catches geometry taller than the unit can lift over
    // (a wall); at half-body height it would clip step-over rubble and false-reject a walkable mound.
    constexpr float DYNAMIC_CROSSING_OBSTACLE_RAY_HEIGHT = DYNAMIC_CROSSING_MAX_STEP_UP;
    constexpr float DYNAMIC_CROSSING_REFINE_STEP = 0.05f; // smallest endpoint |Δz| considered for subdivision, yards
    constexpr float DYNAMIC_CROSSING_REFINE_EPS = 0.03f;  // chord-vs-surface deviation needing subdivision, yards
    constexpr float DYNAMIC_CROSSING_REFINE_MAX_DEV = 1.0f; // chord deviation bound for inserting a midpoint
    constexpr uint32 DYNAMIC_CROSSING_REFINE_PASSES = 2;  // bisection passes over subdivided segments
    constexpr float DYNAMIC_CROSSING_DETOUR_FACTOR = 1.1f; // also validate the straight line when the routed path exceeds this multiple of the direct distance

    // Max lift (yards) toward the dynamic GO support surface when forced-destination munging
    // keeps baked navmesh points that ended up below a runtime platform.
    constexpr float FORCEDEST_SUPPORT_CLAMP_RANGE = 3.0f;

    // gameobject_template.type values HandleDynamicObstacles treats as solid structural
    // obstacles: 0 = DOOR (a closed gate/door keeps its collision phase; an opened one is
    // phase-0 transparent via GameObject::EnableCollision and the owner's state-based
    // GetPhaseMask, so only closed doors block), 33 = DESTRUCTIBLE_BUILDING (Wintergrasp
    // walls/towers/gates/doors). Known non-structural types fail open (walk-through =
    // pre-feature behavior): decorative/objective GOs (banners, chests, auras, traps,
    // goober flags...) are where units must stand or capture - blocking on them stranded
    // bots in hot reject loops (observed in Alterac Valley). A hit whose template cannot
    // be resolved fails closed: an unclassifiable obstacle stays an obstacle.
    constexpr uint32 OBSTACLE_BLOCKING_TYPE_DOOR = 0;
    constexpr uint32 OBSTACLE_BLOCKING_TYPE_DESTRUCTIBLE = 33;
    constexpr uint32 OBSTACLE_LOG_THROTTLE_MS = 5000;
    // Avoidance retries exclude one navmesh polygon at a time around the blocking model
    // before falling back to truncate/reject. Bounded so a large or unreachable blocker
    // cannot turn one path query into unbounded A* retries.
    constexpr uint32 MAX_OBSTACLE_AVOIDANCE_POLYS = 12;
}

 ////////////////// PathGenerator //////////////////
PathGenerator::PathGenerator(WorldObject const* owner) :
    _polyLength(0), _type(PATHFIND_BLANK), _pathTypeBeforeForceDest(0),
    _useStraightPath(false), _forceDestination(false),
    _slopeCheck(false), _pointPathLimit(MAX_POINT_PATH_LENGTH), _useRaycast(false),
    _obstacleLogTime(0), _obstacleFilteredLogTime(0),
    _endPosition(G3D::Vector3::zero()), _source(owner), _navMesh(nullptr),
    _navMeshQuery(nullptr)
{
    memset(_pathPolyRefs, 0, sizeof(_pathPolyRefs));

    //if (sDisableMgr->IsPathfindingEnabled(_sourceUnit->FindMap()))
    {
        _navMesh = _source->GetMap()->GetMapCollisionData().GetMMapData().GetNavMesh();
        _navMeshQuery = _source->GetMap()->GetMapCollisionData().GetMMapData().GetNavMeshQuery();
    }

    CreateFilter();
}

PathGenerator::~PathGenerator()
{
}

bool PathGenerator::CalculatePath(float destX, float destY, float destZ, bool forceDest)
{
    float x, y, z;
    _source->GetPosition(x, y, z);

    return CalculatePath(x, y, z, destX, destY, destZ, forceDest);
}

bool PathGenerator::CalculatePath(float x, float y, float z, float destX, float destY, float destZ, bool forceDest)
{
    if (!Acore::IsValidMapCoord(destX, destY, destZ) || !Acore::IsValidMapCoord(x, y, z))
        return false;

    METRIC_DETAILED_EVENT("mmap_events", "CalculatePath", "");

    G3D::Vector3 dest(destX, destY, destZ);
    SetEndPosition(dest);

    G3D::Vector3 start(x, y, z);
    SetStartPosition(start);

    _forceDestination = forceDest;
    _pathTypeBeforeForceDest = 0;

    if (sWorld->getBoolConfig(CONFIG_PATHFINDER_TRANSPORT_NAVMESH) && !_useRaycast)
    {
        if (Transport* transport = _source->GetTransport())
        {
            if (TryTransportPath(transport, start, dest))
                return true;
        }
    }

    // make sure navMesh works - we can run on map w/o mmap
    // check if the start and end point have a .mmtile loaded (can we pass via not loaded tile on the way?)
    Unit const* _sourceUnit = _source->ToUnit();
    if (!_navMesh || !_navMeshQuery || (_sourceUnit && _sourceUnit->HasUnitState(UNIT_STATE_IGNORE_PATHFINDING)) ||
        !HaveTile(start) || !HaveTile(dest))
    {
        BuildShortcut();
        _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH);
        return true;
    }

    UpdateFilter();
    _filter.ClearBlockedPolys();

    BuildPolyPath(start, dest);

    // Forced-destination finalization (the pet master-follow "cheat") can overwrite the
    // navmesh result flags with NORMAL|NOT_USING_PATH. The hooks below must judge the
    // navmesh result: use the preserved pre-munge flags when finalization munged.
    uint32 polyType = _pathTypeBeforeForceDest ? _pathTypeBeforeForceDest : _type;

    // The baked navmesh never saw the breached spans of Wintergrasp either: per-state
    // overlay patches bridge damaged/destroyed walls and doors so a complete route exists
    // across a breach instead of a truncated one. Splice only when an active patch really
    // bridges the query; the gates below then judge the resulting route.
    if (sWorld->getBoolConfig(CONFIG_PATHFINDER_NAVMESH_OVERLAY) && !_useRaycast)
        TryNavmeshOverlay(start, dest, polyType);

    // The navmesh never saw runtime-deployed geometry either: a routed path may cross intact
    // gates, walls or towers whose collision only dynamic game object models provide.
    bool obstacleBlocked = false;
    uint32 const obstacleMode = sWorld->getIntConfig(CONFIG_PATHFINDER_DYNAMIC_OBSTACLES);
    if (obstacleMode && !_useRaycast && (polyType & (PATHFIND_NORMAL | PATHFIND_INCOMPLETE)) &&
        !(polyType & PATHFIND_NOT_USING_PATH) &&
        !(_sourceUnit && _sourceUnit->HasUnitMovementFlag(MOVEMENTFLAG_FLYING)))
    {
        obstacleBlocked = HandleDynamicObstacles(obstacleMode);
    }

    // The baked navmesh never saw runtime-deployed geometry (bridges/trapdoors that are game
    // objects): when no poly route exists, the straight line may still be walkable on dynamic
    // collision - the state/phase-gated GameObjectModels that already gate LOS and floor checks.
    // FARFROMPOLY_START is deliberately not an exclusion: on a runtime platform the baked
    // navmesh has no poly near the unit and FindNearestPoly can snap to geometry far below
    // (e.g. the lakebed under a bridge). The crossing probes from the unit's real position,
    // so it validates the platform route exactly in that case instead of passing the garbage
    // snap route on to be followed straight down through the deck.
    if (!obstacleBlocked && sWorld->getIntConfig(CONFIG_PATHFINDER_DYNAMIC_CROSSING) && !_useRaycast &&
        (polyType & (PATHFIND_NOPATH | PATHFIND_INCOMPLETE)))
    {
        TryDynamicCrossing(start, _endPosition);
    }

    // A complete navmesh route can still detour far past the straight line - e.g. climbing a
    // Wintergrasp keep-tower ramp over an intact wall-top instead of taking a breached gap in the
    // wall. The straight line is the shortest possible route, so when the routed path is longer
    // than DYNAMIC_CROSSING_DETOUR_FACTOR x the direct distance, validate the line as well and keep
    // it only if it is genuinely shorter. TryDynamicCrossing leaves the route untouched on reject,
    // so the navmesh path stands unless the crossing both validates and wins.
    if (!obstacleBlocked && sWorld->getIntConfig(CONFIG_PATHFINDER_DYNAMIC_CROSSING) && !_useRaycast &&
        (polyType & PATHFIND_NORMAL) && !(polyType & (PATHFIND_INCOMPLETE | PATHFIND_NOPATH | PATHFIND_NOT_USING_PATH)) &&
        !(_sourceUnit && _sourceUnit->HasUnitMovementFlag(MOVEMENTFLAG_FLYING)))
    {
        float const maxCrossDist = sWorld->getFloatConfig(CONFIG_PATHFINDER_DYNAMIC_CROSSING_MAX_DISTANCE);
        float const directDist = (start - _endPosition).length();
        if (directDist >= DYNAMIC_CROSSING_STEP && directDist <= maxCrossDist)
        {
            float const navLen = PolylineLength(_pathPoints);
            if (navLen > directDist * DYNAMIC_CROSSING_DETOUR_FACTOR)
            {
                Movement::PointsArray navRoute = _pathPoints;
                PathType const navType = _type;
                uint32 const navPolyLength = _polyLength;
                G3D::Vector3 const navActualEnd = _actualEndPosition;

                if (TryDynamicCrossing(start, _endPosition) && PolylineLength(_pathPoints) >= navLen)
                {
                    _pathPoints = std::move(navRoute);
                    _type = navType;
                    _polyLength = navPolyLength;
                    _actualEndPosition = navActualEnd;
                }
            }
        }
    }

    return true;
}

bool PathGenerator::NavmeshLegPath(G3D::Vector3 const& from, G3D::Vector3 const& to, Movement::PointsArray& out)
{
    // A leg is a plain navmesh query. BuildPolyPath writes its result into members, so
    // snapshot the route being finalized and restore it afterwards.
    Movement::PointsArray savedPoints = std::move(_pathPoints);
    PathType const savedType = _type;
    uint32 const savedPolyLength = _polyLength;
    G3D::Vector3 const savedStart = _startPosition;
    G3D::Vector3 const savedEnd = _endPosition;
    G3D::Vector3 const savedActualEnd = _actualEndPosition;

    BuildPolyPath(from, to);
    bool const ok = !(_type & (PATHFIND_NOPATH | PATHFIND_INCOMPLETE)) && _pathPoints.size() >= 2;
    if (ok)
        out = _pathPoints;

    _pathPoints = std::move(savedPoints);
    _type = savedType;
    _polyLength = savedPolyLength;
    _startPosition = savedStart;
    _endPosition = savedEnd;
    _actualEndPosition = savedActualEnd;
    return ok;
}

bool PathGenerator::TryNavmeshOverlay(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos, uint32& polyType)
{
    uint32 const mapId = _source->GetMap()->GetId();
    std::vector<NavmeshOverlayPatch const*> const candidates =
        NavmeshOverlayMgr::instance()->PatchesForMap(mapId);
    if (candidates.empty())
        return false;

    // Structure states live in the Wintergrasp battlefield script, not on the game objects.
    ZoneScript* const zoneScript = sBattlefieldMgr->GetZoneScript(_source->GetZoneId());
    auto const* const wg = dynamic_cast<BattlefieldWG const*>(zoneScript);
    if (!wg)
        return false;

    std::vector<NavmeshOverlayPatch const*> active;
    for (NavmeshOverlayPatch const* patch : candidates)
    {
        NavmeshOverlayState state;
        if (NavmeshOverlayMgr::CategoryForState(wg->GetBuildingStateByEntry(patch->Entry), state) &&
            state == patch->State)
            active.push_back(patch);
    }

    if (active.empty())
        return false;

    LOG_INFO("pathfinder.overlay", "{} (entry {}) query map {} start ({:.1f},{:.1f},{:.1f}) end ({:.1f},{:.1f},{:.1f}): {} candidates, {} active",
        _source->GetName(), _source->GetEntry(), mapId,
        startPos.x, startPos.y, startPos.z, endPos.x, endPos.y, endPos.z,
        candidates.size(), active.size());
    for (NavmeshOverlayPatch const* patch : active)
        LOG_DEBUG("pathfinder.overlay", "  active {} state {} bridges {}",
            patch->Entry, uint32(patch->State), NavmeshOverlayMgr::Bridges(*patch, startPos, endPos));

    bool bridges = false;
    for (NavmeshOverlayPatch const* patch : active)
    {
        if (NavmeshOverlayMgr::Bridges(*patch, startPos, endPos))
        {
            bridges = true;
            break;
        }
    }

    if (!bridges)
        return false;

    Movement::PointsArray route;
    auto const legFn = [this](G3D::Vector3 const& from, G3D::Vector3 const& to, Movement::PointsArray& leg)
    {
        return NavmeshLegPath(from, to, leg);
    };
    if (!NavmeshOverlayMgr::BuildRoute(startPos, endPos, active, legFn, route))
    {
        LOG_DEBUG("pathfinder.overlay", "  BuildRoute failed");
        return false;
    }

    // A complete overlay bridge wins over an incomplete (truncated) base route regardless
    // of length; with both complete the shortest wins, within the detour factor.
    bool const baseComplete = !(polyType & (PATHFIND_INCOMPLETE | PATHFIND_NOPATH));
    bool const accept = !baseComplete ||
        PolylineLength(route) <= PolylineLength(_pathPoints) * DYNAMIC_CROSSING_DETOUR_FACTOR;
    LOG_INFO("pathfinder.overlay", "  overlay len {:.1f} base len {:.1f} baseComplete {} accept {}",
        PolylineLength(route), PolylineLength(_pathPoints), baseComplete, accept);
    if (!accept)
        return false;

    _pathPoints = std::move(route);
    _type = PATHFIND_NORMAL;
    _actualEndPosition = endPos;
    polyType = PATHFIND_NORMAL;
    return true;
}

dtPolyRef PathGenerator::GetPathPolyByPosition(dtPolyRef const* polyPath, uint32 polyPathSize, float const* point, float* distance) const
{
    if (!polyPath || !polyPathSize)
        return INVALID_POLYREF;

    dtPolyRef nearestPoly = INVALID_POLYREF;
    float minDist = FLT_MAX;

    for (uint32 i = 0; i < polyPathSize; ++i)
    {
        float closestPoint[VERTEX_SIZE];
        if (dtStatusFailed(_navMeshQuery->closestPointOnPoly(polyPath[i], point, closestPoint, nullptr)))
            continue;

        float d = dtVdistSqr(point, closestPoint);
        if (d < minDist)
        {
            minDist = d;
            nearestPoly = polyPath[i];
        }

        if (minDist < 1.0f) // shortcut out - close enough for us
        {
            break;
        }
    }

    if (distance)
    {
        *distance = dtMathSqrtf(minDist);
    }

    return (minDist < 3.0f) ? nearestPoly : INVALID_POLYREF;
}

dtPolyRef PathGenerator::GetPolyByLocation(float const* point, float* distance) const
{
    // first we check the current path
    // if the current path doesn't contain the current poly,
    // we need to use the expensive navMesh.findNearestPoly
    dtPolyRef polyRef = GetPathPolyByPosition(_pathPolyRefs, _polyLength, point, distance);
    if (polyRef != INVALID_POLYREF)
        return polyRef;

    // we don't have it in our old path
    // try to get it by findNearestPoly()
    // first try with low search box
    float extents[VERTEX_SIZE] = { 3.0f, 5.0f, 3.0f };    // bounds of poly search area
    float closestPoint[VERTEX_SIZE] = { 0.0f, 0.0f, 0.0f };
    if (dtStatusSucceed(_navMeshQuery->findNearestPoly(point, extents, &_filter, &polyRef, closestPoint)) && polyRef != INVALID_POLYREF)
    {
        *distance = dtVdist(closestPoint, point);
        return polyRef;
    }

    // still nothing ..
    // try with bigger search box
    // Note that the extent should not overlap more than 128 polygons in the navmesh (see dtNavMeshQuery::findNearestPoly)
    extents[1] = 50.0f;

    if (dtStatusSucceed(_navMeshQuery->findNearestPoly(point, extents, &_filter, &polyRef, closestPoint)) && polyRef != INVALID_POLYREF)
    {
        *distance = dtVdist(closestPoint, point);
        return polyRef;
    }

    *distance = FLT_MAX;
    return INVALID_POLYREF;
}

void PathGenerator::BuildPolyPath(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos)
{
    // *** getting start/end poly logic ***

    float distToStartPoly, distToEndPoly;
    float startPoint[VERTEX_SIZE] = { startPos.y, startPos.z, startPos.x };
    float endPoint[VERTEX_SIZE] = { endPos.y, endPos.z, endPos.x };

    dtPolyRef startPoly = GetPolyByLocation(startPoint, &distToStartPoly);
    dtPolyRef endPoly = GetPolyByLocation(endPoint, &distToEndPoly);

    _type = PathType(PATHFIND_NORMAL);

    Creature const* creature = _source->ToCreature();

    // we have a hole in our mesh
    // make shortcut path and mark it as NOPATH ( with flying and swimming exception )
    // its up to caller how he will use this info
    if (startPoly == INVALID_POLYREF || endPoly == INVALID_POLYREF)
    {
        BuildShortcut();

        bool canSwim = creature ? creature->CanSwim() : true;
        bool path = creature ? creature->CanFly() : true;
        bool waterPath = IsWaterPath(_pathPoints);
        if (path || (waterPath && canSwim))
        {
            _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH);
            return;
        }

        // raycast doesn't need endPoly to be valid
        if (!_useRaycast)
        {
            _type = PATHFIND_NOPATH;
            return;
        }
    }

    // we may need a better number here
    bool startFarFromPoly = distToStartPoly > 7.0f;
    bool endFarFromPoly = distToEndPoly > 7.0f;

    // create a shortcut if the path begins or end too far
    // away from the desired path points.
    // swimming creatures should not use a shortcut
    // because exiting the water must be done following a proper path
    // we just need to remove/normalize paths between 2 adjacent points
    if (startFarFromPoly || endFarFromPoly)
    {
        bool buildShortcut = false;

        auto liquidDataStart = _source->GetMap()->GetLiquidData(_source->GetPhaseMask(), startPos.x, startPos.y, startPos.z, _source->GetCollisionHeight(), {});
        auto liquidDataEnd = _source->GetMap()->GetLiquidData(_source->GetPhaseMask(), endPos.x, endPos.y, endPos.z, _source->GetCollisionHeight(), {});

        bool startUnderWaterEndInWater = liquidDataStart.Status == LIQUID_MAP_UNDER_WATER &&
                                         (liquidDataEnd.Status & MAP_LIQUID_STATUS_IN_CONTACT) != 0;
        bool startInWaterEndUnderWater = (liquidDataStart.Status & MAP_LIQUID_STATUS_IN_CONTACT) != 0 &&
                                         liquidDataEnd.Status == LIQUID_MAP_UNDER_WATER;
        bool waterPath = startUnderWaterEndInWater || startInWaterEndUnderWater;
        Unit const* _sourceUnit = _source->ToUnit();

        if (_sourceUnit)
        {
            bool isWater = (_sourceUnit->CanSwim() && waterPath);

            if (isWater || _sourceUnit->CanFly() || (_sourceUnit->IsFalling() && endPos.z < startPos.z))
            {
                buildShortcut = true;
            }
        }

        if (buildShortcut)
        {
            BuildShortcut();
            _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH);

            AddFarFromPolyFlags(startFarFromPoly, endFarFromPoly);

            return;
        }
        else
        {
            float closestPoint[VERTEX_SIZE];
            // we may want to use closestPointOnPolyBoundary instead
            if (dtStatusSucceed(_navMeshQuery->closestPointOnPoly(endPoly, endPoint, closestPoint, nullptr)))
            {
                dtVcopy(endPoint, closestPoint);
                SetActualEndPosition(G3D::Vector3(endPoint[2], endPoint[0], endPoint[1]));
            }

            _type = PathType(PATHFIND_INCOMPLETE);

            AddFarFromPolyFlags(startFarFromPoly, endFarFromPoly);
        }
    }

    // *** poly path generating logic ***

    // start and end are on same polygon
    // handle this case as if they were 2 different polygons, building a line path split in some few points
    if (startPoly == endPoly && !_useRaycast)
    {
        _pathPolyRefs[0] = startPoly;
        _polyLength = 1;

        if (startFarFromPoly || endFarFromPoly)
        {
            _type = PathType(PATHFIND_INCOMPLETE);

            AddFarFromPolyFlags(startFarFromPoly, endFarFromPoly);
        }
        else
            _type = PATHFIND_NORMAL;

        BuildPointPath(startPoint, endPoint);
        return;
    }

    // look for startPoly/endPoly in current path
    /// @todo we can merge it with getPathPolyByPosition() loop
    bool startPolyFound = false;
    bool endPolyFound = false;
    uint32 pathStartIndex = 0;
    uint32 pathEndIndex = 0;

    if (_polyLength)
    {
        for (; pathStartIndex < _polyLength; ++pathStartIndex)
        {
            // here to catch few bugs
            if (_pathPolyRefs[pathStartIndex] == INVALID_POLYREF)
            {
                break;
            }

            if (_pathPolyRefs[pathStartIndex] == startPoly)
            {
                startPolyFound = true;
                break;
            }
        }

        for (pathEndIndex = _polyLength - 1; pathEndIndex > pathStartIndex; --pathEndIndex)
        {
            if (_pathPolyRefs[pathEndIndex] == endPoly)
            {
                endPolyFound = true;
                break;
            }
        }
    }

    if (startPolyFound && endPolyFound)
    {
        // we moved along the path and the target did not move out of our old poly-path
        // our path is a simple subpath case, we have all the data we need
        // just "cut" it out

        _polyLength = pathEndIndex - pathStartIndex + 1;
        memmove(_pathPolyRefs, _pathPolyRefs + pathStartIndex, _polyLength * sizeof(dtPolyRef));
    }
    else if (startPolyFound && !endPolyFound)
    {
        // we are moving on the old path but target moved out
        // so we have atleast part of poly-path ready

        _polyLength -= pathStartIndex;

        // try to adjust the suffix of the path instead of recalculating entire length
        // at given interval the target cannot get too far from its last location
        // thus we have less poly to cover
        // sub-path of optimal path is optimal

    // take ~80% of the original length
        /// @todo play with the values here
        uint32 prefixPolyLength = uint32(_polyLength * 0.8f + 0.5f);
        memmove(_pathPolyRefs, _pathPolyRefs + pathStartIndex, prefixPolyLength * sizeof(dtPolyRef));

        dtPolyRef suffixStartPoly = _pathPolyRefs[prefixPolyLength - 1];

        // we need any point on our suffix start poly to generate poly-path, so we need last poly in prefix data
        float suffixEndPoint[VERTEX_SIZE];
        if (dtStatusFailed(_navMeshQuery->closestPointOnPoly(suffixStartPoly, endPoint, suffixEndPoint, nullptr)))
        {
            // we can hit offmesh connection as last poly - closestPointOnPoly() don't like that
            // try to recover by using prev polyref
            --prefixPolyLength;
            suffixStartPoly = _pathPolyRefs[prefixPolyLength - 1];
            if (dtStatusFailed(_navMeshQuery->closestPointOnPoly(suffixStartPoly, endPoint, suffixEndPoint, nullptr)))
            {
                // suffixStartPoly is still invalid, error state
                BuildShortcut();
                _type = PATHFIND_NOPATH;
                return;
            }
        }

        // generate suffix
        uint32 suffixPolyLength = 0;

        dtStatus dtResult;
        if (_useRaycast)
        {
            BuildShortcut();
            _type = PATHFIND_NOPATH;
            return;
        }
        else
        {
            dtResult = _navMeshQuery->findPath(
                suffixStartPoly,    // start polygon
                endPoly,            // end polygon
                suffixEndPoint,     // start position
                endPoint,           // end position
                &_filter,            // polygon search filter
                _pathPolyRefs + prefixPolyLength - 1,    // [out] path
                (int*)&suffixPolyLength,
                MAX_PATH_LENGTH - prefixPolyLength); // max number of polygons in output path
        }

        if (!suffixPolyLength || dtStatusFailed(dtResult))
        {
            // this is probably an error state, but we'll leave it
            // and hopefully recover on the next Update
            // we still need to copy our preffix
            LOG_ERROR("movement", "PathGenerator::BuildPolyPath: Path Build failed {}", _source->GetGUID().ToString());
        }

        // new path = prefix + suffix - overlap
        _polyLength = prefixPolyLength + suffixPolyLength - 1;
    }
    else
    {
        // either we have no path at all -> first run
        // or something went really wrong -> we aren't moving along the path to the target
        // just generate new path

        // free and invalidate old path data
        Clear();

        dtStatus dtResult;
        if (_useRaycast)
        {
            float hit = 0;
            float hitNormal[3];
            memset(hitNormal, 0, sizeof(hitNormal));

            dtResult = _navMeshQuery->raycast(
                startPoly,
                startPoint,
                endPoint,
                &_filter,
                &hit,
                hitNormal,
                _pathPolyRefs,
                (int*)&_polyLength,
                MAX_PATH_LENGTH);

            if (!_polyLength || dtStatusFailed(dtResult))
            {
                BuildShortcut();
                _type = PATHFIND_NOPATH;
                AddFarFromPolyFlags(startFarFromPoly, endFarFromPoly);
                return;
            }

            // raycast() sets hit to FLT_MAX if there is a ray between start and end
            if (hit != FLT_MAX)
            {
                float hitPos[3];

                // Walk back a bit from the hit point to make sure it's in the mesh (sometimes the point is actually outside of the polygons due to float precision issues)
                hit *= 0.99f;
                dtVlerp(hitPos, startPoint, endPoint, hit);

                // if it fails again, clamp to poly boundary
                if (dtStatusFailed(_navMeshQuery->getPolyHeight(_pathPolyRefs[_polyLength - 1], hitPos, &hitPos[1])))
                    _navMeshQuery->closestPointOnPolyBoundary(_pathPolyRefs[_polyLength - 1], hitPos, hitPos);

                _pathPoints.resize(2);
                _pathPoints[0] = GetStartPosition();
                _pathPoints[1] = G3D::Vector3(hitPos[2], hitPos[0], hitPos[1]);

                NormalizePath();
                _type = PATHFIND_INCOMPLETE;
                AddFarFromPolyFlags(startFarFromPoly, false);
                return;
            }
            else
            {
                // clamp to poly boundary if we fail to get the height
                if (dtStatusFailed(_navMeshQuery->getPolyHeight(_pathPolyRefs[_polyLength - 1], endPoint, &endPoint[1])))
                    _navMeshQuery->closestPointOnPolyBoundary(_pathPolyRefs[_polyLength - 1], endPoint, endPoint);

                _pathPoints.resize(2);
                _pathPoints[0] = GetStartPosition();
                _pathPoints[1] = G3D::Vector3(endPoint[2], endPoint[0], endPoint[1]);

                NormalizePath();
                if (startFarFromPoly || endFarFromPoly)
                {
                    _type = PathType(PATHFIND_INCOMPLETE);

                    AddFarFromPolyFlags(startFarFromPoly, endFarFromPoly);
                }
                else
                    _type = PATHFIND_NORMAL;
                return;
            }
        }
        else
        {
            dtResult = _navMeshQuery->findPath(
                startPoly,          // start polygon
                endPoly,            // end polygon
                startPoint,         // start position
                endPoint,           // end position
                &_filter,           // polygon search filter
                _pathPolyRefs,     // [out] path
                (int*)&_polyLength,
                MAX_PATH_LENGTH);   // max number of polygons in output path
        }

        if (!_polyLength || dtStatusFailed(dtResult))
        {
            // only happens if we passed bad data to findPath(), or navmesh is messed up
            LOG_ERROR("movement", "PathGenerator::BuildPolyPath: {} Path Build failed: 0 length path", _source->GetGUID().ToString());
            BuildShortcut();
            _type = PATHFIND_NOPATH;
            return;
        }
    }

    if (!_polyLength)
    {
        LOG_ERROR("movement", "PathGenerator::BuildPolyPath: {} Path Build failed: 0 length path", _source->GetGUID().ToString());
        BuildShortcut();
        _type = PATHFIND_NOPATH;
        return;
    }

    // by now we know what type of path we can get
    if (_pathPolyRefs[_polyLength - 1] == endPoly && !(_type & PATHFIND_INCOMPLETE))
    {
        _type = PATHFIND_NORMAL;
    }
    else
    {
        _type = PATHFIND_INCOMPLETE;
    }

    AddFarFromPolyFlags(startFarFromPoly, endFarFromPoly);

    // generate the point-path out of our up-to-date poly-path
    BuildPointPath(startPoint, endPoint);
}

bool PathGenerator::TryTransportPath(Transport* transport, G3D::Vector3 const& startPos, G3D::Vector3 const& endPos)
{
    dtNavMeshQuery const* query = TransportNavMeshMgr::instance()->GetQuery(transport->GetDisplayId());
    if (!query)
        return false;

    float localStart[3] = { startPos.x, startPos.y, startPos.z };
    float localEnd[3] = { endPos.x, endPos.y, endPos.z };
    transport->CalculatePassengerOffset(localStart[0], localStart[1], localStart[2]);
    transport->CalculatePassengerOffset(localEnd[0], localEnd[1], localEnd[2]);

    float startPoint[VERTEX_SIZE] = { localStart[1], localStart[2], localStart[0] };
    float endPoint[VERTEX_SIZE] = { localEnd[1], localEnd[2], localEnd[0] };
    float extents[VERTEX_SIZE] = { 3.0f, 5.0f, 3.0f };
    float closestStart[VERTEX_SIZE] = {};
    float closestEnd[VERTEX_SIZE] = {};
    dtPolyRef startPoly = INVALID_POLYREF;
    dtPolyRef endPoly = INVALID_POLYREF;
    if (dtStatusFailed(query->findNearestPoly(startPoint, extents, &_filter, &startPoly, closestStart)) ||
        startPoly == INVALID_POLYREF)
        return false;
    if (dtStatusFailed(query->findNearestPoly(endPoint, extents, &_filter, &endPoly, closestEnd)) ||
        endPoly == INVALID_POLYREF)
        return false;

    dtNavMesh const* const savedNavMesh = _navMesh;
    dtNavMeshQuery const* const savedQuery = _navMeshQuery;
    _navMesh = query->getAttachedNavMesh();
    _navMeshQuery = query;
    _polyLength = 0;
    _filter.ClearBlockedPolys();

    dtStatus const findStatus = query->findPath(startPoly, endPoly, closestStart, closestEnd, &_filter,
        _pathPolyRefs, (int*)&_polyLength, MAX_PATH_LENGTH);

    float pathPoints[MAX_POINT_PATH_LENGTH * VERTEX_SIZE];
    uint32 pointCount = 0;
    bool built = false;
    if (!dtStatusFailed(findStatus) && _polyLength)
    {
        bool const incomplete = _pathPolyRefs[_polyLength - 1] != endPoly;
        dtStatus pointStatus;
        if (_useStraightPath)
        {
            pointStatus = query->findStraightPath(closestStart, closestEnd, _pathPolyRefs, _polyLength,
                pathPoints, nullptr, nullptr, (int*)&pointCount, _pointPathLimit);
        }
        else
        {
            pointStatus = FindSmoothPath(closestStart, closestEnd, _pathPolyRefs, _polyLength,
                pathPoints, (int*)&pointCount, _pointPathLimit);
        }

        if (_polyLength == 1 && pointCount == 1 && !(pointStatus & DT_SLOPE_TOO_STEEP))
        {
            dtVcopy(&pathPoints[VERTEX_SIZE], closestEnd);
            ++pointCount;
        }

        if (pointCount >= 2 && !dtStatusFailed(pointStatus))
        {
            _pathPoints.resize(pointCount);
            for (uint32 i = 0; i < pointCount; ++i)
            {
                float x = pathPoints[i * VERTEX_SIZE + 2];
                float y = pathPoints[i * VERTEX_SIZE + 0];
                float z = pathPoints[i * VERTEX_SIZE + 1];
                transport->CalculatePassengerPosition(x, y, z);
                _pathPoints[i] = G3D::Vector3(x, y, z);
            }

            _type = incomplete ? PathType(PATHFIND_INCOMPLETE) : PathType(PATHFIND_NORMAL);
            SetActualEndPosition(_pathPoints.back());
            built = true;
        }
    }

    _navMesh = savedNavMesh;
    _navMeshQuery = savedQuery;
    _polyLength = 0;
    memset(_pathPolyRefs, 0, sizeof(_pathPolyRefs));
    return built;
}

void PathGenerator::BuildPointPath(float const* startPoint, float const* endPoint)
{
    float pathPoints[MAX_POINT_PATH_LENGTH * VERTEX_SIZE];
    uint32 pointCount = 0;
    dtStatus dtResult = DT_FAILURE;
    if (_useRaycast)
    {
        // _straightLine uses raycast and it currently doesn't support building a point path, only a 2-point path with start and hitpoint/end is returned
        LOG_ERROR("movement", "PathGenerator::BuildPointPath() called with _useRaycast for unit {}", _source->GetGUID().ToString());
        BuildShortcut();
        _type = PATHFIND_NOPATH;
        return;
    }
    else if (_useStraightPath)
    {
        dtResult = _navMeshQuery->findStraightPath(
            startPoint,         // start position
            endPoint,           // end position
            _pathPolyRefs,     // current path
            _polyLength,       // lenth of current path
            pathPoints,         // [out] path corner points
            nullptr,               // [out] flags
            nullptr,               // [out] shortened path
            (int*)&pointCount,
            _pointPathLimit);   // maximum number of points/polygons to use
    }
    else
    {
        dtResult = FindSmoothPath(
            startPoint,         // start position
            endPoint,           // end position
            _pathPolyRefs,     // current path
            _polyLength,       // length of current path
            pathPoints,         // [out] path corner points
            (int*)&pointCount,
            _pointPathLimit);    // maximum number of points
    }

    // Special case with start and end positions very close to each other
    if (_polyLength == 1 && pointCount == 1 && !(dtResult & DT_SLOPE_TOO_STEEP))
    {
        // First point is start position, append end position
        dtVcopy(&pathPoints[1 * VERTEX_SIZE], endPoint);
        pointCount++;
    }
    else if (pointCount < 2 || dtStatusFailed(dtResult))
    {
        // If its too steep, just return incomplete path.
        if (pointCount > 0 && dtResult & DT_SLOPE_TOO_STEEP)
        {
            _pathPoints.resize(pointCount);
            for (uint32 i = 0; i < pointCount; ++i)
                _pathPoints[i] = G3D::Vector3(pathPoints[i * VERTEX_SIZE + 2], pathPoints[i * VERTEX_SIZE], pathPoints[i * VERTEX_SIZE + 1]);

            NormalizePath();

            // first point is always our current location - we need the next one
            SetActualEndPosition(_pathPoints[pointCount - 1]);

            _type = PathType(_type | PATHFIND_INCOMPLETE);
            return;
        }

        // only happens if pass bad data to findStraightPath or navmesh is broken
        // single point paths can be generated here
        /// @todo check the exact cases
        BuildShortcut();
        _type = PathType(_type | PATHFIND_NOPATH);
        return;
    }
    else if (pointCount >= _pointPathLimit)
    {
        BuildShortcut();
        _type = PathType(_type | PATHFIND_SHORT);
        return;
    }

    _pathPoints.resize(pointCount);
    for (uint32 i = 0; i < pointCount; ++i)
        _pathPoints[i] = G3D::Vector3(pathPoints[i * VERTEX_SIZE + 2], pathPoints[i * VERTEX_SIZE], pathPoints[i * VERTEX_SIZE + 1]);

    NormalizePath();

    // first point is always our current location - we need the next one
    SetActualEndPosition(_pathPoints[pointCount - 1]);

    // force the given destination, if needed
    if (_forceDestination &&
        (!(_type & PATHFIND_NORMAL) || !InRange(GetEndPosition(), GetActualEndPosition(), 1.0f, 1.0f)))
    {
        // The overwrite below hides the navmesh result from the dynamic-crossing hook and the
        // garbage-snap guards; preserve the flags (gated on the feature) so they can still judge it.
        if (sWorld->getIntConfig(CONFIG_PATHFINDER_DYNAMIC_CROSSING))
            _pathTypeBeforeForceDest = _type;

        // we may want to keep partial subpath
        if (Dist3DSqr(GetActualEndPosition(), GetEndPosition()) < 0.3f * Dist3DSqr(GetStartPosition(), GetEndPosition()))
        {
            SetActualEndPosition(GetEndPosition());
            _pathPoints[_pathPoints.size() - 1] = GetEndPosition();
        }
        else
        {
            SetActualEndPosition(GetEndPosition());
            BuildShortcut();
        }

        // The kept points were baked without runtime platforms: above a deployed deck they sit
        // below the GO walk surface, and the collision-free spline sinks the unit into or
        // through it. Lift the points toward the dynamic support surface above them.
        if (_pathTypeBeforeForceDest)
            ClampRouteToDynamicSupport();

        _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH);
    }
}

void PathGenerator::NormalizePath()
{
    bool const snapBladeEdgeArenaRopes = _source->GetMapId() == MAP_BLADES_EDGE_ARENA;
    for (G3D::Vector3& point : _pathPoints)
    {
        if (snapBladeEdgeArenaRopes && TrySnapToBladeEdgeArenaRope(point))
            continue;

        _source->UpdateAllowedPositionZ(point.x, point.y, point.z);
    }
}

// Lift points that ended up below a runtime platform surface. Baked navmesh points know
// nothing about dynamically deployed game objects (bridge decks): above one they sit below
// the GO walk surface, and the spline - which has no collision - sinks the unit into or
// through it. Probe straight down from just above each point; when the dynamic (GO) tree has
// a support surface within clamp range above the point, lift it onto that surface. Baked
// terrain is left alone: navmesh-vs-vmap mismatch there is a separate, pre-existing class,
// and lifting would pull units onto overhangs.
void PathGenerator::ClampRouteToDynamicSupport()
{
    Map* map = _source->GetMap();
    if (!map)
        return;

    uint32 const phasemask = _source->GetPhaseMask();

    for (G3D::Vector3& point : _pathPoints)
    {
        G3D::Vector3 const probeStart(point.x, point.y, point.z + FORCEDEST_SUPPORT_CLAMP_RANGE);
        G3D::Vector3 const probeEnd(point.x, point.y, point.z);
        G3D::Vector3 hit;
        if (map->GetDynamicMapTree().GetObjectHitPos(phasemask, probeStart, probeEnd, hit, 0.0f) &&
            hit.z > point.z && hit.z - point.z <= FORCEDEST_SUPPORT_CLAMP_RANGE)
            point.z = hit.z;
    }
}

void PathGenerator::BuildShortcut()
{
    Clear();

    // make two point path, our curr pos is the start, and dest is the end
    _pathPoints.resize(2);

    // set start and a default next position
    _pathPoints[0] = GetStartPosition();
    _pathPoints[1] = GetActualEndPosition();

    NormalizePath();

    _type = PATHFIND_SHORTCUT;
}

// Validate a straight-line route against continuous ground from the static vmap, state/phase-gated
// game object models and the ADT heightmap, walkable steps, no liquid contact and (mode 2) no
// blocking obstacle on the step-up-height ray. On success the route replaces the current path; on
// failure the caller keeps whatever BuildPolyPath produced.
bool PathGenerator::TryDynamicCrossing(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos)
{
    uint32 const mode = sWorld->getIntConfig(CONFIG_PATHFINDER_DYNAMIC_CROSSING);
    if (!mode)
        return false;

    Map* map = _source->GetMap();
    if (!map || _source->GetTransport())
        return false;

    float const dx = endPos.x - startPos.x;
    float const dy = endPos.y - startPos.y;
    float const dist2D = std::sqrt(dx * dx + dy * dy);
    if (dist2D < DYNAMIC_CROSSING_STEP ||
        dist2D > sWorld->getFloatConfig(CONFIG_PATHFINDER_DYNAMIC_CROSSING_MAX_DISTANCE))
        return false;

    uint32 const sampleCount = uint32(std::ceil(dist2D / DYNAMIC_CROSSING_STEP));

    float const collisionHeight = _source->GetCollisionHeight();
    float const halfBody = collisionHeight * 0.5f;
    uint32 const phasemask = _source->GetPhaseMask();

    Movement::PointsArray points;
    points.reserve(sampleCount + 1);

    float prevGround = INVALID_HEIGHT;
    G3D::Vector3 prevPos = startPos;

    // The vmap static tree carries world-object collision (WMO/M2) only, never terrain, so
    // probeGround falls back to the ADT heightmap for open ground. That fallback is gated to
    // the probe window inside probeGround: Map::GetHeight's unguarded grid reports the terrain
    // surface even indoors, and a lakebed far below a missing bridge must not pass for floor.
    StaticVMapCollisionData const& staticTree = map->GetMapCollisionData().GetStaticTree();

    // Highest surface hit probing down from zAbove (static vmap + dynamic GO tree + ADT grid).
    auto const probeGround = [&](float x, float y, float zAbove) -> float
    {
        float ground = INVALID_HEIGHT;

        float const vmapZ = staticTree.getHeight(x, y, zAbove, DYNAMIC_CROSSING_PROBE_DIST);
        if (vmapZ > INVALID_HEIGHT)
            ground = vmapZ;

        G3D::Vector3 const dynStart(x, y, zAbove);
        G3D::Vector3 const dynEnd(x, y, zAbove - DYNAMIC_CROSSING_PROBE_DIST);
        G3D::Vector3 dynHit;
        if (map->GetDynamicMapTree().GetObjectHitPos(phasemask, dynStart, dynEnd, dynHit, 0.0f) &&
            dynHit.z > ground)
            ground = dynHit.z;

        float const gridZ = map->GetGridHeight(x, y);
        if (gridZ > INVALID_HEIGHT && gridZ <= zAbove &&
            zAbove - gridZ <= DYNAMIC_CROSSING_PROBE_DIST && gridZ > ground)
            ground = gridZ;

        return ground;
    };

    for (uint32 i = 0; i <= sampleCount; ++i)
    {
        float const t = std::min(1.0f, i * DYNAMIC_CROSSING_STEP / dist2D);
        float const x = startPos.x + dx * t;
        float const y = startPos.y + dy * t;

        // Probe down from just above the last accepted ground: reaches walkable steps without
        // seeing the lakebed far below a missing bridge.
        float const zAbove = (i == 0 ? startPos.z : prevGround) + Z_OFFSET_FIND_HEIGHT;
        float const ground = probeGround(x, y, zAbove);

        if (ground <= INVALID_HEIGHT)
            break;

        // A rise is bounded by the client's step-up height (the capsule lifts over a ledge up to
        // that high); a fall is easier, so it gets a slightly larger bound.
        if (i > 0)
        {
            float const delta = ground - prevGround;
            float const limit = delta >= 0.0f ? DYNAMIC_CROSSING_MAX_STEP_UP : DYNAMIC_CROSSING_MAX_STEP_DOWN;
            if (std::fabs(delta) > limit)
                break;
        }

        if (map->IsInWater(phasemask, x, y, ground + halfBody, collisionHeight))
            break;

        // The obstacle ray sits at the step-up height above each end's ground, not half-body: at
        // half-body it clips step-over rubble, at step-up height it only catches a true wall.
        if (mode >= 2 && i > 0 &&
            !map->isInLineOfSight(prevPos.x, prevPos.y, prevGround + DYNAMIC_CROSSING_OBSTACLE_RAY_HEIGHT,
                x, y, ground + DYNAMIC_CROSSING_OBSTACLE_RAY_HEIGHT,
                phasemask, LINEOFSIGHT_ALL_CHECKS, VMAP::ModelIgnoreFlags::Nothing))
            break;

        points.emplace_back(x, y, ground);
        prevGround = ground;
        prevPos = G3D::Vector3(x, y, ground);
    }

    if (points.size() != size_t(sampleCount) + 1)
    {
        LOG_TRACE("movement",
            "PathGenerator: dynamic crossing rejected for {} (mode {}, map {}, {:.1f} yd from {:.0f},{:.0f},{:.0f} to {:.0f},{:.0f},{:.0f})",
            _source->GetGUID().ToString(), mode, map->GetId(), dist2D,
            startPos.x, startPos.y, startPos.z, endPos.x, endPos.y, endPos.z);
        return false;
    }

    // The unit walks linear interpolation between path points; on stepped or contoured
    // surfaces (deck seams, trapdoor contours) the chord between two ground hits can cut
    // below the surface and sink it. Subdivide segments whose chord deviates from the real
    // ground so the polyline tracks the surface instead of cutting through it.
    Movement::PointsArray refined = std::move(points);
    for (uint32 pass = 0; pass < DYNAMIC_CROSSING_REFINE_PASSES; ++pass)
    {
        Movement::PointsArray next;
        next.reserve(refined.size() * 2);
        for (size_t i = 0; i + 1 < refined.size(); ++i)
        {
            next.push_back(refined[i]);

            G3D::Vector3 const& a = refined[i];
            G3D::Vector3 const& b = refined[i + 1];
            if (std::fabs(b.z - a.z) <= DYNAMIC_CROSSING_REFINE_STEP)
                continue;

            float const mx = (a.x + b.x) * 0.5f;
            float const my = (a.y + b.y) * 0.5f;
            float const chord = (a.z + b.z) * 0.5f;
            float const ground = probeGround(mx, my, std::max(a.z, b.z) + Z_OFFSET_FIND_HEIGHT);

            // Insert the real surface only where the chord truly cuts it. The sanity bound
            // skips midpoints far below both ends (e.g. lakebed under a narrow cleft the
            // unit's capsule bridges anyway) or far above (railings).
            if (ground > INVALID_HEIGHT && std::fabs(ground - chord) > DYNAMIC_CROSSING_REFINE_EPS &&
                std::fabs(ground - chord) < DYNAMIC_CROSSING_REFINE_MAX_DEV)
                next.emplace_back(mx, my, ground);
        }
        next.push_back(refined.back());
        refined = std::move(next);
    }

    _polyLength = 0;
    _pathPoints = std::move(refined);
    SetActualEndPosition(_pathPoints.back());
    // A ground-validated route, not an air/shortcut one: mark it PATHFIND_NORMAL so consumers
    // that gate walkability on that bit — and reject PATHFIND_NOT_USING_PATH as unvalidated —
    // accept it. The navmesh never saw this geometry; the route itself is fully checked above.
    _type = PathType(PATHFIND_NORMAL);

    LOG_DEBUG("movement",
        "PathGenerator: dynamic crossing accepted for {} (mode {}, map {}, {:.1f} yd from {:.0f},{:.0f},{:.0f} to {:.0f},{:.0f},{:.0f})",
        _source->GetGUID().ToString(), mode, map->GetId(), dist2D,
        startPos.x, startPos.y, startPos.z, endPos.x, endPos.y, endPos.z);

    // Geometry of the followed polyline after refinement: residual steps are chords the unit
    // can still cut (sink diagnostic) — log the profile and the steepest segment.
    float minGround = _pathPoints.front().z;
    float maxGround = minGround;
    float maxStep = 0.0f;
    uint32 steepestSeg = 0;
    float steepestFrom = 0.0f;
    float steepestTo = 0.0f;
    for (size_t i = 1; i < _pathPoints.size(); ++i)
    {
        minGround = std::min(minGround, _pathPoints[i].z);
        maxGround = std::max(maxGround, _pathPoints[i].z);
        float const dz = std::fabs(_pathPoints[i].z - _pathPoints[i - 1].z);
        if (dz > maxStep)
        {
            maxStep = dz;
            steepestSeg = uint32(i - 1);
            steepestFrom = _pathPoints[i - 1].z;
            steepestTo = _pathPoints[i].z;
        }
    }

    LOG_DEBUG("movement", "PathGenerator: crossing geometry for {}: {} pts, z {:.2f}-{:.2f}, max step {:.2f}",
        _source->GetGUID().ToString(), _pathPoints.size(), minGround, maxGround, maxStep);

    if (maxStep > 0.2f)
        LOG_DEBUG("movement", "PathGenerator: steepest crossing segment for {}: {}-{} z {:.2f}->{:.2f}",
            _source->GetGUID().ToString(), steepestSeg, steepestSeg + 1, steepestFrom, steepestTo);

    return true;
}

// Check a routed path against dynamic game object collision (Pathfinder.DynamicObstacles):
// intact gates, walls and towers the baked navmesh never saw. Before falling back, retry the
// navmesh query with each blocking polygon excluded so a real alternate corridor around the
// dynamic GO wins when one exists. If no complete alternative exists, either truncate the
// original path at the obstacle (mode 1: walk up to it and wait) or reject the whole route
// (mode 2, or when the very first segment is blocked).
//
// Only structural templates block (see OBSTACLE_BLOCKING_TYPE_* above): doors block while
// closed - an opened gate drops to phase 0 and the intersection ray skips it - and
// destructible buildings (Wintergrasp walls/towers/gates/doors) block always. Decorative and
// objective GOs (banners, supplies, auras, traps, flag stand inscriptions...) are ignored so
// units can still stand on and capture them; blocking on those stranded bots in hot reject
// loops (observed in Alterac Valley). Unknown templates fail closed - a hit we cannot
// classify stays an obstacle rather than silently turning the feature off.
bool PathGenerator::HandleDynamicObstacles(uint32 mode)
{
    Map* map = _source->GetMap();
    if (!map || _source->GetTransport() || _pathPoints.size() < 2)
        return false;

    _filter.ClearBlockedPolys();

    float const halfBody = _source->GetCollisionHeight() * 0.5f;
    uint32 const phasemask = _source->GetPhaseMask();

    // Wintergrasp structures are baked into the static navmesh tiles; their own type-33
    // dynamic models must not be treated as obstacles on routes that already use that bake
    // (overlay patches cover their damaged/destroyed crossings).
    auto const* const wg = dynamic_cast<BattlefieldWG const*>(sBattlefieldMgr->GetZoneScript(_source->GetZoneId()));

    struct ObstacleHit
    {
        bool Found = false;
        size_t Segment = 0;
        uint32 Entry = 0;
        char const* Name = nullptr;
        G3D::Vector3 Point{};
    };

    auto findObstacle = [&]() -> ObstacleHit
    {
        ObstacleHit hit;
        if (_pathPoints.size() < 2)
            return hit;

        for (size_t i = 0; i + 1 < _pathPoints.size(); ++i)
        {
            G3D::Vector3 const& from = _pathPoints[i];
            G3D::Vector3 const& to = _pathPoints[i + 1];
            GameObjectModel const* hitModel = nullptr;
            if (!map->GetDynamicMapTree().getFirstModelHit(from.x, from.y, from.z + halfBody,
                    to.x, to.y, to.z + halfBody, phasemask, VMAP::ModelIgnoreFlags::Nothing, hitModel))
                continue;

            uint32 const entry = hitModel->GetOwnerEntry();
            if (wg && wg->GetBuildingStateByEntry(entry) != BATTLEFIELD_WG_OBJECTSTATE_NONE)
                continue;

            GameObjectTemplate const* tmpl = entry ? sObjectMgr->GetGameObjectTemplate(entry) : nullptr;
            if (tmpl && tmpl->type != OBSTACLE_BLOCKING_TYPE_DOOR && tmpl->type != OBSTACLE_BLOCKING_TYPE_DESTRUCTIBLE)
            {
                // Non-structural GO (banners, chests, auras, ...): not an obstacle, keep scanning.
                uint32 const now = getMSTime();
                if (getMSTimeDiff(_obstacleFilteredLogTime, now) >= OBSTACLE_LOG_THROTTLE_MS)
                {
                    _obstacleFilteredLogTime = now;
                    LOG_DEBUG("movement", "PathGenerator: ignoring decorative GO {} type {} at segment {} for {}",
                        entry, tmpl->type, i, _source->GetGUID().ToString());
                }

                continue;
            }

            G3D::Vector3 const raisedFrom(from.x, from.y, from.z + halfBody);
            G3D::Vector3 const raisedTo(to.x, to.y, to.z + halfBody);
            float const segLen = (raisedTo - raisedFrom).length();
            G3D::Vector3 hitPoint = from;
            if (map->GetDynamicMapTree().GetObjectHitPos(phasemask, raisedFrom, raisedTo, hitPoint, 0.0f))
            {
                float const dx = hitPoint.x - from.x;
                float const dy = hitPoint.y - from.y;
                float const horizLenSq = (to.x - from.x) * (to.x - from.x) + (to.y - from.y) * (to.y - from.y);
                float t = horizLenSq > 1e-6f ? (dx * (to.x - from.x) + dy * (to.y - from.y)) / horizLenSq : 0.0f;
                t = std::clamp(t, 0.0f, 1.0f);
                hitPoint = from + (to - from) * t;
            }
            else if (segLen > 1e-6f)
            {
                hitPoint = (from + to) * 0.5f;
            }

            hit.Found = true;
            hit.Segment = i;
            hit.Entry = entry;
            hit.Name = tmpl ? tmpl->name.c_str() : nullptr;
            hit.Point = hitPoint;
            return hit;
        }

        return hit;
    };

    ObstacleHit const initialHit = findObstacle();
    if (!initialHit.Found)
        return false;

    // Save the original route/state so a failed avoidance falls back to the exact old
    // truncate/reject behavior.
    Movement::PointsArray originalPath = _pathPoints;
    PathType const originalType = _type;
    G3D::Vector3 const originalActualEnd = _actualEndPosition;
    uint32 const originalPreMunge = _pathTypeBeforeForceDest;
    uint32 const originalPolyLength = _polyLength;
    dtPolyRef originalPolyRefs[MAX_PATH_LENGTH];
    std::memcpy(originalPolyRefs, _pathPolyRefs, sizeof(_pathPolyRefs));

    G3D::Vector3 const startPos = _startPosition;
    G3D::Vector3 const endPos = _endPosition;

    auto isComplete = [&]() -> bool
    {
        uint32 const rawType = _pathTypeBeforeForceDest ? _pathTypeBeforeForceDest : _type;
        return _pathPoints.size() >= 2 &&
            (rawType & PATHFIND_NORMAL) &&
            !(rawType & (PATHFIND_INCOMPLETE | PATHFIND_NOPATH | PATHFIND_SHORTCUT | PATHFIND_NOT_USING_PATH));
    };

    auto findPolyAtPoint = [&](G3D::Vector3 const& point) -> dtPolyRef
    {
        float location[VERTEX_SIZE] = { point.y, point.z, point.x };
        float extents[VERTEX_SIZE] = { 3.0f, 5.0f, 3.0f };
        float closest[VERTEX_SIZE];
        dtQueryFilterExt locateFilter = _filter;
        locateFilter.ClearBlockedPolys();
        dtPolyRef polyRef = INVALID_POLYREF;
        if (dtStatusSucceed(_navMeshQuery->findNearestPoly(location, extents, &locateFilter, &polyRef, closest)) &&
            polyRef != INVALID_POLYREF)
            return polyRef;

        extents[1] = 50.0f;
        if (dtStatusSucceed(_navMeshQuery->findNearestPoly(location, extents, &locateFilter, &polyRef, closest)) &&
            polyRef != INVALID_POLYREF)
            return polyRef;

        return INVALID_POLYREF;
    };

    bool avoided = false;
    uint32 blockedPolys = 0;
    ObstacleHit hit = initialHit;
    while (hit.Found && blockedPolys < MAX_OBSTACLE_AVOIDANCE_POLYS)
    {
        dtPolyRef const blockingPoly = findPolyAtPoint(hit.Point);
        if (blockingPoly == INVALID_POLYREF || _filter.IsBlockedPoly(blockingPoly))
            break;

        _filter.AddBlockedPoly(blockingPoly);
        ++blockedPolys;

        // Re-query from the original start/end with the blocking polygon excluded; an
        // alternative navmesh corridor around the dynamic GO wins only if it is complete
        // and no longer crosses a structural dynamic obstacle.
        Clear();
        _type = PATHFIND_BLANK;
        _pathTypeBeforeForceDest = 0;
        SetStartPosition(startPos);
        SetEndPosition(endPos);
        BuildPolyPath(startPos, endPos);

        if (!isComplete())
            break;

        hit = findObstacle();
        if (!hit.Found)
        {
            avoided = true;
            break;
        }
    }

    _filter.ClearBlockedPolys();

    if (avoided)
    {
        uint32 const now = getMSTime();
        if (getMSTimeDiff(_obstacleLogTime, now) >= OBSTACLE_LOG_THROTTLE_MS)
        {
            _obstacleLogTime = now;
            LOG_DEBUG("movement", "PathGenerator: dynamic obstacle avoided for {} map {} by excluding {} navmesh polygon(s) around GO {}",
                _source->GetGUID().ToString(), map->GetId(), blockedPolys, initialHit.Entry);
        }

        // Skip the dynamic-crossing fallbacks below: they validate a straight line through
        // the obstacle we just routed around.
        return true;
    }

    // No alternate route: restore the original path and apply the configured fallback.
    _pathPoints = std::move(originalPath);
    _type = originalType;
    _actualEndPosition = originalActualEnd;
    _pathTypeBeforeForceDest = originalPreMunge;
    _polyLength = originalPolyLength;
    std::memcpy(_pathPolyRefs, originalPolyRefs, sizeof(_pathPolyRefs));

    size_t const firstBlocked = initialHit.Segment;
    uint32 const blockedEntry = initialHit.Entry;
    char const* const blockedName = initialHit.Name;
    bool const truncate = mode < 2 && firstBlocked > 0;

    // Throttled: a blocked unit re-paths every tick; unthrottled this floods the log
    // (observed ~150k lines/15min in a Wintergrasp test with segment-0 hot loops).
    uint32 const now = getMSTime();
    if (getMSTimeDiff(_obstacleLogTime, now) >= OBSTACLE_LOG_THROTTLE_MS)
    {
        _obstacleLogTime = now;
        LOG_DEBUG("movement", "PathGenerator: dynamic obstacle at segment {} for {} ({}) map {}",
            firstBlocked, _source->GetGUID().ToString(), truncate ? "truncate" : "reject", map->GetId());
        LOG_DEBUG("movement", "PathGenerator:   unit ({:.1f},{:.1f},{:.1f}) blocked by GO {} ({})",
            _source->GetPositionX(), _source->GetPositionY(), _source->GetPositionZ(), blockedEntry,
            blockedName ? blockedName : "unknown");
    }

    if (truncate)
    {
        _pathPoints.resize(firstBlocked + 1);
        _type = PathType(PATHFIND_INCOMPLETE);
    }
    else
    {
        BuildShortcut();
        _type = PathType(PATHFIND_NOPATH);
    }

    return true;
}

void PathGenerator::CreateFilter()
{
    uint16 includeFlags = 0;
    uint16 excludeFlags = 0;
    bool isHeadless = false;

    if (_source->IsCreature())
    {
        Creature* creature = (Creature*)_source;
        if (creature->CanWalk())
            includeFlags |= (NAV_GROUND | NAV_GROUND_STEEP);

        // creatures don't take environmental damage
        if (creature->CanEnterWater())
            includeFlags |= (NAV_WATER | NAV_MAGMA);
    }
    else // assume Player
    {
        // Bots exclude only damaging terrain (lava/slime); they walk the same ground as creatures and
        // real players, including the 50-60deg slopes the extractor tags as NAV_GROUND_STEEP. Those are
        // walkable surfaces (the extractor only clears >60deg), so excluding them just made bots detour
        // around legitimate ground.
        Player const* player = _source->ToPlayer();
        if (player && player->GetSession() && player->GetSession()->IsHeadless())
        {
            includeFlags |= (NAV_GROUND | NAV_GROUND_STEEP | NAV_WATER);
            excludeFlags |= (NAV_MAGMA | NAV_SLIME);
            isHeadless = true;
        }
        else
        {
            // perfect support not possible, just stay 'safe'
            includeFlags |= (NAV_GROUND | NAV_GROUND_STEEP | NAV_WATER | NAV_MAGMA);
        }
    }

    _filter.setIncludeFlags(includeFlags);
    _filter.setExcludeFlags(excludeFlags);

    // Bots bias their routes away from deep water (swim only when necessary). poly.area == poly.flags ==
    // NavTerrain, so NAV_WATER doubles as the water area index. Real players and creatures assign no cost.
    if (isHeadless)
        _filter.setAreaCost(NAV_WATER, 5.0f);

    UpdateFilter();
}

void PathGenerator::UpdateFilter()
{
    // allow creatures to cheat and use different movement types if they are moved
    // forcefully into terrain they can't normally move in
    if (Unit const* _sourceUnit = _source->ToUnit())
    {
        if (_sourceUnit->IsInWater() || _sourceUnit->IsUnderWater())
        {
            uint16 includedFlags = _filter.getIncludeFlags();
            includedFlags |= GetNavTerrain(_source->GetPositionX(),
                _source->GetPositionY(),
                _source->GetPositionZ());

            _filter.setIncludeFlags(includedFlags);
        }

        /*if (Creature const* _sourceCreature = _source->ToCreature())
            if (_sourceCreature->IsInCombat() || _sourceCreature->IsInEvadeMode())
                _filter.setIncludeFlags(_filter.getIncludeFlags() | NAV_GROUND_STEEP);*/
    }
}

NavTerrain PathGenerator::GetNavTerrain(float x, float y, float z) const
{
    LiquidData const& liquidData = _source->GetMap()->GetLiquidData(_source->GetPhaseMask(), x, y, z, _source->GetCollisionHeight(), {});
    if (liquidData.Status == LIQUID_MAP_NO_WATER)
        return NAV_GROUND;

    switch (liquidData.Flags)
    {
        case MAP_LIQUID_TYPE_WATER:
        case MAP_LIQUID_TYPE_OCEAN:
            return NAV_WATER;
        case MAP_LIQUID_TYPE_MAGMA:
        case MAP_LIQUID_TYPE_SLIME:
            return NAV_MAGMA;
        default:
            return NAV_GROUND;
    }
}

bool PathGenerator::HaveTile(G3D::Vector3 const& p) const
{
    int tx = -1, ty = -1;
    float point[VERTEX_SIZE] = { p.y, p.z, p.x };

    _navMesh->calcTileLoc(point, &tx, &ty);

    /// Workaround
    /// For some reason, often the tx and ty variables wont get a valid value
    /// Use this check to prevent getting negative tile coords and crashing on getTileAt
    if (tx < 0 || ty < 0)
        return false;

    return (_navMesh->getTileAt(tx, ty, 0) != nullptr);
}

uint32 PathGenerator::FixupCorridor(dtPolyRef* path, uint32 npath, uint32 maxPath, dtPolyRef const* visited, uint32 nvisited)
{
    int32 furthestPath = -1;
    int32 furthestVisited = -1;

    // Find furthest common polygon.
    for (int32 i = npath - 1; i >= 0; --i)
    {
        bool found = false;
        for (int32 j = nvisited - 1; j >= 0; --j)
        {
            if (path[i] == visited[j])
            {
                furthestPath = i;
                furthestVisited = j;
                found = true;
            }
        }
        if (found)
            break;
    }

    // If no intersection found just return current path.
    if (furthestPath == -1 || furthestVisited == -1)
        return npath;

    // Concatenate paths.

    // Adjust beginning of the buffer to include the visited.
    uint32 req = nvisited - furthestVisited;
    uint32 orig = uint32(furthestPath + 1) < npath ? furthestPath + 1 : npath;
    uint32 size = npath > orig ? npath - orig : 0;
    if (req + size > maxPath)
        size = maxPath - req;

    if (size)
        memmove(path + req, path + orig, size * sizeof(dtPolyRef));

    // Store visited
    for (uint32 i = 0; i < req; ++i)
        path[i] = visited[(nvisited - 1) - i];

    return req + size;
}

bool PathGenerator::GetSteerTarget(float const* startPos, float const* endPos,
    float minTargetDist, dtPolyRef const* path, uint32 pathSize,
    float* steerPos, unsigned char& steerPosFlag, dtPolyRef& steerPosRef)
{
    // Find steer target.
    static const uint32 MAX_STEER_POINTS = 3;
    float steerPath[MAX_STEER_POINTS * VERTEX_SIZE];
    unsigned char steerPathFlags[MAX_STEER_POINTS];
    dtPolyRef steerPathPolys[MAX_STEER_POINTS];
    uint32 nsteerPath = 0;
    dtStatus dtResult = _navMeshQuery->findStraightPath(startPos, endPos, path, pathSize,
        steerPath, steerPathFlags, steerPathPolys, (int*)&nsteerPath, MAX_STEER_POINTS);
    if (!nsteerPath || dtStatusFailed(dtResult))
        return false;

    // Find vertex far enough to steer to.
    uint32 ns = 0;
    while (ns < nsteerPath)
    {
        // Stop at Off-Mesh link or when point is further than slop away.
        if ((steerPathFlags[ns] & DT_STRAIGHTPATH_OFFMESH_CONNECTION) ||
            !InRangeYZX(&steerPath[ns * VERTEX_SIZE], startPos, minTargetDist, 1000.0f))
            break;

        ns++;
    }
    // Failed to find good point to steer to.
    if (ns >= nsteerPath)
        return false;

    dtVcopy(steerPos, &steerPath[ns * VERTEX_SIZE]);
    steerPos[1] = startPos[1];  // keep Z value
    steerPosFlag = steerPathFlags[ns];
    steerPosRef = steerPathPolys[ns];

    return true;
}

dtStatus PathGenerator::FindSmoothPath(float const* startPos, float const* endPos,
    dtPolyRef const* polyPath, uint32 polyPathSize,
    float* smoothPath, int* smoothPathSize, uint32 maxSmoothPathSize)
{
    *smoothPathSize = 0;
    uint32 nsmoothPath = 0;

    dtPolyRef polys[MAX_PATH_LENGTH];
    memcpy(polys, polyPath, sizeof(dtPolyRef) * polyPathSize);
    uint32 npolys = polyPathSize;

    float iterPos[VERTEX_SIZE], targetPos[VERTEX_SIZE];

    if (polyPathSize > 1)
    {
        // Pick the closest points on poly border
        if (dtStatusFailed(_navMeshQuery->closestPointOnPolyBoundary(polys[0], startPos, iterPos)))
        {
            return DT_FAILURE;
        }

        if (dtStatusFailed(_navMeshQuery->closestPointOnPolyBoundary(polys[npolys - 1], endPos, targetPos)))
        {
            return DT_FAILURE;
        }
    }
    else
    {
        // Case where the path is on the same poly
        dtVcopy(iterPos, startPos);
        dtVcopy(targetPos, endPos);
    }

    dtVcopy(&smoothPath[nsmoothPath * VERTEX_SIZE], iterPos);
    nsmoothPath++;

    // Move towards target a small advancement at a time until target reached or
    // when ran out of memory to store the path.
    while (npolys && nsmoothPath < maxSmoothPathSize)
    {
        // Find location to steer towards.
        float steerPos[VERTEX_SIZE];
        unsigned char steerPosFlag;
        dtPolyRef steerPosRef = INVALID_POLYREF;

        if (!GetSteerTarget(iterPos, targetPos, SMOOTH_PATH_SLOP, polys, npolys, steerPos, steerPosFlag, steerPosRef))
            break;

        bool endOfPath = (steerPosFlag & DT_STRAIGHTPATH_END) != 0;
        bool offMeshConnection = (steerPosFlag & DT_STRAIGHTPATH_OFFMESH_CONNECTION) != 0;

        // Find movement delta.
        float delta[VERTEX_SIZE];
        dtVsub(delta, steerPos, iterPos);
        float len = dtMathSqrtf(dtVdot(delta, delta));
        // If the steer target is end of path or off-mesh link, do not move past the location.
        if ((endOfPath || offMeshConnection) && len < SMOOTH_PATH_STEP_SIZE)
            len = 1.0f;
        else
            len = SMOOTH_PATH_STEP_SIZE / len;

        float moveTgt[VERTEX_SIZE];
        dtVmad(moveTgt, iterPos, delta, len);

        // Move
        float result[VERTEX_SIZE];
        const static uint32 MAX_VISIT_POLY = 16;
        dtPolyRef visited[MAX_VISIT_POLY];

        uint32 nvisited = 0;
        if (dtStatusFailed(_navMeshQuery->moveAlongSurface(polys[0], iterPos, moveTgt, &_filter, result, visited, (int*)&nvisited, MAX_VISIT_POLY)))
        {
            return DT_FAILURE;
        }
        npolys = FixupCorridor(polys, npolys, MAX_PATH_LENGTH, visited, nvisited);

        if (dtStatusFailed(_navMeshQuery->getPolyHeight(polys[0], result, &result[1])))
            LOG_DEBUG("maps", "PathGenerator::FindSmoothPath: Cannot find height at position X: {} Y: {} Z: {} for {}",
                result[2], result[0], result[1], _source->GetGUID().ToString());
        result[1] += 0.5f;
        dtVcopy(iterPos, result);

        bool canCheckSlope = _slopeCheck && (GetPathType() & ~(PATHFIND_NOT_USING_PATH));

        if (canCheckSlope && !IsSwimmableSegment(iterPos, steerPos) && !IsWalkableClimb(iterPos, steerPos))
        {
            nsmoothPath--;
            *smoothPathSize = nsmoothPath;
            return DT_FAILURE | DT_SLOPE_TOO_STEEP;
        }

        // Handle end of path and off-mesh links when close enough.
        if (endOfPath && InRangeYZX(iterPos, steerPos, SMOOTH_PATH_SLOP, 1.0f))
        {
            // Reached end of path.
            dtVcopy(iterPos, targetPos);
            if (nsmoothPath < maxSmoothPathSize)
            {
                dtVcopy(&smoothPath[nsmoothPath * VERTEX_SIZE], iterPos);
                nsmoothPath++;
            }
            break;
        }
        else if (offMeshConnection && InRangeYZX(iterPos, steerPos, SMOOTH_PATH_SLOP, 1.0f))
        {
            // Advance the path up to and over the off-mesh connection.
            dtPolyRef prevRef = INVALID_POLYREF;
            dtPolyRef polyRef = polys[0];
            uint32 npos = 0;
            while (npos < npolys && polyRef != steerPosRef)
            {
                prevRef = polyRef;
                polyRef = polys[npos];
                npos++;
            }

            for (uint32 i = npos; i < npolys; ++i)
                polys[i - npos] = polys[i];

            npolys -= npos;

            // Handle the connection.
            float connectionStartPos[VERTEX_SIZE], connectionEndPos[VERTEX_SIZE];
            if (dtStatusSucceed(_navMesh->getOffMeshConnectionPolyEndPoints(prevRef, polyRef, connectionStartPos, connectionEndPos)))
            {
                if (nsmoothPath < maxSmoothPathSize)
                {
                    dtVcopy(&smoothPath[nsmoothPath * VERTEX_SIZE], connectionStartPos);
                    nsmoothPath++;
                }
                // Move position at the other side of the off-mesh link.
                dtVcopy(iterPos, connectionEndPos);
                if (dtStatusFailed(_navMeshQuery->getPolyHeight(polys[0], iterPos, &iterPos[1])))
                    return DT_FAILURE;
                iterPos[1] += 0.5f;
            }
        }

        // Store results.
        if (nsmoothPath < maxSmoothPathSize)
        {
            dtVcopy(&smoothPath[nsmoothPath * VERTEX_SIZE], iterPos);
            nsmoothPath++;
        }
    }

    *smoothPathSize = nsmoothPath;

    // this is most likely a loop
    return nsmoothPath < MAX_POINT_PATH_LENGTH ? DT_SUCCESS : DT_FAILURE;
}

bool PathGenerator::IsWalkableClimb(float const* v1, float const* v2) const
{
    return IsWalkableClimb(v1[2], v1[0], v1[1], v2[2], v2[0], v2[1]);
}

bool PathGenerator::IsWalkableClimb(float x, float y, float z, float destX, float destY, float destZ) const
{
    return IsWalkableClimb(x, y, z, destX, destY, destZ, _source->GetCollisionHeight());
}

/**
 * @brief Check if a slope can be climbed based on source height
 * This method is meant for short distances or linear paths
 *
 * @param x start x coord
 * @param y start y coord
 * @param z start z coord
 * @param destX destination x coord
 * @param destY destination y coord
 * @param destZ destination z coord
 * @param sourceHeight height of the source
 * @return bool check if you can climb the path
 */
bool PathGenerator::IsWalkableClimb(float x, float y, float z, float destX, float destY, float destZ, float sourceHeight)
{
    float diffHeight = std::abs(destZ - z);
    float reqHeight = GetRequiredHeightToClimb(x, y, z, destX, destY, destZ, sourceHeight);
    // check walkable slopes, based on unit height
    return diffHeight <= reqHeight;
}

/**
 * @brief Return the height of a slope that can be climbed based on source height
 * This method is meant for short distances or linear paths
 *
 * @param x start x coord
 * @param y start y coord
 * @param z start z coord
 * @param destX destination x coord
 * @param destY destination y coord
 * @param destZ destination z coord
 * @param sourceHeight height of the source
 * @return float the maximum height that a source can climb based on slope angle
 */
float PathGenerator::GetRequiredHeightToClimb(float x, float y, float z, float destX, float destY, float destZ, float sourceHeight)
{
    float slopeAngle = getSlopeAngleAbs(x, y, z, destX, destY, destZ);
    float slopeAngleDegree = (slopeAngle * 180.0f / M_PI);
    float climbableHeight = sourceHeight - (sourceHeight * (slopeAngleDegree / 100));
    return climbableHeight;
}

bool PathGenerator::InRangeYZX(float const* v1, float const* v2, float r, float h) const
{
    const float dx = v2[0] - v1[0];
    const float dy = v2[1] - v1[1]; // elevation
    const float dz = v2[2] - v1[2];
    return (dx * dx + dz * dz) < r * r && fabsf(dy) < h;
}

bool PathGenerator::InRange(G3D::Vector3 const& p1, G3D::Vector3 const& p2, float r, float h) const
{
    G3D::Vector3 d = p1 - p2;
    return (d.x * d.x + d.y * d.y) < r * r && fabsf(d.z) < h;
}

float PathGenerator::Dist3DSqr(G3D::Vector3 const& p1, G3D::Vector3 const& p2) const
{
    return (p1 - p2).squaredLength();
}

void PathGenerator::ShortenPathUntilDist(G3D::Vector3 const& target, float dist)
{
    if (GetPathType() == PATHFIND_BLANK || _pathPoints.size() < 2)
    {
        LOG_ERROR("movement", "PathGenerator::ReducePathLengthByDist called before path was successfully built");
        return;
    }

    float const distSq = dist * dist;

    // the first point of the path must be outside the specified range
    // (this should have really been checked by the caller...)
    if ((_pathPoints[0] - target).squaredLength() < distSq)
        return;

    // check if we even need to do anything
    if ((*_pathPoints.rbegin() - target).squaredLength() >= distSq)
        return;

    std::size_t i = _pathPoints.size() - 1;
    float x, y, z, collisionHeight = _source->GetCollisionHeight();
    // find the first i s.t.:
    //  - _pathPoints[i] is still too close
    //  - _pathPoints[i-1] is too far away
    // => the end point is somewhere on the line between the two
    while (1)
    {
        // we know that pathPoints[i] is too close already (from the previous iteration)
        if ((_pathPoints[i - 1] - target).squaredLength() >= distSq)
            break; // bingo!

        bool canCheckSlope = _slopeCheck && (GetPathType() & ~(PATHFIND_NOT_USING_PATH));

        // check if the shortened path is still in LoS with the target and it is walkable
        _source->GetHitSpherePointFor({ _pathPoints[i - 1].x, _pathPoints[i - 1].y, _pathPoints[i - 1].z + collisionHeight }, x, y, z);
        if (!_source->GetMap()->isInLineOfSight(x, y, z, _pathPoints[i - 1].x, _pathPoints[i - 1].y, _pathPoints[i - 1].z + collisionHeight,
            _source->GetPhaseMask(), LINEOFSIGHT_ALL_CHECKS, VMAP::ModelIgnoreFlags::Nothing) || (canCheckSlope &&
                !IsSwimmableSegment(_source->GetPositionX(), _source->GetPositionY(), _source->GetPositionZ(), _pathPoints[i - 1].x, _pathPoints[i - 1].y, _pathPoints[i - 1].z) &&
                !IsWalkableClimb(_source->GetPositionX(), _source->GetPositionY(), _source->GetPositionZ(), _pathPoints[i - 1].x, _pathPoints[i - 1].y, _pathPoints[i - 1].z)))
        {
            // whenver we find a point that is not valid anymore, simply use last valid path
            _pathPoints.resize(i + 1);
            return;
        }

        if (!--i)
        {
            // no point found that fulfills the condition
            _pathPoints[0] = _pathPoints[1];
            _pathPoints.resize(2);
            return;
        }
    }

    // ok, _pathPoints[i] is too close, _pathPoints[i-1] is not, so our target point is somewhere between the two...
    //   ... settle for a guesstimate since i'm not confident in doing trig on every chase motion tick...
    // (@todo review this)
    _pathPoints[i] += (_pathPoints[i - 1] - _pathPoints[i]).direction() * (dist - (_pathPoints[i] - target).length());
    _pathPoints.resize(i + 1);
}

bool PathGenerator::IsInvalidDestinationZ(Unit const* target) const
{
    return (target->GetPositionZ() - GetActualEndPosition().z) > 5.0f;
}

void PathGenerator::AddFarFromPolyFlags(bool startFarFromPoly, bool endFarFromPoly)
{
    if (startFarFromPoly)
    {
        _type = PathType(_type | PATHFIND_FARFROMPOLY_START);
    }
    if (endFarFromPoly)
    {
        _type = PathType(_type | PATHFIND_FARFROMPOLY_END);
    }
}

/**
 * @brief predict if a certain segment is underwater and the unit can swim
 * Must only be used for very short segments since this check doesn't work on
 * long paths that alternate terrain and water.
 *
 * @param v1
 * @param v2
 * @return true
 * @return false
 */
bool PathGenerator::IsSwimmableSegment(float const* v1, float const* v2, bool checkSwim) const
{
    return IsSwimmableSegment(v1[2], v1[0], v1[1], v2[2], v2[0], v2[1], checkSwim);
}

/**
 * @brief predict if a certain segment is underwater and the unit can swim
 * Must only be used for very short segments since this check doesn't work on
 * long paths that alternate terrain and water.
 *
 * @param x
 * @param y
 * @param z
 * @param destX
 * @param destY
 * @param destZ
 * @param checkSwim also check if the unit can swim
 * @return true if there's water at the end AND at the start of the segment
 * @return false if there's no water at the end OR at the start of the segment
 */
bool PathGenerator::IsSwimmableSegment(float x, float y, float z, float destX, float destY, float destZ, bool checkSwim) const
{
    Creature const* _sourceCreature = _source->ToCreature();
    return _source->GetMap()->IsInWater(_source->GetPhaseMask(), x, y, z, _source->GetCollisionHeight()) &&
        _source->GetMap()->IsInWater(_source->GetPhaseMask(), destX, destY, destZ, _source->GetCollisionHeight()) &&
        (!checkSwim || !_sourceCreature || _sourceCreature->CanSwim());
}

bool PathGenerator::IsWaterPath(Movement::PointsArray pathPoints) const
{
    bool waterPath = true;
    // Check both start and end points, if they're both in water, then we can *safely* let the creature move
    for (uint32 i = 0; i < pathPoints.size(); ++i)
    {
        NavTerrain terrain = GetNavTerrain(pathPoints[i].x, pathPoints[i].y, pathPoints[i].z);
        // One of the points is not in the water
        if (terrain != NAV_MAGMA && terrain != NAV_WATER)
        {
            waterPath = false;
            break;
        }
    }

    return waterPath;
}
