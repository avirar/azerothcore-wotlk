/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#ifndef _ACORE_DETOUR_EXTENDED_H
#define _ACORE_DETOUR_EXTENDED_H

#include "DetourNavMeshQuery.h"

#include <vector>

class dtQueryFilterExt: public dtQueryFilter
{
public:
    float getCost(float const* pa, float const* pb,
        const dtPolyRef prevRef, dtMeshTile const* prevTile, dtPoly const* prevPoly,
        const dtPolyRef curRef, dtMeshTile const* curTile, dtPoly const* curPoly,
        const dtPolyRef nextRef, dtMeshTile const* nextTile, dtPoly const* nextPoly) const override;

    // Per-query polygon exclusions used by dynamic-obstacle avoidance retries.
    void ClearBlockedPolys() { _blockedPolys.clear(); }
    void AddBlockedPoly(dtPolyRef ref);
    [[nodiscard]] bool IsBlockedPoly(dtPolyRef ref) const;
    bool passFilter(const dtPolyRef ref, dtMeshTile const* tile, dtPoly const* poly) const override;

private:
    std::vector<dtPolyRef> _blockedPolys;
};

#endif // _ACORE_DETOUR_EXTENDED_H
