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

#include <gtest/gtest.h>

namespace
{
    // Straight crossing over a wall at y = 0 running along X, cross dir +Y.
    NavmeshOverlayPatch MakePatch(float halfLen = 16.0f)
    {
        NavmeshOverlayPatch patch;
        patch.Map = 571;
        patch.Entry = 190219;
        patch.State = NavmeshOverlayState::Destroyed;
        patch.Wall = G3D::Vector3(0.0f, 0.0f, 0.0f);
        patch.CrossDir = G3D::Vector3(0.0f, 1.0f, 0.0f);
        patch.HalfLen = halfLen;
        patch.AnchorA = G3D::Vector3(0.0f, -16.0f, 0.0f);
        patch.AnchorB = G3D::Vector3(0.0f, 16.0f, 0.0f);
        patch.Points = {
            G3D::Vector3(0.0f, -16.0f, 0.0f),
            G3D::Vector3(0.0f, -2.0f, 1.0f),
            G3D::Vector3(0.0f, 2.0f, 1.0f),
            G3D::Vector3(0.0f, 16.0f, 0.0f),
        };
        return patch;
    }

    // Legs are trivial straight lines so the splice shape is the only variable.
    bool StraightLeg(G3D::Vector3 const& from, G3D::Vector3 const& to, Movement::PointsArray& out)
    {
        out.clear();
        out.push_back(from);
        out.push_back(to);
        return true;
    }
}  // namespace

TEST(NavmeshOverlayTest, SideSignFollowsCrossDir)
{
    NavmeshOverlayPatch patch = MakePatch();
    EXPECT_EQ(NavmeshOverlayMgr::Side(patch, G3D::Vector3(5.0f, 3.0f, 0.0f)), 1);
    EXPECT_EQ(NavmeshOverlayMgr::Side(patch, G3D::Vector3(5.0f, -3.0f, 0.0f)), -1);
}

TEST(NavmeshOverlayTest, BridgesFollowsEndpointSides)
{
    NavmeshOverlayPatch patch = MakePatch();
    // Opposite sides of the wall line.
    EXPECT_TRUE(NavmeshOverlayMgr::Bridges(patch, G3D::Vector3(4.0f, -10.0f, 0.0f),
        G3D::Vector3(4.0f, 10.0f, 0.0f)));
    // Far along the line but still opposite sides: bridges, because the legal
    // route curves to the gap instead of following the straight line.
    EXPECT_TRUE(NavmeshOverlayMgr::Bridges(patch, G3D::Vector3(60.0f, -10.0f, 0.0f),
        G3D::Vector3(60.0f, 10.0f, 0.0f)));
    // Same side: never bridges.
    EXPECT_FALSE(NavmeshOverlayMgr::Bridges(patch, G3D::Vector3(4.0f, -10.0f, 0.0f),
        G3D::Vector3(4.0f, -4.0f, 0.0f)));
}

TEST(NavmeshOverlayTest, OrientedFlipsPolylineToQueryDirection)
{
    NavmeshOverlayPatch patch = MakePatch();
    G3D::Vector3 near{};
    G3D::Vector3 far{};
    bool reversed = false;

    EXPECT_TRUE(NavmeshOverlayMgr::Oriented(patch, G3D::Vector3(4.0f, -10.0f, 0.0f),
        G3D::Vector3(4.0f, 10.0f, 0.0f), near, far, reversed));
    EXPECT_FALSE(reversed);
    EXPECT_EQ(near.y, -16.0f);
    EXPECT_EQ(far.y, 16.0f);

    EXPECT_TRUE(NavmeshOverlayMgr::Oriented(patch, G3D::Vector3(4.0f, 10.0f, 0.0f),
        G3D::Vector3(4.0f, -10.0f, 0.0f), near, far, reversed));
    EXPECT_TRUE(reversed);
    EXPECT_EQ(near.y, 16.0f);
    EXPECT_EQ(far.y, -16.0f);
}

TEST(NavmeshOverlayTest, CategoryForStateMapsFactionOffsets)
{
    NavmeshOverlayState state = NavmeshOverlayState::Damaged;

    EXPECT_FALSE(NavmeshOverlayMgr::CategoryForState(0, state));   // NONE
    EXPECT_FALSE(NavmeshOverlayMgr::CategoryForState(1, state));   // neutral intact
    EXPECT_TRUE(NavmeshOverlayMgr::CategoryForState(2, state));
    EXPECT_EQ(state, NavmeshOverlayState::Damaged);
    EXPECT_TRUE(NavmeshOverlayMgr::CategoryForState(3, state));
    EXPECT_EQ(state, NavmeshOverlayState::Destroyed);
    EXPECT_FALSE(NavmeshOverlayMgr::CategoryForState(4, state));   // horde intact
    EXPECT_TRUE(NavmeshOverlayMgr::CategoryForState(8, state));    // alliance damaged
    EXPECT_EQ(state, NavmeshOverlayState::Damaged);
    EXPECT_TRUE(NavmeshOverlayMgr::CategoryForState(9, state));    // alliance destroyed
    EXPECT_EQ(state, NavmeshOverlayState::Destroyed);
}

TEST(NavmeshOverlayTest, BuildRouteSplicesLegsAndClipsToQuerySpan)
{
    NavmeshOverlayPatch patch = MakePatch();
    std::vector<NavmeshOverlayPatch const*> patches{&patch};

    // Full crossing: leg + clipped patch polyline + leg.
    Movement::PointsArray route;
    EXPECT_TRUE(NavmeshOverlayMgr::BuildRoute(G3D::Vector3(4.0f, -20.0f, 0.0f),
        G3D::Vector3(4.0f, 20.0f, 0.0f), patches, StraightLeg, route));
    ASSERT_GE(route.size(), 4u);
    EXPECT_FLOAT_EQ(route.front().y, -20.0f);
    EXPECT_FLOAT_EQ(route.back().y, 20.0f);
    // The patch midpoint (x = 0 wall crossing) is on the route.
    bool sawMid = false;
    for (auto const& p : route)
        sawMid = sawMid || std::fabs(p.x) < 1e-4f && p.y > -2.0f && p.y < 2.0f;
    EXPECT_TRUE(sawMid);

    // Endpoint inside the span: the route stops at the nearest polyline point instead of
    // backtracking out to the anchor, and no second patch leg is appended.
    Movement::PointsArray clipped;
    EXPECT_TRUE(NavmeshOverlayMgr::BuildRoute(G3D::Vector3(4.0f, -20.0f, 0.0f),
        G3D::Vector3(1.0f, 0.5f, 0.0f), patches, StraightLeg, clipped));
    EXPECT_FLOAT_EQ(clipped.back().y, 0.5f);

    // Nothing bridges: no route.
    Movement::PointsArray none;
    EXPECT_FALSE(NavmeshOverlayMgr::BuildRoute(G3D::Vector3(60.0f, -20.0f, 0.0f),
        G3D::Vector3(60.0f, 20.0f, 0.0f), patches, StraightLeg, none));
}
