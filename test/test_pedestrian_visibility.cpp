#include <gtest/gtest.h>
#include <cmath>
#include <limits>

#include <dynamic_gap/utils/PedestrianVisibility.h>
#include <dynamic_gap/visualization/AgentVisualizer.h>

#include "planner_test_access.h"

using dynamic_gap::isPedestrianVisible;
using dynamic_gap::kScanPedestrianRadius;
using dynamic_gap::PlannerTestAccess;
using dynamic_gap::visiblePedestrianParts;
using dynamic_gap::VisiblePedestrianPart;

namespace
{
    // rto's laser: 512 beams over the full circle, every beam open to range_max
    sensor_msgs::LaserScan openScan(const float rangeMax = 5.0f)
    {
        sensor_msgs::LaserScan scan;
        scan.angle_min = -M_PI;
        scan.angle_max = M_PI;
        scan.angle_increment = 2.0 * M_PI / 512;
        scan.range_min = 0.0f;
        scan.range_max = rangeMax;
        scan.ranges.assign(512, rangeMax);
        return scan;
    }

    int beamAt(const sensor_msgs::LaserScan & scan, const float theta)
    {
        return static_cast<int>(std::lround((theta - scan.angle_min) / scan.angle_increment)) % 512;
    }

    // something at distance range across [theta - halfWidth, theta + halfWidth]
    void block(sensor_msgs::LaserScan & scan, const float theta, const float halfWidth, const float range)
    {
        for (float t = theta - halfWidth; t <= theta + halfWidth; t += scan.angle_increment / 2)
            scan.ranges[(beamAt(scan, t) + 512) % 512] = range;
    }
}

TEST(PedestrianVisibility, OpenViewWithinRange)
{
    sensor_msgs::LaserScan scan = openScan();
    scan.ranges[beamAt(scan, 0.0f)] = 2.0f - kScanPedestrianRadius; // the beam hits the pedestrian's near edge
    EXPECT_TRUE(isPedestrianVisible(2.0f, 0.0f, scan));
}

TEST(PedestrianVisibility, BeyondRangeIsHidden)
{
    sensor_msgs::LaserScan scan = openScan(5.0f);
    EXPECT_FALSE(isPedestrianVisible(6.0f, 0.0f, scan));
    EXPECT_TRUE(isPedestrianVisible(5.1f, 0.0f, scan)); // near edge 4.8 m is within range
}

TEST(PedestrianVisibility, BehindWallIsHidden)
{
    sensor_msgs::LaserScan scan = openScan();
    const float theta = static_cast<float>(M_PI / 2);
    block(scan, theta, 0.5f, 1.0f); // a wall 1 m away to the left, wider than the pedestrian
    EXPECT_FALSE(isPedestrianVisible(0.0f, 3.0f, scan));
}

TEST(PedestrianVisibility, BehindOtherPedestrianIsHidden)
{
    sensor_msgs::LaserScan scan = openScan();
    // a nearer pedestrian 1.5 m ahead covers the far one at 4 m (it subtends a wider angle)
    block(scan, 0.0f, std::asin(kScanPedestrianRadius / 1.5f), 1.5f - kScanPedestrianRadius);
    EXPECT_FALSE(isPedestrianVisible(4.0f, 0.0f, scan));
    EXPECT_TRUE(isPedestrianVisible(1.5f, 0.0f, scan));
}

TEST(PedestrianVisibility, PartlyHiddenIsVisible)
{
    sensor_msgs::LaserScan scan = openScan();
    // a wall edge covers the left half of a pedestrian 3 m ahead; its right edge is still seen
    const float halfWidth = std::asin(kScanPedestrianRadius / 3.0f);
    block(scan, halfWidth / 2, halfWidth / 2 + 0.01f, 1.0f);
    EXPECT_TRUE(isPedestrianVisible(3.0f, 0.0f, scan));
}

TEST(PedestrianVisibility, WrapsAroundBehindTheRobot)
{
    sensor_msgs::LaserScan scan = openScan();
    // straight behind is where the scan's first and last beams meet
    block(scan, static_cast<float>(M_PI), 0.3f, 1.0f);
    EXPECT_FALSE(isPedestrianVisible(-3.0f, 0.0f, scan));
    scan = openScan();
    EXPECT_TRUE(isPedestrianVisible(-3.0f, 0.0f, scan));
}

TEST(PedestrianVisibility, ScanTimingOffsetStillVisible)
{
    sensor_msgs::LaserScan scan = openScan();
    // the scan is a little older than the pedestrian state: the pedestrian moved 5 cm away
    // from the robot since its return, so its edge now lies 5 cm beyond the beam's end
    scan.ranges[beamAt(scan, 0.0f)] = 2.0f - kScanPedestrianRadius - 0.05f;
    EXPECT_TRUE(isPedestrianVisible(2.0f, 0.0f, scan));
}

TEST(PedestrianVisibility, NoReturnCountsAsOpen)
{
    sensor_msgs::LaserScan scan = openScan();
    scan.ranges.assign(512, std::numeric_limits<float>::infinity());
    EXPECT_TRUE(isPedestrianVisible(2.0f, 1.0f, scan));
}

TEST(PedestrianVisibility, EmptyScanShowsEverything)
{
    sensor_msgs::LaserScan scan;
    EXPECT_TRUE(isPedestrianVisible(10.0f, 0.0f, scan));
}

TEST(PedestrianVisibility, PartialScanOutsideFieldOfViewIsHidden)
{
    sensor_msgs::LaserScan scan;
    scan.angle_min = -M_PI / 2;
    scan.angle_max = M_PI / 2;
    scan.angle_increment = M_PI / 180;
    scan.range_max = 5.0f;
    scan.ranges.assign(180, 5.0f);
    EXPECT_TRUE(isPedestrianVisible(2.0f, 0.0f, scan));
    EXPECT_FALSE(isPedestrianVisible(-2.0f, 0.0f, scan)); // behind a front-facing laser
}

// ---- partly hidden pedestrians: only the seen part is kept ----

namespace
{
    geometry_msgs::Point at(const double x, const double y)
    {
        geometry_msgs::Point p;
        p.x = x;
        p.y = y;
        return p;
    }

    // what the laser measures around these pedestrians, without walls
    sensor_msgs::LaserScan scanOf(const std::vector<geometry_msgs::Point> & centers, const float rangeMax = 5.0f)
    {
        sensor_msgs::LaserScan scan = openScan(rangeMax);
        for (size_t i = 0; i < scan.ranges.size(); i++)
        {
            const double angle = scan.angle_min + i * scan.angle_increment;
            for (const geometry_msgs::Point & c : centers)
            {
                const double along = c.x * std::cos(angle) + c.y * std::sin(angle);
                const double aside = c.y * std::cos(angle) - c.x * std::sin(angle);
                if (along > 0.0 && std::abs(aside) < kScanPedestrianRadius)
                    scan.ranges[i] = std::min<double>(scan.ranges[i], along - std::sqrt(std::pow(kScanPedestrianRadius, 2) - aside * aside));
            }
        }
        return scan;
    }

    double area(const VisiblePedestrianPart & part)
    {
        double sum = 0.0;
        for (size_t i = 0; i + 2 < part.triangles.size(); i += 3)
        {
            const geometry_msgs::Point & a = part.triangles[i], & b = part.triangles[i + 1], & c = part.triangles[i + 2];
            sum += 0.5 * ((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y));
        }
        return sum;
    }

    const double kDiscArea = M_PI * kScanPedestrianRadius * kScanPedestrianRadius;
}

TEST(PedestrianParts, UnobstructedIsWhole)
{
    const std::vector<geometry_msgs::Point> peds = {at(2.0, 0.0), at(-3.0, 0.0), at(0.0, 4.0)};
    for (const VisiblePedestrianPart & part : visiblePedestrianParts(peds, scanOf(peds)))
    {
        EXPECT_TRUE(part.whole);
        EXPECT_TRUE(part.triangles.empty());
    }
}

TEST(PedestrianParts, WallOverTheLeftHalfLeavesTheRightHalf)
{
    sensor_msgs::LaserScan scan = scanOf({at(3.0, 0.0)});
    for (float t = 0.001f; t < 0.5f; t += scan.angle_increment / 2)
        scan.ranges[static_cast<int>(std::ceil((t - scan.angle_min) / scan.angle_increment))] = 1.0f;

    const VisiblePedestrianPart part = visiblePedestrianParts({at(3.0, 0.0)}, scan)[0];
    ASSERT_TRUE(part.visible());
    EXPECT_FALSE(part.whole);
    for (const geometry_msgs::Point & p : part.triangles)
    {
        EXPECT_LE(p.y, 3.3 * scan.angle_increment); // right of the wall's edge, up to one beam
        EXPECT_LE(std::hypot(p.x, p.y), kScanPedestrianRadius + 1e-6); // on the pedestrian's disc
    }
    EXPECT_NEAR(0.5 * kDiscArea, area(part), 0.1 * kDiscArea);
}

TEST(PedestrianParts, NearerPedestrianCutsTheOneBehind)
{
    const std::vector<geometry_msgs::Point> peds = {at(4.0, 0.5), at(2.0, 0.0)}; // the far one sticks out to the left
    const std::vector<VisiblePedestrianPart> parts = visiblePedestrianParts(peds, scanOf(peds));
    EXPECT_TRUE(parts[1].whole);
    ASSERT_TRUE(parts[0].visible());
    EXPECT_FALSE(parts[0].whole);

    const double edge = std::asin(kScanPedestrianRadius / 2.0); // bearing of the near one's left side
    for (const geometry_msgs::Point & p : parts[0].triangles)
        EXPECT_GE(std::atan2(p.y + peds[0].y, p.x + peds[0].x), edge - openScan().angle_increment);
}

TEST(PedestrianParts, BehindATouchingPedestrianIsHidden)
{
    // the bodies nearly touch: a beam's end is within the tolerance of both only near the near one's rim
    const std::vector<geometry_msgs::Point> peds = {at(1.5, 0.0), at(2.1, 0.0)};
    const std::vector<VisiblePedestrianPart> parts = visiblePedestrianParts(peds, scanOf(peds));
    EXPECT_TRUE(parts[0].whole);
    EXPECT_FALSE(parts[1].visible());
}

TEST(PedestrianParts, BesideAWallEdgeIsHidden)
{
    // no beam that meets the pedestrian gets past the wall, the beams next to it do
    sensor_msgs::LaserScan scan = openScan();
    block(scan, 0.0f, std::asin(kScanPedestrianRadius / 3.0f), 1.0f);
    EXPECT_FALSE(visiblePedestrianParts({at(3.0, 0.0)}, scan)[0].visible());
}

TEST(PedestrianParts, NothingBeyondTheRange)
{
    const sensor_msgs::LaserScan scan = openScan(5.0f);
    const std::vector<geometry_msgs::Point> peds = {at(5.1, 0.0), at(5.4, 1.0)};
    const std::vector<VisiblePedestrianPart> parts = visiblePedestrianParts(peds, scan);
    ASSERT_TRUE(parts[0].visible());
    EXPECT_FALSE(parts[0].whole);
    for (const geometry_msgs::Point & p : parts[0].triangles)
        EXPECT_LE(std::hypot(p.x + peds[0].x, p.y + peds[0].y), 5.0 + 1e-6);
    EXPECT_FALSE(parts[1].visible());
}

TEST(PedestrianParts, WrapsAroundBehindTheRobot)
{
    sensor_msgs::LaserScan scan = scanOf({at(-3.0, 0.0)});
    for (int i = 0; i < 50; i++)
        scan.ranges[i] = 1.0f; // from straight behind towards the right (y < 0)
    const VisiblePedestrianPart part = visiblePedestrianParts({at(-3.0, 0.0)}, scan)[0];
    ASSERT_TRUE(part.visible());
    EXPECT_FALSE(part.whole);
    for (const geometry_msgs::Point & p : part.triangles)
        EXPECT_GE(p.y, -3.3 * scan.angle_increment);
    EXPECT_NEAR(0.5 * kDiscArea, area(part), 0.1 * kDiscArea);
}

TEST(PedestrianParts, CloseBehindAWallIsHidden)
{
    sensor_msgs::LaserScan scan = openScan();
    for (size_t i = 0; i < scan.ranges.size(); i++) // a wall across x = 2.58, 12 cm before the body
    {
        const double along = std::cos(scan.angle_min + i * scan.angle_increment);
        if (along > 0.6)
            scan.ranges[i] = 2.58 / along;
    }
    EXPECT_FALSE(visiblePedestrianParts({at(3.0, 0.0)}, scan)[0].visible());
}

TEST(PedestrianParts, EdgeOfAPartialFieldOfViewCuts)
{
    sensor_msgs::LaserScan scan; // front half only
    scan.angle_min = -M_PI / 2;
    scan.angle_increment = M_PI / 180;
    scan.range_max = 5.0f;
    scan.ranges.assign(181, 5.0f);
    const std::vector<VisiblePedestrianPart> parts = visiblePedestrianParts({at(0.0, 2.0), at(1.0, 2.0)}, scan);
    ASSERT_TRUE(parts[0].visible());
    EXPECT_FALSE(parts[0].whole);
    EXPECT_NEAR(0.5 * kDiscArea, area(parts[0]), 0.1 * kDiscArea);
    EXPECT_TRUE(parts[1].whole);
}

TEST(PedestrianParts, NoBeamsSeeNobody)
{
    EXPECT_FALSE(visiblePedestrianParts({at(1.0, 0.0)}, sensor_msgs::LaserScan())[0].visible());
}

// ---- the markers ----

class PedestrianMarkersTest : public ::testing::Test
{
    protected:
        void TearDown() override { ros::param::set("/viz_visible_peds_only", false); }

        visualization_msgs::MarkerArray markers(const bool visibleOnly, const boost::shared_ptr<sensor_msgs::LaserScan const> & scan)
        {
            ros::param::set("/viz_visible_peds_only", visibleOnly);
            std::map<std::string, geometry_msgs::Pose> poses;
            std::map<std::string, geometry_msgs::Vector3Stamped> vels;
            for (size_t i = 0; i < peds_.size(); i++)
            {
                poses[std::to_string(i)].position = peds_[i];
                poses[std::to_string(i)].orientation.z = 1.0;
                vels[std::to_string(i)].vector.y = 0.5;
            }
            const std::unique_ptr<dynamic_gap::AgentVisualizer> visualizer(PlannerTestAccess::makeAgentVisualizer(planner_));
            return visualizer->pedestrianHistoryMarkers(poses, vels, "rto/base_link", scan);
        }

        // in the open, partly behind it, fully behind it, out of range
        const std::vector<geometry_msgs::Point> peds_ = {at(2.0, 0.0), at(4.0, 0.5), at(4.0, 0.0), at(9.0, 0.0)};
        dynamic_gap::Planner planner_;
};

TEST_F(PedestrianMarkersTest, OffDrawsEveryDisc)
{
    const auto scan = boost::make_shared<sensor_msgs::LaserScan const>(scanOf(peds_));
    const visualization_msgs::MarkerArray drawn = markers(false, scan);
    ASSERT_EQ(4u * 6u, drawn.markers.size());
    for (const visualization_msgs::Marker & m : drawn.markers)
    {
        EXPECT_EQ(visualization_msgs::Marker::ADD, m.action);
        EXPECT_EQ(visualization_msgs::Marker::CYLINDER, m.type);
        EXPECT_TRUE(m.points.empty());
        EXPECT_FALSE(m.header.stamp.isZero());
    }
}

TEST_F(PedestrianMarkersTest, OnDrawsSeenPartsAndClearsTheRest)
{
    const auto scan = boost::make_shared<sensor_msgs::LaserScan const>(scanOf(peds_));
    const visualization_msgs::MarkerArray drawn = markers(true, scan);
    ASSERT_EQ(1u + 2u * 6u, drawn.markers.size());
    // first, so that nothing stays of a pedestrian that just became hidden
    EXPECT_EQ(visualization_msgs::Marker::DELETEALL, drawn.markers[0].action);
    for (const visualization_msgs::Marker & m : drawn.markers) // RViz clears and redraws together
        EXPECT_TRUE(m.header.stamp.isZero());
    for (size_t i = 1; i < drawn.markers.size(); i++)
    {
        const visualization_msgs::Marker & m = drawn.markers[i];
        const bool whole = i <= 6;
        EXPECT_EQ(whole ? visualization_msgs::Marker::CYLINDER : visualization_msgs::Marker::TRIANGLE_LIST, m.type);
        EXPECT_EQ(peds_[whole ? 0 : 1].x, m.pose.position.x);
        if (whole)
            continue;
        // no whole disc among the copies along the velocity either
        EXPECT_FALSE(m.points.empty());
        EXPECT_EQ(1.0, m.pose.orientation.w);
        for (const geometry_msgs::Point & p : m.points)
            EXPECT_LE(m.scale.x * std::hypot(p.x, p.y), 0.225 + 1e-6);
    }
}

TEST_F(PedestrianMarkersTest, OnWithoutAScanDrawsNobody)
{
    const visualization_msgs::MarkerArray drawn = markers(true, nullptr);
    ASSERT_EQ(1u, drawn.markers.size());
    EXPECT_EQ(visualization_msgs::Marker::DELETEALL, drawn.markers[0].action);
}
