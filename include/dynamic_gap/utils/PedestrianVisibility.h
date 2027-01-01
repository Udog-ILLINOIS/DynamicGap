#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include <geometry_msgs/Point.h>
#include <sensor_msgs/LaserScan.h>

namespace dynamic_gap
{
    // Pedestrian body radius in the laser scan (ends 0.30 m before a pedestrian's center)
    constexpr float kScanPedestrianRadius = 0.30f;

    inline bool isPedestrianVisible(const float x, const float y,
                                    const sensor_msgs::LaserScan & scan,
                                    const float pedRadius = kScanPedestrianRadius,
                                    const float tolerance = 0.1f)
    {
        const int numBeams = static_cast<int>(scan.ranges.size());
        if (numBeams == 0 || !(scan.angle_increment > 0.0f))
            return true;

        const float dist = std::hypot(x, y);
        if (dist <= pedRadius)
            // overlaps the robot
            return true;

        const float nearEdge = dist - pedRadius;
        if (nearEdge > scan.range_max)
            // out of range
            return false;

        const float theta = std::atan2(y, x);
        const float halfWidth = std::asin(std::min(1.0f, pedRadius / dist));

        // a scan covering the full circle wraps around, otherwise beams outside it do not exist
        const float coverage = scan.angle_increment * numBeams;
        const bool fullCircle = coverage >= 2.0f * static_cast<float>(M_PI) - 1e-3f;

        const int lo = static_cast<int>(std::floor((theta - halfWidth - scan.angle_min) / scan.angle_increment));
        const int hi = static_cast<int>(std::ceil((theta + halfWidth - scan.angle_min) / scan.angle_increment));

        for (int i = lo; i <= hi; i++)
        {
            int idx = i;
            if (fullCircle)
                idx = ((i % numBeams) + numBeams) % numBeams;
            else if (idx < 0 || idx >= numBeams)
                continue;

            float range = scan.ranges[idx];
            if (!std::isfinite(range))
                range = scan.range_max;

            if (range >= nearEdge - tolerance)
                return true;
        }

        // every beam towards it falls short, occluded
        return false;
    }

    /**
    * \brief The part of one pedestrian's disc that the scan sees
    */
    struct VisiblePedestrianPart
    {
        bool whole = false; /**< every beam towards the pedestrian reaches it */
        std::vector<geometry_msgs::Point> triangles; /**< if only partly seen: its visible part, three corners
                                                          per triangle, relative to the pedestrian's center */

        bool visible() const { return whole || !triangles.empty(); }
    };

    /**
    * \brief Cut every pedestrian's disc down to the beams that reach it
    *
    * A beam reaches a pedestrian if it meets no other pedestrian first and its measured range does not
    * end before the pedestrian (a wall). Nothing beyond the scan's range_max is kept. A scan without
    * beams sees nobody.
    *
    * \param centers pedestrian centers in the scan's frame
    * \param scan laser scan
    * \param pedRadius pedestrian body radius in the scan
    * \param tolerance how far before the pedestrian a beam may end and still count (scan and
    *        pedestrian states are not from the same instant). Somebody closer than this behind a
    *        wall would be drawn
    * \return one entry per center
    */
    inline std::vector<VisiblePedestrianPart> visiblePedestrianParts(const std::vector<geometry_msgs::Point> & centers,
                                                                     const sensor_msgs::LaserScan & scan,
                                                                     const double pedRadius = kScanPedestrianRadius,
                                                                     const double tolerance = 0.1)
    {
        std::vector<VisiblePedestrianPart> parts(centers.size());

        const int numBeams = static_cast<int>(scan.ranges.size());
        if (numBeams == 0 || !(scan.angle_increment > 0.0f))
            return parts;

        // where a ray from the sensor at this angle enters and leaves a pedestrian (false: it misses)
        const auto cross = [pedRadius](const geometry_msgs::Point & center, const double angle, double & enter, double & leave)
        {
            const double along = center.x * std::cos(angle) + center.y * std::sin(angle);
            const double aside = center.y * std::cos(angle) - center.x * std::sin(angle);
            const double halfChordSq = pedRadius * pedRadius - aside * aside;
            if (along <= 0.0 || halfChordSq < 0.0)
                return false;
            enter = along - std::sqrt(halfChordSq);
            leave = along + std::sqrt(halfChordSq);
            return true;
        };

        std::vector<size_t> candidates;
        for (size_t p = 0; p < centers.size(); p++)
        {
            if (std::hypot(centers[p].x, centers[p].y) <= pedRadius)
                parts[p].whole = true; // overlaps the robot
            else if (isPedestrianVisible(centers[p].x, centers[p].y, scan, pedRadius, tolerance))
                candidates.push_back(p); // the others are out of range, or fully behind something nearer
        }

        std::vector<int> beamsTowards(centers.size(), 0), beamsReaching(centers.size(), 0);
        for (int i = 0; i < numBeams; i++)
        {
            const double angle = scan.angle_min + i * static_cast<double>(scan.angle_increment);

            bool anyHit = false;
            size_t nearest = 0;
            double nearestEnter = 0.0;
            for (const size_t p : candidates)
            {
                double enter, leave;
                if (!cross(centers[p], angle, enter, leave))
                    continue;
                beamsTowards[p]++;
                if (!anyHit || enter < nearestEnter)
                {
                    anyHit = true;
                    nearest = p;
                    nearestEnter = enter;
                }
            }
            if (!anyHit)
                continue;

            const double range = std::isfinite(scan.ranges[i]) ? scan.ranges[i] : scan.range_max;
            if (nearestEnter > scan.range_max || range < nearestEnter - tolerance)
                continue;
            beamsReaching[nearest]++;

            // the strip of the disc within half a beam to either side
            const geometry_msgs::Point & center = centers[nearest];
            const double dist = std::hypot(center.x, center.y);
            const double theta = std::atan2(center.y, center.x);
            const double halfWidth = std::asin(pedRadius / dist);
            const double offset = std::remainder(angle - theta, 2.0 * M_PI);

            geometry_msgs::Point corners[2][2]; // [right, left][near, far]
            for (int side = 0; side < 2; side++)
            {
                const double edge = offset + (side == 0 ? -0.5 : 0.5) * scan.angle_increment;
                const double edgeAngle = theta + std::max(-halfWidth, std::min(halfWidth, edge));
                double enter, leave;
                if (!cross(center, edgeAngle, enter, leave))
                    enter = leave = std::sqrt(dist * dist - pedRadius * pedRadius); // tangent, rounded to a miss
                enter = std::min(enter, static_cast<double>(scan.range_max));
                leave = std::min(leave, static_cast<double>(scan.range_max));

                corners[side][0].x = enter * std::cos(edgeAngle) - center.x;
                corners[side][0].y = enter * std::sin(edgeAngle) - center.y;
                corners[side][1].x = leave * std::cos(edgeAngle) - center.x;
                corners[side][1].y = leave * std::sin(edgeAngle) - center.y;
            }
            for (const geometry_msgs::Point & corner : {corners[0][0], corners[0][1], corners[1][1],
                                                        corners[0][0], corners[1][1], corners[1][0]})
                parts[nearest].triangles.push_back(corner);
        }

        for (const size_t p : candidates)
        {
            const double farEdge = std::hypot(centers[p].x, centers[p].y) + pedRadius;
            // at least this many beams point at it unless it sticks out of a partial field of view
            const double width = 2.0 * std::asin(pedRadius / (farEdge - pedRadius)) / scan.angle_increment;
            const bool inFieldOfView = beamsTowards[p] + 1 >= width;
            if (beamsReaching[p] > 0 && beamsReaching[p] == beamsTowards[p] && inFieldOfView && farEdge <= scan.range_max)
            {
                parts[p].whole = true;
                parts[p].triangles.clear();
            }
        }

        return parts;
    }
}
