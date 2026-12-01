/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include "seafloor_survey.h"

#include <algorithm>
#include <queue>
#include <utility>
#include <vector>

Search::Search(Mothership &mothership)
    : mothership(mothership)
{
}

SearchResult Search::findShipwreck()
{
  const int robotCount = mothership.getRobotCount();
  std::vector<int> lastSafeSegment(robotCount, TETHER_LENGTH);

  for (const Location &abyss : mothership.getAbysses())
  {
    lastSafeSegment[abyss.robot] =
      std::min(lastSafeSegment[abyss.robot], abyss.segment - 1);
  }

  std::queue<int> robotsToSearch;
  for (int robot = 0; robot < robotCount; ++robot)
  {
    if (mothership.getRobotPosition(robot) < lastSafeSegment[robot])
    {
      robotsToSearch.push(robot);
    }
  }

  SeafloorSurvey survey(robotCount);
  std::queue<int> robotsWithDebris;
  std::vector<int> debrisTargets(robotCount, 0);
  constexpr int segmentsPerTurn = 10'000;
  constexpr int minimumSignal = 12;
  constexpr int followUpDistance = 4 * SIGNAL_RANGE;

  while (!robotsToSearch.empty() || !robotsWithDebris.empty())
  {
    const bool followingDebris = !robotsWithDebris.empty();
    auto &pending = followingDebris ? robotsWithDebris : robotsToSearch;
    const int robot = pending.front();
    pending.pop();

    int position = mothership.getRobotPosition(robot);
    const int lastSegment = lastSafeSegment[robot];
    int turnEnd = followingDebris ? std::exchange(debrisTargets[robot], 0)
                                 : std::min(position + segmentsPerTurn, lastSegment);
    if (position >= turnEnd)
    {
      continue;
    }

    mothership.switchToRobot(robot);
    const int furthestTurnEnd = std::min(turnEnd + segmentsPerTurn, lastSegment);
    int followUpEnd = 0;
    while (position < turnEnd)
    {
      const int driveDistance = std::min(MAX_SEGMENTS_PER_DRIVE, turnEnd - position);
      const DriveResult result = mothership.driveActiveRobot(driveDistance);
      position += result.segmentsMoved;

      if (result.reason == DriveStopReason::ShipwreckFound)
      {
        return SearchResult{true, Location{robot, position}};
      }
      if (result.reason == DriveStopReason::DebrisFound)
      {
        const Location debris{robot, position};
        survey.recordDebris(debris);
        if (survey.getSignalStrength(debris) >= minimumSignal)
        {
          followUpEnd = position + followUpDistance;
          turnEnd = std::max(turnEnd, std::min(followUpEnd, furthestTurnEnd));
        }
      }
    }

    if (!followingDebris && position < lastSegment)
    {
      robotsToSearch.push(robot);
    }

    if (followUpEnd > 0 && robotCount > 1)
    {
      const int left = (robot + robotCount - 1) % robotCount;
      const int right = (robot + 1) % robotCount;
      for (int neighbor : {left, right})
      {
        const int target = std::min(followUpEnd, lastSafeSegment[neighbor]);
        int &pendingTarget = debrisTargets[neighbor];
        if (target > pendingTarget && target > mothership.getRobotPosition(neighbor))
        {
          if (pendingTarget == 0)
          {
            robotsWithDebris.push(neighbor);
          }
          pendingTarget = target;
        }
      }
    }
  }

  return SearchResult{false, Location{}};
}
