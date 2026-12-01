/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#include "seafloor_survey.h"

#include <algorithm>

SeafloorSurvey::SeafloorSurvey(int robotCount)
    : debrisByRobot(robotCount)
{
}

void SeafloorSurvey::recordDebris(Location location)
{
  auto &segments = debrisByRobot[location.robot];
  if (segments.empty() || segments.back() != location.segment)
  {
    segments.push_back(location.segment);
  }
}

int SeafloorSurvey::getSignalStrength(Location location) const
{
  const int firstSegment = location.segment - SIGNAL_RANGE;
  const int lastSegment = location.segment + SIGNAL_RANGE;
  const auto countNearby = [&](int robot) {
    const auto &segments = debrisByRobot[robot];
    const auto first = std::lower_bound(segments.begin(), segments.end(), firstSegment);
    const auto last = std::upper_bound(first, segments.end(), lastSegment);
    return static_cast<int>(last - first);
  };

  const int robotCount = static_cast<int>(debrisByRobot.size());
  int signal = countNearby(location.robot);
  if (robotCount > 1)
  {
    signal += countNearby((location.robot + 1) % robotCount);
  }
  if (robotCount > 2)
  {
    signal += countNearby((location.robot + robotCount - 1) % robotCount);
  }
  return signal;
}
