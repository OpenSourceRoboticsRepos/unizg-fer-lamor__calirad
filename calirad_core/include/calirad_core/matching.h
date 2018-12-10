/**
 *  This file is a part of calirad.
 *
 *  Copyright (C) 2018 Juraj Persic, University of Zagreb Faculty of Electrical
 Engineering and Computing

 *  calirad is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef CALRAD_MATCHING_H
#define CALRAD_MATCHING_H

#include <calirad_core/track_log.h>
#include <unordered_map>
#include <utility>
#include <vector>

namespace calirad {
#define CALIRAD_MATCH_TIME_DIFF_THRESHOLD 0.05

/** \brief Class that handles tasks: data collection, calibration.
*
Scheduler is a class which implements subscribers to sensors that log the data
using the TrackLog class.
Additionally, it uses ros::Timer to periodically perform calibration on
available data.
Finally, it exports the resut of calibration through tf2::Transform.
*/
class MatchElement {
public:
  MatchElement(std::pair<int, int> index_sensor1,
               std::pair<int, int> index_sensor2, std::pair<int, int> segments);
  std::pair<int, int> getIndexSensor1();
  std::pair<int, int> getIndexSensor2();
  std::pair<int, int> getIndexSegments();

private:
  std::pair<int, int> index_sensor1_;
  std::pair<int, int> index_sensor2_;
  std::pair<int, int> segments_;
};

/** \brief Class that matches Segments.
*
MatchedSegments class creates matches between segments through a number of
possible algorithms: simpleMatching(), simpleGPMatching(),...
*/
class MatchedSegments {
public:
  MatchedSegments();
  void clearMatches();
  /**
  Method simpleMatching() creates matching by assuming zero time-delay and
  connects sensor reading to first closest correspondence.
  */
  void simpleMatching(TrackLog &log_sensor1, TrackLog &log_sensor2);
  void simpleGPMatching(TrackLog &log_sensor1, TrackLog &log_sensor2);
  std::vector<MatchElement> matches_;

private:
};

} // namespace calirad

#endif