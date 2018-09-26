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

class MatchElement {
public:
  MatchElement(std::pair<int, int> index_sensor1,
               std::pair<int, int> index_sensor2, std::pair<int, int> segments);
  std::pair<int, int> getIndexSensor1();
  std::pair<int, int> getIndexSensor2();
  std::pair<int, int> getIndexSegments();

private:
  std::pair<int, int> _index_sensor1;
  std::pair<int, int> _index_sensor2;
  std::pair<int, int> _segments;
};

class MatchedSegments {
public:
  MatchedSegments();
  //   MatchedSegments(std::shared_ptr<TrackLog> log_sensor1,
  //                   std::shared_ptr<TrackLog> log_sensor2);
  void clearMatches();
  void simpleMatching(TrackLog &log_sensor1, TrackLog &log_sensor2);
  //   void addMatches(const TrackLog &log_sensor1, const TrackLog
  //   &log_sensor2);
  std::vector<MatchElement> _matches;

private:
  //   const TrackLog &_log_sensor1;
  //   const TrackLog &_log_sensor2;
};

} // namespace calirad

#endif