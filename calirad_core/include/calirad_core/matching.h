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