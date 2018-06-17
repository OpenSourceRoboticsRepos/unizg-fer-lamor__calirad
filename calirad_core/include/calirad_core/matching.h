#ifndef CALRAD_MATCHING_H
#define CALRAD_MATCHING_H

#include <unordered_map>
#include <utility>
#include <vector>

namespace calirad {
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
  MatchedSegments(const TrackLog &log_sensor1, const TrackLog &log_sensor2);
  void SimpleMatching();
  std::vector<MatchElement> matches;

private:
 const TrackLog& _log_sensor1;
 const TrackLog& _log_sensor2;
};

} // namespace calirad

#endif