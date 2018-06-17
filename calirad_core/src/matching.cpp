#include <calirad_core/matching.h>

using namespace calirad;
// MatchElement member functions
MatchElement::MatchElement(std::pair<int, int> index_sensor1,
                           std::pair<int, int> index_sensor2,
                           std::pair<int, int> segments) {
  _index_sensor1 = index_sensor1;
  _index_sensor2 = index_sensor2;
  _segments = segments;
};

std::pair<int, int> MatchElement::getIndexSensor1(){return _index_sensor1};
std::pair<int, int> MatchElement::getIndexSensor2(){return _index_sensor2};
std::pair<int, int> MatchElement::getIndexSegments(){return _segments};

// MatchedSegments member functions
MatchedSegments::MatchedSegments(const TrackLog &log_sensor1,
                                 const TrackLog &log_sensor2) {
  _log_sensor1 = log_sensor1;
  _log_sensor2 = log_sensor2;
};

void MatchedSegments::SimpleMatching(){
    
};