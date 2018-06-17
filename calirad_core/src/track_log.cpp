#include "calirad_core/track_log.h"

using namespace calirad;

// TrackData member functions
TrackData::TrackData(){

};

TrackData::TrackData(const track_msgs::Track3 &track) {
  _pos[0] = track.pos.x;
  _pos[1] = track.pos.y;
  _pos[2] = track.pos.z;
  _vel[0] = track.vel.x;
  _vel[1] = track.vel.y;
  _vel[2] = track.vel.z;
  _acc[0] = track.acc.x;
  _acc[1] = track.acc.y;
  _acc[2] = track.acc.z;
  _id = track.id;
  _status = track.status;
};

Eigen::Vector3d TrackData::getPos() { return _pos; }
Eigen::Vector3d TrackData::getVel() { return _vel; }
Eigen::Vector3d TrackData::getAcc() { return _acc; }
int TrackData::getStatus() { return _status; }
int TrackData::getId() { return _id; }
void TrackData::setPos(double x, double y, double z) {
  _pos[0] = x;
  _pos[1] = y;
  _pos[2] = z;
}
void TrackData::setVel(double x, double y, double z) {
  _vel[0] = x;
  _vel[1] = y;
  _vel[2] = z;
}
void TrackData::setAcc(double x, double y, double z) {
  _acc[0] = x;
  _acc[1] = y;
  _acc[2] = z;
}
void TrackData::setStatus(int status) { _status = status; }
void TrackData::setId(int id) { _id = id; }

///////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////

// TrackFrame member functions.
TrackFrame::TrackFrame() { _track_number = 0; }

TrackFrame::TrackFrame(const track_msgs::Track3Array::ConstPtr &track_array) {
  _track_number = 0;
  _time = track_array->header.stamp.toSec();
  // std::cout << _time << std::endl;
  for (size_t i = 0; i < track_array->tracks.size(); i++) {
    if (track_array->tracks[i].status > 0) {
      TrackData track_data(track_array->tracks[i]);
      _track.push_back(track_data);
      _track_number++;
    }
  }
}

double TrackFrame::getTime() { return _time; }
void TrackFrame::setTime(double time) { _time = time; }
int TrackFrame::getTrackNumber() { return _track.size(); }

std::shared_ptr<TrackData> TrackFrame::getTrackPtr(int track_index) {
  try {
    return std::make_shared<TrackData>(_track.at(track_index));
  } catch (std::out_of_range &ex) {
    std::cout << "\nOut of range exception caught.\n" << ex.what() << std::endl;
  }
}

///////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////

// TrackLog member functions.
TrackLog::TrackLog(std::string subscribed_topic) {
  sub_ = n_.subscribe(subscribed_topic.c_str(), 1000, &TrackLog::trackCallback,
                      this);
}

int TrackLog::getFrameNumber() { return _frame.size(); }

std::shared_ptr<TrackFrame> TrackLog::getFramePtr(int frame_index) {
  try {
    return std::make_shared<TrackFrame>(_frame.at(frame_index));
  } catch (std::out_of_range &ex) {
    std::cout << "\nOut of range exception caught.\n" << ex.what() << std::endl;
  }
}

void TrackLog::trackCallback(
    const track_msgs::Track3Array::ConstPtr &tracks_msg) {
  _last_frame_timestamp = track_msgs.header.stamp.toSec();
  TrackFrame track_frame(tracks_msg);
  if (track_frame.getTrackNumber()) {
    int frame_index = getFrameNumber();
    _frame.push_back(track_frame);
    updateSegments(track_frame, frame_index);
  }
  manageSegments();
}

void TrackLog::updateSegments(const TrackFrame &track_frame, int frame_index) {
  for (size_t i = 0; i < track_frame.getTrackNumber(); i++) {
    std::shared_ptr<TrackData> current_track =
        track_frame.getTrackPtr(i) int track_id = current_track->getId();
    // if track with unique_id is not in the map of active segments, initialize
    // segment
    try {
      _active_segments.at(track_id).linkTrackData(*current_track, frame_index,
                                                  i, track_frame.getTime());
    } catch (std::out_of_range &ex) {
      Segment new_segment(*current_track, frame_index, i,
                          track_frame.getTime());
      _active_segments.insert({track_id, new_segment});
    }
  }
};

void TrackLog::manageSegments() {
  for (auto it = _active_segments.cbegin(); it != _active_segments.cend();) {
    double time_diff = _last_frame_timestamp - it->first.getEndTime();
    double segment_length = it->first.getEndTime() - it->first.getStartTime()

                                                         bool segment_timeout =
                                time_diff > CALIRAD_SEGMENT_TIMEOUT;
    bool segment_too_long = segment_length > CALIRAD_SEGMENT_MAX_DURATION;

    if (segment_timeout || segment_too_long) {
      _segments.push_back(it->first);
      _active_segments.erase(it++);
    } else {
      ++it;
    }
  }
};

///////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////

// Segment member functions.

Segment::Segment(const TrackData &track_data, const int frame_index,
                 const int track_index, double frame_time) {
  _start_time = _end_time = frame_time;
  _length = 1;
  _frame_track_index = std::make_pair(frame_index, track_index);
  _id = track_data.getID();
  _is_active = true;
}

void Segment::linkTrackData(const TrackData &track_data, const int frame_index,
                            const int track_index, double frame_time) {
  _end_time = frame_time;
  _length++;
  _frame_track_index.push_back(std::make_pair(frame_index, track_index));
}

double getStartTime() { return _start_time; }
double getEndTime() { return _end_time; }
