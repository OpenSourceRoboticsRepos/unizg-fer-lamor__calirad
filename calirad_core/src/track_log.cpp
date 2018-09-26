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

Eigen::Vector3d TrackData::getPos() const { return _pos; }
Eigen::Vector3d TrackData::getVel() const { return _vel; }
Eigen::Vector3d TrackData::getAcc() const { return _acc; }
int TrackData::getStatus() const { return _status; }
int TrackData::getId() const { return _id; }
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

std::shared_ptr<TrackData>
TrackLog::getTrackPtr(std::pair<int, int> frame_track_index) {
  std::shared_ptr<TrackFrame> chosen_frame;
  try {
    chosen_frame =
        std::make_shared<TrackFrame>(_frame.at(frame_track_index.first));
  } catch (std::out_of_range &ex) {
    std::cout << "\nOut of range exception caught.\n" << ex.what() << std::endl;
  }

  return chosen_frame->getTrackPtr(frame_track_index.second);
}

std::shared_ptr<TrackFrame> TrackLog::getFramePtr(int frame_index) {
  try {
    return std::make_shared<TrackFrame>(_frame.at(frame_index));
  } catch (std::out_of_range &ex) {
    std::cout << "\nOut of range exception caught Frame.\n"
              << ex.what() << std::endl;
  }
}

int TrackLog::getSegmentNumber() { return _segments.size(); }

std::shared_ptr<Segment> TrackLog::getSegmentPtr(int segment_index) {
  try {
    return std::make_shared<Segment>(_segments.at(segment_index));
  } catch (std::out_of_range &ex) {
    std::cout << "\nOut of range exception caught Segment.\n"
              << ex.what() << std::endl;
  }
}

std::string TrackLog::getFrameId(){ return _frame_id;}

void TrackLog::trackCallback(
    const track_msgs::Track3Array::ConstPtr &tracks_msg) {
  _last_frame_timestamp = tracks_msg->header.stamp.toSec();
  TrackFrame track_frame(tracks_msg);
  if (track_frame.getTrackNumber()) {
    int frame_index = getFrameNumber();
    _frame.push_back(track_frame);
    updateSegments(track_frame, frame_index);
  }
  manageSegments();
}

void TrackLog::updateSegments(TrackFrame &track_frame, int frame_index) {
  // std::cout << "frame idx: " << frame_index
  //           << ", numberOfTracks: " << track_frame.getTrackNumber()
  //           << std::endl;
  for (int i = 0; i < track_frame.getTrackNumber(); i++) {
    std::shared_ptr<TrackData> current_track = track_frame.getTrackPtr(i);
    int track_id = current_track->getId();
    // if track with unique_id is not in the map of active segments, initialize
    // segment
    try {
      _active_segments.at(track_id).linkTrackData(*current_track, frame_index,
                                                  i, track_frame.getTime());
    } catch (std::out_of_range &ex) {
      std::cout << "New segment initiated in updateSegments()." << std::endl;
      Segment new_segment(*current_track, frame_index, i,
                          track_frame.getTime());
      _active_segments.insert({track_id, new_segment});
    }
  }
};

void TrackLog::manageSegments() {
  for (auto it = _active_segments.cbegin(); it != _active_segments.cend();) {
    double time_diff = _last_frame_timestamp - it->second.getEndTime();
    double segment_length = it->second.getEndTime() - it->second.getStartTime();

    bool segment_timeout = time_diff > CALIRAD_SEGMENT_TIMEOUT;
    bool segment_too_long = segment_length > CALIRAD_SEGMENT_MAX_DURATION;

    if (segment_timeout || segment_too_long) {
      _segments.push_back(it->second);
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
  _frame_track_index.push_back(std::make_pair(frame_index, track_index));
  _id = track_data.getId();
  _is_active = true;
}

void Segment::linkTrackData(const TrackData &track_data, const int frame_index,
                            const int track_index, double frame_time) {
  _end_time = frame_time;
  _length++;
  _frame_track_index.push_back(std::make_pair(frame_index, track_index));
}

double Segment::getStartTime() const { return _start_time; }
double Segment::getEndTime() const { return _end_time; }

std::pair<int, int> Segment::getFrameTrackIndex(int frame_track_index) const {
  // std::cout << "Index: " << frame_track_index
  //           << ", Size: " << _frame_track_index.size() << std::endl;
  try {
    std::pair<int, int> return_value;
    return_value = _frame_track_index.at(frame_track_index);
    // std::cout << return_value.first << "," << return_value.second <<  std::endl; 
    return return_value;
   
  } catch (std::out_of_range &ex) {
    std::cout << "\nOut of range exception caught Segment FrameTrack.\n"
              << ex.what() << std::endl;
  }
}

int Segment::getSegmentLength() const { return _frame_track_index.size(); }
int Segment::getId() const { return _id; };

