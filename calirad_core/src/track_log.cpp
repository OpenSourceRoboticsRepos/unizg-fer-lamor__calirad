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
  pos_[0] = track.pos.x;
  pos_[1] = track.pos.y;
  pos_[2] = track.pos.z;
  vel_[0] = track.vel.x;
  vel_[1] = track.vel.y;
  vel_[2] = track.vel.z;
  acc_[0] = track.acc.x;
  acc_[1] = track.acc.y;
  acc_[2] = track.acc.z;
  id_ = track.id;
  status_ = track.status;
};
TrackData::TrackData(const track_msgs::Track3 &track, const double frame_time) {
  pos_[0] = track.pos.x;
  pos_[1] = track.pos.y;
  pos_[2] = track.pos.z;
  vel_[0] = track.vel.x;
  vel_[1] = track.vel.y;
  vel_[2] = track.vel.z;
  acc_[0] = track.acc.x;
  acc_[1] = track.acc.y;
  acc_[2] = track.acc.z;
  id_ = track.id;
  status_ = track.status;
  time_ = frame_time;
};

Eigen::Vector3d TrackData::getPos() const { return pos_; }
Eigen::Vector3d TrackData::getVel() const { return vel_; }
Eigen::Vector3d TrackData::getAcc() const { return acc_; }
double TrackData::getTime() const { return time_; }
int TrackData::getStatus() const { return status_; }
int TrackData::getId() const { return id_; }
void TrackData::setPos(double x, double y, double z) {
  pos_[0] = x;
  pos_[1] = y;
  pos_[2] = z;
}
void TrackData::setVel(double x, double y, double z) {
  vel_[0] = x;
  vel_[1] = y;
  vel_[2] = z;
}
void TrackData::setAcc(double x, double y, double z) {
  acc_[0] = x;
  acc_[1] = y;
  acc_[2] = z;
}
void TrackData::setStatus(int status) { status_ = status; }
void TrackData::setTime(double frame_time) { time_ = frame_time; }
void TrackData::setId(int id) { id_ = id; }

///////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////

// TrackFrame member functions.
TrackFrame::TrackFrame() { track_number_ = 0; }

TrackFrame::TrackFrame(const track_msgs::Track3Array::ConstPtr &track_array) {
  track_number_ = 0;
  time_ = track_array->header.stamp.toSec();
  for (size_t i = 0; i < track_array->tracks.size(); i++) {
    if (track_array->tracks[i].status > 0) {
      TrackData track_data(track_array->tracks[i], time_);
      track_.push_back(track_data);
      track_number_++;
    }
  }
}

double TrackFrame::getTime() { return time_; }
void TrackFrame::setTime(double time) { time_ = time; }
int TrackFrame::getTrackNumber() { return track_.size(); }

std::shared_ptr<TrackData> TrackFrame::getTrackPtr(int track_index) {
  try {
    return std::make_shared<TrackData>(track_.at(track_index));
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

int TrackLog::getFrameNumber() { return frame_.size(); }

std::shared_ptr<TrackData>
TrackLog::getTrackPtr(std::pair<int, int> frame_track_index) {
  std::shared_ptr<TrackFrame> chosenframe_;
  try {
    chosenframe_ =
        std::make_shared<TrackFrame>(frame_.at(frame_track_index.first));
  } catch (std::out_of_range &ex) {
    std::cout << "\nOut of range exception caught.\n" << ex.what() << std::endl;
  }

  return chosenframe_->getTrackPtr(frame_track_index.second);
}

std::shared_ptr<TrackFrame> TrackLog::getFramePtr(int frame_index) {
  try {
    return std::make_shared<TrackFrame>(frame_.at(frame_index));
  } catch (std::out_of_range &ex) {
    std::cout << "\nOut of range exception caught Frame.\n"
              << ex.what() << std::endl;
  }
}

int TrackLog::getSegmentNumber() { return segments_.size(); }

std::shared_ptr<Segment> TrackLog::getSegmentPtr(int segment_index) {
  try {
    return std::make_shared<Segment>(segments_.at(segment_index));
  } catch (std::out_of_range &ex) {
    std::cout << "\nOut of range exception caught Segment.\n"
              << ex.what() << std::endl;
  }
}

std::string TrackLog::getFrameId() { return frame_id_; }

void TrackLog::trackCallback(
    const track_msgs::Track3Array::ConstPtr &tracks_msg) {
  last_frame_timestamp_ = tracks_msg->header.stamp.toSec();
  TrackFrame track_frame(tracks_msg);
  if (track_frame.getTrackNumber()) {
    int frame_index = getFrameNumber();
    frame_.push_back(track_frame);
    updateSegments(track_frame, frame_index);
  }
  manageSegments();
}

void TrackLog::updateSegments(TrackFrame &track_frame, int frame_index) {
  for (int i = 0; i < track_frame.getTrackNumber(); i++) {
    std::shared_ptr<TrackData> current_track = track_frame.getTrackPtr(i);
    int track_id = current_track->getId();
    // if track with uniqueid_ is not in the map of active segments, initialize
    // segment
    try {
      // active_segments_.at(track_id).linkTrackData(
      //     *current_track, frame_index, i,
      //     track_frame.getTime()); // probably redundant
      active_segments_.at(track_id).linkTrackData(current_track);
    } catch (std::out_of_range &ex) {
      std::cout << "New segment initiated in updateSegments()." << std::endl;
      Segment new_segment(current_track);
      active_segments_.insert({track_id, new_segment});
    }
  }
};

void TrackLog::manageSegments() {
  for (auto it = active_segments_.cbegin(); it != active_segments_.cend();) {
    double time_diff = last_frame_timestamp_ - it->second.getEndTime();
    double segment_length = it->second.getEndTime() - it->second.getStartTime();

    bool segment_timeout = time_diff > CALIRAD_SEGMENT_TIMEOUT;
    bool segment_too_long = segment_length > CALIRAD_SEGMENT_MAX_DURATION;

    if (segment_timeout || segment_too_long) {
      Segment current_segment = it->second;
      current_segment.GPRegression();
      segments_.push_back(current_segment);
      active_segments_.erase(it++);
    } else {
      ++it;
    }
  }
};

///////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////

// Segment member functions.

// Segment::Segment(const TrackData &track_data, const int frame_index,
//                  const int track_index, double frame_time) {
//   start_time_ = end_time_ = frame_time;
//   length_ = 1;
//   frame_track_index_.push_back(std::make_pair(frame_index, track_index));
//   id_ = track_data.getId();
//   is_active_ = true;
// }  old
Segment::Segment(const std::shared_ptr<TrackData> track_data_ptr) {
  start_time_ = end_time_ = track_data_ptr->getTime();
  length_ = 1;
  id_ = track_data_ptr->getId();
  is_active_ = true;
  track_data_ptr_.push_back(track_data_ptr);
}
// double Segment::getMeasurementTime(const int index) {
//   double measurement_time = gp_regression_.getMeasurementTime(index);
//   return measurement_time;
// };

// void Segment::linkTrackData(const TrackData &track_data, const int
// frame_index,
//                             const int track_index, double frame_time) {
//   end_time_ = frame_time;
//   length_++;
//   frame_track_index_.push_back(std::make_pair(frame_index, track_index));
// }  // old, to remove

void Segment::linkTrackData(const std::shared_ptr<TrackData> track_data_ptr) {
  end_time_ = track_data_ptr->getTime();
  length_++;
  // frame_track_index_.push_back(std::make_pair(frame_index, track_index)); //
  // old
  track_data_ptr_.push_back(track_data_ptr);
}

double Segment::getStartTime() const { return start_time_; }
double Segment::getEndTime() const { return end_time_; }
double Segment::getMeasurementTime(const int index) {
  return gp_regression_.getMeasurementTime(index);
}

std::pair<int, int> Segment::getFrameTrackIndex(int frame_track_index) const {
  try {
    std::pair<int, int> return_value;
    return_value = frame_track_index_.at(frame_track_index);
    return return_value;

  } catch (std::out_of_range &ex) {
    std::cout << "\nOut of range exception caught Segment FrameTrack.\n"
              << ex.what() << std::endl;
  }
}

int Segment::getSegmentLength() const { return track_data_ptr_.size(); }
int Segment::getId() const { return id_; };

void Segment::GPRegression() {
  auto start = std::chrono::high_resolution_clock::now();
  Eigen::MatrixXd measurement;
  double frame_time = 0;
  int segment_length = getSegmentLength();
  gp_regression_.setN(segment_length);

  for (size_t i = 0; i < segment_length; i++) {
    measurement = track_data_ptr_[i]->getPos();
    frame_time = track_data_ptr_[i]->getTime();
    gp_regression_.addMeasurement(measurement, frame_time);
  }

  std::chrono::duration<double> elapsed_mid;
  auto check_mid_start = std::chrono::high_resolution_clock::now();
  auto check_1 = std::chrono::high_resolution_clock::now();

  gp_regression_.constructAinv();
  auto check_mid_end = std::chrono::high_resolution_clock::now();
  elapsed_mid = check_mid_end - check_mid_start;
  check_mid_start = check_mid_end;
  std::cout << "Matrix time: " << elapsed_mid.count() << " , ";

  gp_regression_.constructC();
  check_mid_end = std::chrono::high_resolution_clock::now();
  elapsed_mid = check_mid_end - check_mid_start;
  check_mid_start = check_mid_end;
  std::cout << "Matrix time: " << elapsed_mid.count() << " , ";

  gp_regression_.constructRinv();
  check_mid_end = std::chrono::high_resolution_clock::now();
  elapsed_mid = check_mid_end - check_mid_start;
  check_mid_start = check_mid_end;
  std::cout << "Matrix time: " << elapsed_mid.count() << " , ";

  gp_regression_.constructQinv();
  check_mid_end = std::chrono::high_resolution_clock::now();
  elapsed_mid = check_mid_end - check_mid_start;
  check_mid_start = check_mid_end;
  std::cout << "Matrix time: " << elapsed_mid.count() << " , ";

  gp_regression_.constructXprior();
  check_mid_end = std::chrono::high_resolution_clock::now();
  elapsed_mid = check_mid_end - check_mid_start;
  check_mid_start = check_mid_end;
  std::cout << "Matrix time: " << elapsed_mid.count() << " , ";

  gp_regression_.constructPpriorInv();
  check_mid_end = std::chrono::high_resolution_clock::now();
  elapsed_mid = check_mid_end - check_mid_start;
  check_mid_start = check_mid_end;
  std::cout << "Matrix time: " << elapsed_mid.count() << "\n";

  auto check_2 = std::chrono::high_resolution_clock::now();
  gp_regression_.calculateXposterior();
  auto end = std::chrono::high_resolution_clock::now();

  std::chrono::duration<double> elapsed_measurements = check_1 - start;
  std::chrono::duration<double> elapsed_matrices = check_2 - check_1;
  std::chrono::duration<double> elapsed_posterior = end - check_2;
  std::chrono::duration<double> elapsed_total = end - start;
  std::cout << "Segment length: " << segment_length
            << "\n Time adding measurements: " << elapsed_measurements.count()
            << "\n Time constructing matrices: " << elapsed_matrices.count()
            << "\n Time calculating posterior: " << elapsed_posterior.count()
            << "\n Time GP regression total: " << elapsed_total.count()
            << std::endl;
  return;
};
