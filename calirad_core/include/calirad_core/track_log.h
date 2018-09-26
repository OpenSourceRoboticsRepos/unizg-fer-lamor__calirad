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

#ifndef CALRAD_TRACK_LOH_H
#define CALRAD_TRACK_LOH_H

#include "track_msgs/Track3Array.h"
#include <Eigen/Dense>
#include <memory>
#include <ros/ros.h>
#include <unordered_map>
#include <vector>

namespace calirad {
#define CALIRAD_SEGMENT_TIMEOUT 1.0
#define CALIRAD_SEGMENT_MAX_DURATION 5.0
class TrackData {
public:
  TrackData();
  TrackData(const track_msgs::Track3 &track);
  Eigen::Vector3d getPos() const;
  Eigen::Vector3d getVel() const;
  Eigen::Vector3d getAcc() const;
  int getStatus() const;
  int getId() const;
  void setPos(const double x, const double y, const double z);
  void setVel(const double x, const double y, const double z);
  void setAcc(const double x, const double y, const double z);
  void setStatus(const int status);
  void setId(const int id);

private:
  Eigen::Vector3d _pos;
  Eigen::Vector3d _vel;
  Eigen::Vector3d _acc;
  int _status;
  int _id;
};

class TrackFrame {
public:
  TrackFrame();
  TrackFrame(const track_msgs::Track3Array::ConstPtr &track_array);
  std::shared_ptr<TrackData> getTrackPtr(int track_index);
  double getTime();
  void setTime(double time);
  int getTrackNumber();

private:
  std::vector<TrackData> _track;
  int _track_number;
  double _time;
};

class Segment {
public:
  Segment(const TrackData &track_data, const int frame_index,
          const int track_index, double frame_time);
  void linkTrackData(const TrackData &track_data, const int frame_index,
                     const int track_index, double frame_time);
  double getStartTime() const; // to implement
  double getEndTime() const;   // to implement
  std::pair<int, int> getFrameTrackIndex(int frame_track_index) const;
  int getSegmentLength() const;
  int getId() const;

private:
  double _start_time;
  double _end_time;
  std::vector<std::pair<int, int>> _frame_track_index;
  int _length;
  int _id;
  bool _is_active;
};

class TrackLog {
public:
  TrackLog(std::string subscribed_topic);
  std::shared_ptr<TrackFrame> getFramePtr(int frame_index);
  int getFrameNumber();
  std::shared_ptr<Segment> getSegmentPtr(int segment_index);
  int getSegmentNumber();
  std::shared_ptr<TrackData> getTrackPtr(std::pair<int, int> frame_track_index);
  std::string getFrameId(); 

private:
  void trackCallback(const track_msgs::Track3Array::ConstPtr &tracks_msg);
  void updateSegments(TrackFrame &track_frame, const int frame_index);
  void manageSegments();
  std::vector<TrackFrame> _frame;
  ros::Subscriber sub_;
  ros::NodeHandle n_;
  std::string _frame_id;
  std::vector<Segment> _segments;
  std::unordered_map<int, Segment> _active_segments;
  double _last_frame_timestamp;
  /* data */
};

} // namespace calirad
#endif