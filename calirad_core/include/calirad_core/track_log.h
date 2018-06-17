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
  Eigen::Vector3d getPos();
  Eigen::Vector3d getVel();
  Eigen::Vector3d getAcc();
  int getStatus();
  int getId();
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

class TrackLog {
public:
  TrackLog(std::string subscribed_topic);
  std::shared_ptr<TrackFrame> getFramePtr(int frame_index);
  int getFrameNumber();

private:
  void trackCallback(const track_msgs::Track3Array::ConstPtr &tracks_msg);
  void updateSegments(const TrackFrame &track_frame, const int frame_index);
  std::vector<TrackFrame> _frame;
  ros::Subscriber sub_;
  ros::NodeHandle n_;
  std::string _frame_id;
  std::vector<Segment> _segments;
  std::unordered_map<int, Segment> _active_segments;
  double _last_frame_timestamp;
  /* data */
};

class Segment {
public:
  Segment(const TrackData &track_data, const int frame_index,
          const int track_index, double frame_time);
  void linkTrackData(const TrackData &track_data, const int frame_index,
                     const int track_index, double frame_time);
  double getStartTime(); // to implement
  double getEndTime(); // to implement

private:
  double _start_time;
  double _end_time;
  std::vector<std::pair<int, int>> _frame_track_index;
  int _length;
  int _id;
  bool _is_active;
};
} // namespace calirad
#endif