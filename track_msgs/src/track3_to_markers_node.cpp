#include "track_msgs/Track3Array.h"
#include "track_msgs/track_visualization.h"
#include "ros/ros.h"
#include "visualization_msgs/MarkerArray.h"
#include "string.h"


class SubsriberPublisher {
public:
  SubsriberPublisher();
  ros::Subscriber sub_;
  ros::NodeHandle n_;
  void
  tracks3Callback(const track_msgs::Track3Array::ConstPtr &tracks_msg);

private:
  Track3Markers markers_;
};

SubsriberPublisher::SubsriberPublisher() {
  markers_.initializePublisher(&n_);
}
void SubsriberPublisher::tracks3Callback(
    const track_msgs::Track3Array::ConstPtr &tracks_msg) {
    markers_.updateTrack3Markers(*tracks_msg);
}

int main(int argc, char *argv[]) {
  ros::init(argc, argv, "tracks3_to_markers");

  SubsriberPublisher sp;
  sp.sub_ = sp.n_.subscribe("/tracks3", 1000,
                            &SubsriberPublisher::tracks3Callback, &sp);

// std::string ime =sp.sub_.getTopic();
ROS_INFO("Subscribed to: %s" ,sp.sub_.getTopic().c_str());

  ros::spin();

  return 0;
}
