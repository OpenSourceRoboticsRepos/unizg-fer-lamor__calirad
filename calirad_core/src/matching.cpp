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

#include <calirad_core/matching.h>

using namespace calirad;
// MatchElement member functions
MatchElement::MatchElement(std::pair<int, int> index_sensor1,
                           std::pair<int, int> index_sensor2,
                           std::pair<int, int> segments) {
  index_sensor1_ = index_sensor1;
  index_sensor2_ = index_sensor2;
  segments_ = segments;
};

std::pair<int, int> MatchElement::getIndexSensor1() { return index_sensor1_; }
std::pair<int, int> MatchElement::getIndexSensor2() { return index_sensor2_; }
std::pair<int, int> MatchElement::getIndexSegments() { return segments_; }

// InterpolatedElement member functions
InterpolatedElement::InterpolatedElement(const Eigen::MatrixXd &state_sensor1,
                                         const Eigen::MatrixXd &state_sensor2) {
  state_sensor1_ = state_sensor1;
  state_sensor2_ = state_sensor2;
};
void InterpolatedElement::getStates(Eigen::MatrixXd *state_sensor1,
                                    Eigen::MatrixXd *state_sensor2) {
  *state_sensor1 = state_sensor1_;
  *state_sensor2 = state_sensor2_;
};
void InterpolatedElement::getPositions(Eigen::Vector3d *position_sensor1,
                                       Eigen::Vector3d *position_sensor2) {
  *position_sensor1 = state_sensor1_.block<3, 1>(0, 0);
  *position_sensor2 = state_sensor2_.block<3, 1>(0, 0);
};

// MatchedSegments member functions
MatchedSegments::MatchedSegments() { time_delay_ = 0.0; };

MatchedSegments::MatchedSegments(std::shared_ptr<TrackLog> log_sensor1,
                                 std::shared_ptr<TrackLog> log_sensor2) {
  time_delay_ = 0.0;
}

void MatchedSegments::clearMatches() { matches_.clear(); }

void MatchedSegments::simpleMatching(TrackLog &log_sensor1,
                                     TrackLog &log_sensor2) {
  int seg_number_sensor1 = log_sensor1.getSegmentNumber();
  int seg_number_sensor2 = log_sensor2.getSegmentNumber();

  for (size_t i = 0; i < seg_number_sensor1; i++) {
    std::shared_ptr<Segment> seg_sensor1 = log_sensor1.getSegmentPtr(i);
    int seg_id_sensor1 = seg_sensor1->getId();
    int seg_length_sensor1 = seg_sensor1->getSegmentLength();
    double seg_start_time_sensor1 = seg_sensor1->getStartTime();
    double seg_end_time_sensor1 = seg_sensor1->getEndTime();

    for (size_t j = 0; j < seg_number_sensor2; j++) {

      std::shared_ptr<Segment> seg_sensor2 = log_sensor2.getSegmentPtr(j);
      int seg_length_sensor2 = seg_sensor2->getSegmentLength();
      int seg_id_sensor2 = seg_sensor2->getId();
      double seg_start_time_sensor2 = seg_sensor2->getStartTime();
      double seg_end_time_sensor2 = seg_sensor2->getEndTime();

      // Segments don't match in ID
      if (!(seg_id_sensor1 == seg_id_sensor2)) {
        continue;
      }
      // Segment from sensor1 ends befor sensor2 starts
      if (seg_end_time_sensor1 < seg_start_time_sensor2) {
        continue;
      }
      // Segment from sensor2 ends before sensor1 starts
      if (seg_end_time_sensor2 < seg_start_time_sensor1) {
        continue;
      }

      bool sensor2_early = (seg_start_time_sensor2 < seg_start_time_sensor1) &&
                           (seg_end_time_sensor2 > seg_start_time_sensor1);
      bool sensor2_later = (seg_start_time_sensor2 > seg_start_time_sensor1) &&
                           (seg_end_time_sensor2 > seg_start_time_sensor1);

      int seg_element_index_sensor1 = 0;
      int seg_element_index_sensor2 = 0;

      std::pair<int, int> frame_track_index_sensor1 =
          seg_sensor1->getFrameTrackIndex(seg_element_index_sensor1);
      std::pair<int, int> frame_track_index_sensor2 =
          seg_sensor2->getFrameTrackIndex(seg_element_index_sensor2);

      double current_time_sensor1 = seg_start_time_sensor1;
      double current_time_sensor2 = seg_start_time_sensor2;

      std::shared_ptr<TrackData> current_track_ptr_sensor1 =
          log_sensor1.getTrackPtr(frame_track_index_sensor1);
      std::shared_ptr<TrackData> current_track_ptr_sensor2 =
          log_sensor2.getTrackPtr(frame_track_index_sensor2);

      std::shared_ptr<TrackFrame> current_frame_sensor1 =
          log_sensor1.getFramePtr(frame_track_index_sensor1.first);
      std::shared_ptr<TrackFrame> current_frame_sensor2 =
          log_sensor2.getFramePtr(frame_track_index_sensor2.first);

      // allign segments to starting positions
      if (sensor2_early) { // case when segment from sensor2 start earlier
        while ((seg_element_index_sensor2 < (seg_length_sensor2 - 1)) &&
               current_time_sensor2 <= current_time_sensor1) {
          seg_element_index_sensor2++;

          frame_track_index_sensor2 =
              seg_sensor2->getFrameTrackIndex(seg_element_index_sensor2);
          current_track_ptr_sensor2 =
              log_sensor2.getTrackPtr(frame_track_index_sensor2);
          current_frame_sensor2 =
              log_sensor2.getFramePtr(frame_track_index_sensor2.first);

          current_time_sensor2 = current_frame_sensor2->getTime();
        }
      } else if (sensor2_later) { // case when segment from sensor2 start later
        while ((seg_element_index_sensor1 < (seg_length_sensor1 - 1)) &&
               current_time_sensor1 <= current_time_sensor2) {
          seg_element_index_sensor1++;

          frame_track_index_sensor1 =
              seg_sensor1->getFrameTrackIndex(seg_element_index_sensor1);
          current_track_ptr_sensor1 =
              log_sensor1.getTrackPtr(frame_track_index_sensor1);
          current_frame_sensor1 =
              log_sensor1.getFramePtr(frame_track_index_sensor1.first);

          current_time_sensor1 = current_frame_sensor1->getTime();
        }
      }
      // after segment_indexes are alligned iterate through sensor1 segment
      // and find timewise closest elements in sensor2 segment

      while ((seg_element_index_sensor1 < (seg_length_sensor1 - 1)) &&
             (seg_element_index_sensor2 < (seg_length_sensor2 - 1))) {
        if (current_time_sensor2 < current_time_sensor1) {
          seg_element_index_sensor2++;

          frame_track_index_sensor2 =
              seg_sensor2->getFrameTrackIndex(seg_element_index_sensor2);
          current_track_ptr_sensor2 =
              log_sensor2.getTrackPtr(frame_track_index_sensor2);
          current_frame_sensor2 =
              log_sensor2.getFramePtr(frame_track_index_sensor2.first);

          current_time_sensor2 = current_frame_sensor2->getTime();
          continue;
        } else if (abs(current_time_sensor2 - current_time_sensor1) >
                   CALIRAD_MATCH_TIME_DIFF_THRESHOLD) {
          seg_element_index_sensor1++;

          frame_track_index_sensor1 =
              seg_sensor1->getFrameTrackIndex(seg_element_index_sensor1);
          current_track_ptr_sensor1 =
              log_sensor1.getTrackPtr(frame_track_index_sensor1);
          current_frame_sensor1 =
              log_sensor1.getFramePtr(frame_track_index_sensor1.first);

          current_time_sensor1 = current_frame_sensor1->getTime();
          continue;
        } else {
          MatchElement match_element(frame_track_index_sensor1,
                                     frame_track_index_sensor2,
                                     std::make_pair(i, j));
          matches_.push_back(match_element);
          seg_element_index_sensor1++;

          frame_track_index_sensor1 =
              seg_sensor1->getFrameTrackIndex(seg_element_index_sensor1);
          current_track_ptr_sensor1 =
              log_sensor1.getTrackPtr(frame_track_index_sensor1);
          current_frame_sensor1 =
              log_sensor1.getFramePtr(frame_track_index_sensor1.first);

          current_time_sensor1 = current_frame_sensor1->getTime();
        }
      }

    } // for with j iterator
  }   // for with i iterator
}

void MatchedSegments::simpleGPMatching() {
  int seg_number_sensor1 = log_sensor1_->getSegmentNumber();
  int seg_number_sensor2 = log_sensor2_->getSegmentNumber();

  for (size_t i = 0; i < seg_number_sensor1; i++) {
    std::shared_ptr<Segment> seg_sensor1 = log_sensor1_->getSegmentPtr(i);
    int seg_id_sensor1 = seg_sensor1->getId();
    int seg_length_sensor1 = seg_sensor1->getSegmentLength();
    double seg_start_time_sensor1 = seg_sensor1->getStartTime();
    double seg_end_time_sensor1 = seg_sensor1->getEndTime();

    for (size_t j = 0; j < seg_number_sensor2; j++) {

      std::shared_ptr<Segment> seg_sensor2 = log_sensor2_->getSegmentPtr(j);
      int seg_length_sensor2 = seg_sensor2->getSegmentLength();
      int seg_id_sensor2 = seg_sensor2->getId();
      double seg_start_time_sensor2 = seg_sensor2->getStartTime() + time_delay_;
      double seg_end_time_sensor2 = seg_sensor2->getEndTime() + time_delay_;

      // Segments don't match in ID
      if (!(seg_id_sensor1 == seg_id_sensor2)) {
        continue;
      }
      // Segment from sensor1 ends befor sensor2 starts
      if (seg_end_time_sensor1 < seg_start_time_sensor2) {
        continue;
      }
      // Segment from sensor2 ends before sensor1 starts
      if (seg_end_time_sensor2 < seg_start_time_sensor1) {
        continue;
      }
      if (seg_length_sensor2 < 2 || seg_length_sensor1 < 1) {
        continue;
      }

      int seg_element_index_sensor1 = 0;
      int seg_element_index_sensor2 = 0;
      double current_time_sensor1 = seg_start_time_sensor1;
      double current_time_sensor2 = seg_start_time_sensor2;
      double next_time_sensor2 = seg_sensor2->getMeasurementTime(1);

      double common_start_time =
          std::max(seg_start_time_sensor1, seg_start_time_sensor2) +
          time_delay_upper_bound_;
      double common_end_time =
          std::min(seg_end_time_sensor1, seg_end_time_sensor2) +
          time_delay_lower_bound_;

      while (current_time_sensor1 < common_start_time) {
        seg_element_index_sensor1++;
        current_time_sensor1 =
            seg_sensor1->getMeasurementTime(seg_element_index_sensor1);
      }

      Eigen::MatrixXd state_sensor1;
      Eigen::MatrixXd state_sensor2;
      while (current_time_sensor1 < common_end_time) {
        // First case: two measurements from sensor2 surround sensor1
        // measurement.
        if (current_time_sensor2 <= current_time_sensor1 &&
            current_time_sensor1 <= next_time_sensor2) {
          seg_sensor1->gp_regression_.getPosteriorState(
              &state_sensor1, seg_element_index_sensor1);
          seg_sensor2->gp_regression_.interpolate(
              &state_sensor2, current_time_sensor1, seg_element_index_sensor2,
              (seg_element_index_sensor2 + 1));
          InterpolatedElement interpolated_element(state_sensor1,
                                                   state_sensor2);
          interpolated_matches_.push_back(interpolated_element);
          try {
            seg_element_index_sensor1++;
            current_time_sensor1 =
                seg_sensor1->getMeasurementTime(seg_element_index_sensor1);
          } catch (std::out_of_range &ex) {
            break;
          }
          // Second case: sensor2 should move forward in time.
        } else if (current_time_sensor1 > next_time_sensor2) {
          try {
            seg_element_index_sensor2++;
            current_time_sensor2 =
                seg_sensor2->getMeasurementTime(seg_element_index_sensor2);
            next_time_sensor2 =
                seg_sensor2->getMeasurementTime(seg_element_index_sensor2 + 1);
          } catch (std::out_of_range &ex) {
            break;
          }
          // Third case: sensor1 should move forward in time.
        } else if (current_time_sensor1 < current_time_sensor2) {
          try {
            seg_element_index_sensor1++;
            current_time_sensor1 =
                seg_sensor1->getMeasurementTime(seg_element_index_sensor1);
          } catch (std::out_of_range &ex) {
            break;
          }
        }
      }
    }
  }
}


void MatchedSegments::interpolateMatchesGP() {
  int seg_number_sensor1 = log_sensor1_->getSegmentNumber();
  int seg_number_sensor2 = log_sensor2_->getSegmentNumber();

  for (size_t i = 0; i < seg_number_sensor1; i++) {
    std::shared_ptr<Segment> seg_sensor1 = log_sensor1_->getSegmentPtr(i);
    int seg_id_sensor1 = seg_sensor1->getId();
    int seg_length_sensor1 = seg_sensor1->getSegmentLength();
    double seg_start_time_sensor1 = seg_sensor1->getStartTime();
    double seg_end_time_sensor1 = seg_sensor1->getEndTime();

    for (size_t j = 0; j < seg_number_sensor2; j++) {

      std::shared_ptr<Segment> seg_sensor2 = log_sensor2_->getSegmentPtr(j);
      int seg_length_sensor2 = seg_sensor2->getSegmentLength();
      int seg_id_sensor2 = seg_sensor2->getId();
      double seg_start_time_sensor2 = seg_sensor2->getStartTime();
      double seg_end_time_sensor2 = seg_sensor2->getEndTime();

      // Segments don't match in ID
      if (!(seg_id_sensor1 == seg_id_sensor2)) {
        continue;
      }
      // Segment from sensor1 ends befor sensor2 starts
      if (seg_end_time_sensor1 < seg_start_time_sensor2) {
        continue;
      }
      // Segment from sensor2 ends before sensor1 starts
      if (seg_end_time_sensor2 < seg_start_time_sensor1) {
        continue;
      }

      bool sensor2_early = (seg_start_time_sensor2 < seg_start_time_sensor1) &&
                           (seg_end_time_sensor2 > seg_start_time_sensor1);
      bool sensor2_later = (seg_start_time_sensor2 > seg_start_time_sensor1) &&
                           (seg_end_time_sensor2 > seg_start_time_sensor1);

      int seg_element_index_sensor1 = 0;
      int seg_element_index_sensor2 = 0;

      std::pair<int, int> frame_track_index_sensor1 =
          seg_sensor1->getFrameTrackIndex(seg_element_index_sensor1);
      std::pair<int, int> frame_track_index_sensor2 =
          seg_sensor2->getFrameTrackIndex(seg_element_index_sensor2);

      double current_time_sensor1 = seg_start_time_sensor1;
      double current_time_sensor2 = seg_start_time_sensor2;

      std::shared_ptr<TrackData> current_track_ptr_sensor1 =
          log_sensor1_->getTrackPtr(frame_track_index_sensor1);
      std::shared_ptr<TrackData> current_track_ptr_sensor2 =
          log_sensor2_->getTrackPtr(frame_track_index_sensor2);

      std::shared_ptr<TrackFrame> current_frame_sensor1 =
          log_sensor1_->getFramePtr(frame_track_index_sensor1.first);
      std::shared_ptr<TrackFrame> current_frame_sensor2 =
          log_sensor2_->getFramePtr(frame_track_index_sensor2.first);

      // allign segments to starting positions
      if (sensor2_early) { // case when segment from sensor2 start earlier
        while ((seg_element_index_sensor2 < (seg_length_sensor2 - 1)) &&
               current_time_sensor2 <= current_time_sensor1) {
          seg_element_index_sensor2++;

          frame_track_index_sensor2 =
              seg_sensor2->getFrameTrackIndex(seg_element_index_sensor2);
          current_track_ptr_sensor2 =
              log_sensor2_->getTrackPtr(frame_track_index_sensor2);
          current_frame_sensor2 =
              log_sensor2_->getFramePtr(frame_track_index_sensor2.first);

          current_time_sensor2 = current_frame_sensor2->getTime();
        }
      } else if (sensor2_later) { // case when segment from sensor2 start later
        while ((seg_element_index_sensor1 < (seg_length_sensor1 - 1)) &&
               current_time_sensor1 <= current_time_sensor2) {
          seg_element_index_sensor1++;

          frame_track_index_sensor1 =
              seg_sensor1->getFrameTrackIndex(seg_element_index_sensor1);
          current_track_ptr_sensor1 =
              log_sensor1_->getTrackPtr(frame_track_index_sensor1);
          current_frame_sensor1 =
              log_sensor1_->getFramePtr(frame_track_index_sensor1.first);

          current_time_sensor1 = current_frame_sensor1->getTime();
        }
      }
      // after segment_indexes are alligned iterate through sensor1 segment
      // and find timewise closest elements in sensor2 segment

      while ((seg_element_index_sensor1 < (seg_length_sensor1 - 1)) &&
             (seg_element_index_sensor2 < (seg_length_sensor2 - 1))) {
        if (current_time_sensor2 < current_time_sensor1) {
          seg_element_index_sensor2++;

          frame_track_index_sensor2 =
              seg_sensor2->getFrameTrackIndex(seg_element_index_sensor2);
          current_track_ptr_sensor2 =
              log_sensor2_->getTrackPtr(frame_track_index_sensor2);
          current_frame_sensor2 =
              log_sensor2_->getFramePtr(frame_track_index_sensor2.first);

          current_time_sensor2 = current_frame_sensor2->getTime();
          continue;
        } else if (abs(current_time_sensor2 - current_time_sensor1) >
                   CALIRAD_MATCH_TIME_DIFF_THRESHOLD) {
          seg_element_index_sensor1++;

          frame_track_index_sensor1 =
              seg_sensor1->getFrameTrackIndex(seg_element_index_sensor1);
          current_track_ptr_sensor1 =
              log_sensor1_->getTrackPtr(frame_track_index_sensor1);
          current_frame_sensor1 =
              log_sensor1_->getFramePtr(frame_track_index_sensor1.first);

          current_time_sensor1 = current_frame_sensor1->getTime();
          continue;
        } else {
          MatchElement match_element(frame_track_index_sensor1,
                                     frame_track_index_sensor2,
                                     std::make_pair(i, j));
          matches_.push_back(match_element);
          seg_element_index_sensor1++;

          frame_track_index_sensor1 =
              seg_sensor1->getFrameTrackIndex(seg_element_index_sensor1);
          current_track_ptr_sensor1 =
              log_sensor1_->getTrackPtr(frame_track_index_sensor1);
          current_frame_sensor1 =
              log_sensor1_->getFramePtr(frame_track_index_sensor1.first);

          current_time_sensor1 = current_frame_sensor1->getTime();
        }
      }

    } // for with j iterator
  }   // for with i iterator
}



PairedSegments::PairedSegments(){};
PairedSegments::PairedSegments(const int segment_index_sensor1, const int segment_index_sensor2){
  segment_index_sensor1_ = segment_index_sensor1;
  segment_index_sensor2_ = segment_index_sensor2;
};