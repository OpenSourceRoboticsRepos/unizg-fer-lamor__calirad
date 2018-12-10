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

// MatchedSegments member functions
MatchedSegments::MatchedSegments(){};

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

void MatchedSegments::simpleGPMatching(TrackLog &log_sensor1,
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