#include <gtest/gtest.h>
#include "tag_corners.hpp"

TEST(RackTag, DetectsSplitBorderAndRejectsMissingOrDuplicateTargets)
{
  const auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  auto params = cv::aruco::DetectorParameters::create();
  params->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  cv::Mat frame(220, 220, CV_8UC1, cv::Scalar(180));
  EXPECT_TRUE(rack_tag_corners(frame, dictionary, params).empty());
  cv::Mat marker;
  cv::aruco::drawMarker(dictionary, 12, 160, marker);
  marker.convertTo(frame(cv::Rect(30, 30, 160, 160)), CV_8U, 0.7);
  EXPECT_EQ(rack_tag_corners(frame, dictionary, params).size(), 4u);
  cv::Mat duplicate;
  cv::hconcat(frame, frame, duplicate);
  EXPECT_TRUE(rack_tag_corners(duplicate, dictionary, params).empty());
  frame(cv::Rect(110, 30, 1, 160)).setTo(100);
  auto corners = rack_tag_corners(frame, dictionary, params);
  ASSERT_EQ(corners.size(), 4u);
  EXPECT_NEAR(corners.front().x, 30, 1);
  EXPECT_NEAR(corners.front().y, 30, 1);
}

TEST(RackTag, OnlyAcceptsSelectedColumn)
{
  const auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  auto params = cv::aruco::DetectorParameters::create();
  for (int id = 8; id <= 16; ++id) {
    cv::Mat frame(220, 220, CV_8UC1, cv::Scalar(255));
    cv::aruco::drawMarker(dictionary, id, 160, frame(cv::Rect(30, 30, 160, 160)));
    EXPECT_EQ(rack_tag_corners(frame, dictionary, params, id).size(), 4u);
    EXPECT_TRUE(rack_tag_corners(frame, dictionary, params, id + 1).empty());
  }
}
