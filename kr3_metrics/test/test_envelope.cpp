#include <gtest/gtest.h>

#include <cmath>

#include "kr3_metrics/envelope.hpp"

using kr3_metrics::EnvelopeAccumulator;

TEST(Envelope, FromStartAndBestStart)
{
  EnvelopeAccumulator acc;
  acc.add({"a1", "a2"}, {0.0, 1.0});
  acc.add({"a2", "a1"}, {1.5, 0.4});   // order may change between samples
  acc.add({"a1", "a2"}, {-0.2, 0.9});
  const auto r = acc.result();
  ASSERT_EQ(r.size(), 2u);
  EXPECT_EQ(r[0].joint, "a1");
  EXPECT_DOUBLE_EQ(r[0].from_start, 0.4);
  EXPECT_DOUBLE_EQ(r[0].half_span, 0.3);
  EXPECT_DOUBLE_EQ(r[0].mid, 0.1);
  EXPECT_DOUBLE_EQ(r[1].from_start, 0.5);
  EXPECT_DOUBLE_EQ(r[1].min, 0.9);
  EXPECT_DOUBLE_EQ(r[1].max, 1.5);
}

TEST(Envelope, IgnoresNonFiniteAndShortVectors)
{
  EnvelopeAccumulator acc;
  EXPECT_TRUE(acc.result().empty());
  acc.add({"a1", "a2"}, {0.0});                  // a2 has no position
  acc.add({"a1"}, {std::nan("")});
  ASSERT_EQ(acc.result().size(), 1u);
  EXPECT_DOUBLE_EQ(acc.result()[0].from_start, 0.0);
}
