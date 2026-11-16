// RSI protocol: parsing, formatting, robustness against malformed and hostile packets.
#include <gtest/gtest.h>

#include <cstring>
#include <limits>
#include <string>

#include "kr3_rsi/rsi_protocol.h"

namespace
{
// A state packet in the layout a KR C4 sends (with extra elements we must ignore).
const char * kRealisticState =
  "<Rob Type=\"KUKA\">\r\n"
  "  <RIst X=\"360.0000\" Y=\"0.0000\" Z=\"625.0000\" A=\"0.0000\" B=\"90.0000\" C=\"0.0000\"/>\r\n"
  "  <RSol X=\"360.0000\" Y=\"0.0000\" Z=\"625.0000\" A=\"0.0000\" B=\"90.0000\" C=\"0.0000\"/>\r\n"
  "  <AIPos A1=\"0.0000\" A2=\"-90.0000\" A3=\"90.0000\" A4=\"0.0000\" A5=\"90.0000\" A6=\"0.0000\"/>\r\n"
  "  <ASPos A1=\"0.0000\" A2=\"-90.0000\" A3=\"90.0000\" A4=\"0.0000\" A5=\"90.0000\" A6=\"0.0000\"/>\r\n"
  "  <EIPos E1=\"0.0\" E2=\"0.0\"/>\r\n"
  "  <Tech C11=\"0\"/>\r\n"
  "  <Delay D=\"3\"/>\r\n"
  "  <IPOC>4208861552</IPOC>\r\n"
  "</Rob>";

int parse_state(const std::string & s, rsi_state_t * st) { return rsi_parse_state(s.data(), s.size(), st); }
int parse_cmd(const std::string & s, rsi_command_t * c) { return rsi_parse_command(s.data(), s.size(), c); }
}  // namespace

TEST(RsiState, ParsesRealisticPacket)
{
  rsi_state_t s;
  ASSERT_EQ(parse_state(kRealisticState, &s), RSI_OK);
  EXPECT_DOUBLE_EQ(s.aipos[1], -90.0);
  EXPECT_DOUBLE_EQ(s.aipos[4], 90.0);
  EXPECT_DOUBLE_EQ(s.rist[0], 360.0);
  EXPECT_DOUBLE_EQ(s.rist[4], 90.0);
  EXPECT_EQ(s.ipoc, 4208861552ull);
  EXPECT_EQ(s.delay, 3);
  EXPECT_EQ(s.present & (RSI_HAS_AIPOS | RSI_HAS_IPOC | RSI_HAS_RIST | RSI_HAS_RSOL | RSI_HAS_ASPOS | RSI_HAS_DELAY),
            RSI_HAS_AIPOS | RSI_HAS_IPOC | RSI_HAS_RIST | RSI_HAS_RSOL | RSI_HAS_ASPOS | RSI_HAS_DELAY);
}

TEST(RsiState, AttributeOrderAndWhitespaceAreFree)
{
  const std::string p =
    "<Rob Type='KUKA'><AIPos   A6 = \"6.5\" A5=\"5\"\tA4=\"4\" A3=\"3\" A2=\"-2.25\" A1=\"1e1\" />"
    "<IPOC> 42 </IPOC></Rob>";
  rsi_state_t s;
  ASSERT_EQ(parse_state(p, &s), RSI_OK);
  EXPECT_DOUBLE_EQ(s.aipos[0], 10.0);
  EXPECT_DOUBLE_EQ(s.aipos[1], -2.25);
  EXPECT_DOUBLE_EQ(s.aipos[5], 6.5);
  EXPECT_EQ(s.ipoc, 42u);
  EXPECT_FALSE(s.present & RSI_HAS_RIST);
}

TEST(RsiState, DoesNotConfuseSimilarTagNames)
{
  // <AIPosX> must not be taken for <AIPos>
  const std::string p = "<Rob><AIPosX A1=\"9\"/><AIPos A1=\"1\" A2=\"2\" A3=\"3\" A4=\"4\" A5=\"5\" A6=\"6\"/>"
                        "<IPOC>1</IPOC></Rob>";
  rsi_state_t s;
  ASSERT_EQ(parse_state(p, &s), RSI_OK);
  EXPECT_DOUBLE_EQ(s.aipos[0], 1.0);
}

TEST(RsiState, RejectsMissingOrTruncated)
{
  rsi_state_t s;
  const std::string full = kRealisticState;
  // every truncation must be rejected, never crash or read past the length
  for (size_t n = 0; n < full.size(); ++n) {
    EXPECT_NE(rsi_parse_state(full.data(), n, &s), RSI_OK) << "accepted truncation at " << n;
  }
  EXPECT_EQ(parse_state("<Rob><IPOC>1</IPOC></Rob>", &s), RSI_ERR_MISSING);  // no AIPos
  EXPECT_EQ(parse_state("<Rob><AIPos A1=\"1\" A2=\"2\" A3=\"3\" A4=\"4\" A5=\"5\" A6=\"6\"/></Rob>", &s),
            RSI_ERR_MISSING);  // no IPOC
  EXPECT_EQ(parse_state("<Rob><AIPos A1=\"1\" A2=\"2\" A3=\"3\" A4=\"4\" A5=\"5\"/><IPOC>1</IPOC></Rob>", &s),
            RSI_ERR_MISSING);  // A6 missing
  EXPECT_EQ(parse_state("<Sen><AK/></Sen>", &s), RSI_ERR_ROOT);
  EXPECT_EQ(rsi_parse_state(nullptr, 10, &s), RSI_ERR_ARG);
  EXPECT_EQ(rsi_parse_state(kRealisticState, std::strlen(kRealisticState), nullptr), RSI_ERR_ARG);
}

TEST(RsiState, RejectsBadNumbers)
{
  rsi_state_t s;
  auto with_a1 = [](const std::string & v) {
    return "<Rob><AIPos A1=\"" + v + "\" A2=\"2\" A3=\"3\" A4=\"4\" A5=\"5\" A6=\"6\"/><IPOC>1</IPOC></Rob>";
  };
  for (const char * bad : {"", "abc", "1.0x", "nan", "inf", "0x10", "1e400", "2e6", "--1", "1 2"}) {
    EXPECT_EQ(parse_state(with_a1(bad), &s), RSI_ERR_VALUE) << "accepted '" << bad << "'";
  }
  EXPECT_EQ(parse_state(with_a1("999999"), &s), RSI_OK);
  EXPECT_EQ(parse_state("<Rob><AIPos A1=\"1\" A2=\"2\" A3=\"3\" A4=\"4\" A5=\"5\" A6=\"6\"/><IPOC>-1</IPOC></Rob>", &s),
            RSI_ERR_VALUE);
  EXPECT_EQ(parse_state("<Rob><AIPos A1=\"1\" A2=\"2\" A3=\"3\" A4=\"4\" A5=\"5\" A6=\"6\"/>"
                        "<IPOC>99999999999999999999999</IPOC></Rob>", &s), RSI_ERR_VALUE);
  // a corrupt optional element is an error, not silently ignored
  EXPECT_EQ(parse_state("<Rob><RIst X=\"bad\" Y=\"0\" Z=\"0\" A=\"0\" B=\"0\" C=\"0\"/>"
                        "<AIPos A1=\"1\" A2=\"2\" A3=\"3\" A4=\"4\" A5=\"5\" A6=\"6\"/><IPOC>1</IPOC></Rob>", &s),
            RSI_ERR_VALUE);
}

TEST(RsiState, RejectsUnterminatedAttributeAndOversize)
{
  rsi_state_t s;
  EXPECT_NE(parse_state("<Rob><AIPos A1=\"1 A2=\"2\" A3=\"3\" A4=\"4\" A5=\"5\" A6=\"6\"/><IPOC>1</IPOC></Rob>", &s),
            RSI_OK);
  std::string huge = "<Rob>" + std::string(RSI_MAX_PACKET, ' ') + "</Rob>";
  EXPECT_EQ(parse_state(huge, &s), RSI_ERR_TOO_LONG);
}

TEST(RsiCommand, BuildEchoesIpocAndParsesBack)
{
  rsi_command_t c{};
  for (int i = 0; i < RSI_NUM_AXES; ++i) c.ak[i] = 0.1234 * (i + 1) * (i % 2 ? -1 : 1);
  c.ipoc = 4208861552ull;
  char buf[RSI_MAX_PACKET + 1];
  const int n = rsi_build_command(buf, sizeof(buf), "ImFree", &c);
  ASSERT_GT(n, 0);
  EXPECT_EQ(static_cast<size_t>(n), std::strlen(buf));
  EXPECT_NE(std::string(buf).find("<IPOC>4208861552</IPOC>"), std::string::npos);
  EXPECT_NE(std::string(buf).find("<Sen Type=\"ImFree\">"), std::string::npos);
  rsi_command_t back{};
  ASSERT_EQ(rsi_parse_command(buf, static_cast<size_t>(n), &back), RSI_OK);
  EXPECT_EQ(back.ipoc, c.ipoc);
  EXPECT_EQ(back.stop, 0);
  for (int i = 0; i < RSI_NUM_AXES; ++i) EXPECT_NEAR(back.ak[i], c.ak[i], 1e-4);
}

TEST(RsiCommand, StopFlagAndDefaultType)
{
  rsi_command_t c{};
  c.stop = 7;  // any non-zero means stop
  char buf[512];
  const int n = rsi_build_command(buf, sizeof(buf), nullptr, &c);
  ASSERT_GT(n, 0);
  EXPECT_NE(std::string(buf).find("Type=\"ImFree\""), std::string::npos);
  rsi_command_t back{};
  ASSERT_EQ(rsi_parse_command(buf, static_cast<size_t>(n), &back), RSI_OK);
  EXPECT_EQ(back.stop, 1);
  EXPECT_EQ(parse_cmd("<Sen><Stop>2</Stop><AK A1=\"0\" A2=\"0\" A3=\"0\" A4=\"0\" A5=\"0\" A6=\"0\"/>"
                      "<IPOC>1</IPOC></Sen>", &back), RSI_ERR_VALUE);
}

TEST(RsiCommand, NegativeStopOmitsTheElement)
{
  // The driver's format: exactly what ROS-Industrial's kuka_rsi_hw_interface sends, so the
  // controller's Ethernet XML needs no extra RECEIVE element.
  rsi_command_t c{};
  c.stop = -1;
  c.ak[0] = 1.5;
  c.ipoc = 42;
  char buf[512];
  const int n = rsi_build_command(buf, sizeof(buf), "ImFree", &c);
  ASSERT_GT(n, 0);
  EXPECT_EQ(std::string(buf),
            "<Sen Type=\"ImFree\"><AK A1=\"1.5000\" A2=\"0.0000\" A3=\"0.0000\" A4=\"0.0000\" "
            "A5=\"0.0000\" A6=\"0.0000\"/><IPOC>42</IPOC></Sen>");
  rsi_command_t back{};
  ASSERT_EQ(rsi_parse_command(buf, static_cast<size_t>(n), &back), RSI_OK);
  EXPECT_EQ(back.stop, 0);
  EXPECT_EQ(back.ipoc, 42u);
  EXPECT_NEAR(back.ak[0], 1.5, 1e-9);
}

TEST(RsiCommand, RefusesNonFiniteCorrectionAndSmallBuffer)
{
  rsi_command_t c{};
  c.ak[2] = std::numeric_limits<double>::quiet_NaN();
  char buf[512];
  EXPECT_EQ(rsi_build_command(buf, sizeof(buf), "ImFree", &c), RSI_ERR_VALUE);
  c.ak[2] = 0.0;
  EXPECT_EQ(rsi_build_command(buf, 20, "ImFree", &c), RSI_ERR_ARG);
  EXPECT_EQ(rsi_build_command(nullptr, 20, "ImFree", &c), RSI_ERR_ARG);
}

TEST(RsiState, BuildParseRoundTrip)
{
  rsi_state_t s{};
  for (int i = 0; i < RSI_NUM_AXES; ++i) {
    s.aipos[i] = -100.0 + 37.5 * i;
    s.aspos[i] = s.aipos[i] + 0.5;
    s.rist[i] = 10.0 * i;
    s.rsol[i] = -10.0 * i;
  }
  s.delay = 12;
  s.ipoc = 123456789ull;
  char buf[RSI_MAX_PACKET + 1];
  const int n = rsi_build_state(buf, sizeof(buf), &s);
  ASSERT_GT(n, 0);
  ASSERT_LE(n, RSI_MAX_PACKET);
  rsi_state_t back{};
  ASSERT_EQ(rsi_parse_state(buf, static_cast<size_t>(n), &back), RSI_OK);
  for (int i = 0; i < RSI_NUM_AXES; ++i) {
    EXPECT_NEAR(back.aipos[i], s.aipos[i], 1e-4);
    EXPECT_NEAR(back.aspos[i], s.aspos[i], 1e-4);
    EXPECT_NEAR(back.rist[i], s.rist[i], 1e-4);
  }
  EXPECT_EQ(back.ipoc, s.ipoc);
  EXPECT_EQ(back.delay, 12);
}

TEST(RsiState, ParsingIgnoresBytesAfterLength)
{
  // a packet not NUL-terminated, followed by garbage: only [0, len) may be read
  std::string full = kRealisticState;
  std::string buf = full + "<IPOC>1</IPOC>GARBAGE";
  rsi_state_t s;
  ASSERT_EQ(rsi_parse_state(buf.data(), full.size(), &s), RSI_OK);
  EXPECT_EQ(s.ipoc, 4208861552ull);
}

TEST(RsiError, Strings)
{
  EXPECT_STREQ(rsi_strerror(RSI_OK), "ok");
  EXPECT_STRNE(rsi_strerror(RSI_ERR_VALUE), "unknown error");
  EXPECT_STREQ(rsi_strerror(-99), "unknown error");
}
