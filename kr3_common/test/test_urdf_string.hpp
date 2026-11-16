// Self-contained copy of the KR3 kinematic chain for FK engine tests.
#pragma once
#include <cmath>
#include <sstream>
#include <string>

inline std::string kr3_test_urdf(double a5_link = 0.26)
{
  const double D = M_PI / 180.0;
  auto s = [](double v) { std::ostringstream o; o.precision(17); o << v; return o.str(); };
  return std::string("<robot name=\"kr3_test\">") +
    "<link name=\"base_link\"/><link name=\"link_1\"/><link name=\"link_2\"/><link name=\"link_3\"/>"
    "<link name=\"link_4\"/><link name=\"link_5\"/><link name=\"link_6\"/><link name=\"flange\"/>"
    "<link name=\"tool0\"/><link name=\"base\"/><link name=\"slider\"/><link name=\"slider2\"/>"
    "<joint name=\"joint_a1\" type=\"revolute\"><parent link=\"base_link\"/><child link=\"link_1\"/>"
    "<origin xyz=\"0 0 0.345\"/><axis xyz=\"0 0 -1\"/><limit lower=\"" + s(-170 * D) + "\" upper=\"" + s(170 * D) + "\" effort=\"0\" velocity=\"9\"/></joint>"
    "<joint name=\"joint_a2\" type=\"revolute\"><parent link=\"link_1\"/><child link=\"link_2\"/>"
    "<origin xyz=\"0.02 0 0\"/><axis xyz=\"0 1 0\"/><limit lower=\"" + s(-170 * D) + "\" upper=\"" + s(50 * D) + "\" effort=\"0\" velocity=\"9\"/></joint>"
    "<joint name=\"joint_a3\" type=\"revolute\"><parent link=\"link_2\"/><child link=\"link_3\"/>"
    "<origin xyz=\"0.26 0 0\"/><axis xyz=\"0 1 0\"/><limit lower=\"" + s(-110 * D) + "\" upper=\"" + s(155 * D) + "\" effort=\"0\" velocity=\"9\"/></joint>"
    "<joint name=\"joint_a4\" type=\"revolute\"><parent link=\"link_3\"/><child link=\"link_4\"/>"
    "<origin xyz=\"0 0 0.02\"/><axis xyz=\"-1 0 0\"/><limit lower=\"-3\" upper=\"3\" effort=\"0\" velocity=\"9\"/></joint>"
    "<joint name=\"joint_a5\" type=\"revolute\"><parent link=\"link_4\"/><child link=\"link_5\"/>"
    "<origin xyz=\"" + s(a5_link) + " 0 0\"/><axis xyz=\"0 1 0\"/><limit lower=\"-2\" upper=\"2\" effort=\"0\" velocity=\"9\"/></joint>"
    "<joint name=\"joint_a6\" type=\"revolute\"><parent link=\"link_5\"/><child link=\"link_6\"/>"
    "<origin xyz=\"0.075 0 0\"/><axis xyz=\"-1 0 0\"/><limit lower=\"-6\" upper=\"6\" effort=\"0\" velocity=\"9\"/></joint>"
    "<joint name=\"f\" type=\"fixed\"><parent link=\"link_6\"/><child link=\"flange\"/></joint>"
    "<joint name=\"t\" type=\"fixed\"><parent link=\"flange\"/><child link=\"tool0\"/><origin rpy=\"0 " + s(M_PI / 2) + " 0\"/></joint>"
    "<joint name=\"b\" type=\"fixed\"><parent link=\"base_link\"/><child link=\"base\"/></joint>"
    "<joint name=\"s\" type=\"prismatic\"><parent link=\"tool0\"/><child link=\"slider\"/><axis xyz=\"0 1 0\"/>"
    "<limit lower=\"0\" upper=\"0.025\" effort=\"1\" velocity=\"1\"/></joint>"
    "<joint name=\"s2\" type=\"prismatic\"><parent link=\"tool0\"/><child link=\"slider2\"/><axis xyz=\"0 -1 0\"/>"
    "<limit lower=\"0\" upper=\"0.025\" effort=\"1\" velocity=\"1\"/><mimic joint=\"s\" multiplier=\"1\"/></joint>"
    "</robot>";
}
