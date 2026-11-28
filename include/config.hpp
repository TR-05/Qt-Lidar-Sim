#pragma once
#include <numbers>
#include <vector>

namespace Config {
constexpr float RoomSize = 144.0f;
constexpr int LidarAngleOffset = 180;
// start and end angles from lidars perspective
constexpr int ScanStartAngle = -160;
constexpr int ScanEndAngle = 50;
//constexpr int ScanStartAngle = 0;
//constexpr int ScanEndAngle = 180;
constexpr float AngularResolution = 0.72;
constexpr int ScanPoints = (ScanEndAngle - ScanStartAngle) / AngularResolution;
constexpr float PixelsPerInch = 30.0f;
constexpr float DegToRad = std::numbers::pi / 180.0;
constexpr float RadToDeg = 180.0 / std::numbers::pi;

} // namespace Config

struct Point {
  float x, y;
};
struct Obstacle {
  float x, y, radius;
  bool moving;
};

//x, y, radius, is moving 
const std::vector<Obstacle> WorldObstacles = 
{
  //Loaders
  {12, 144, 2, false},
  {144-12, 144, 2, false},
  {12, 0, 2, false},
  {144-12, 0, 2, false},
  
  //Cups and Pins Diagonal  
  {24, 144-24, 0.25, false},
  {48, 144-48, 0.25, false},
  {96, 48, 0.25, false},
  {120, 24, 0.25, false},

  //Cups and Pins Diamond (Starting West and going CW) 
  {48, 144/2, 0.25, false},
  {144/2, 144-48, 0.25, false},
  {144-48, 144/2, 0.25, false},
  {144/2, 48, 0.25, false},

  //Middle Pin
  {72, 72, 1, false},

  //Side Pins
  {0+0.5, 48, 0.25, false},
  {0+0.5, 144-48, 0.25, false},
  {144-0.5, 48, 0.25, false},
  {144-0.5, 144-48, 0.25, false},
};

struct Result {
  float x, y, heading, confidence;
};