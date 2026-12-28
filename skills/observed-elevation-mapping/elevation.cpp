#include <fastdem/fastdem.hpp>
#include <fastdem/postprocess/feature_extraction.hpp>

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
  if (argc != 3 && argc != 6) {
    std::cerr << "Usage: go2_elevation projected_scans.txt grid.csv [width_m height_m cell_m]\n";
    return 2;
  }
  std::ifstream input(argv[1]);
  std::ofstream output(argv[2]);
  if (!input || !output) return 2;
  int scans = 0;
  if (!(input >> scans) || scans < 1) return 2;

  float width = 12.f, height = 12.f, cell = .08f;
  if (argc == 6) {
    try {
      width = std::stof(argv[3]);
      height = std::stof(argv[4]);
      cell = std::stof(argv[5]);
    } catch (const std::exception&) {
      return 2;
    }
  }
  if (!(std::isfinite(width) && std::isfinite(height) && std::isfinite(cell) &&
        cell > 0.f && width >= 2.f * cell && height >= 2.f * cell)) return 2;
  fastdem::ElevationMap map(width, height, cell, "aligned_local");
  fastdem::FastDEM mapper(map);
  mapper.setMappingMode(fastdem::MappingMode::GLOBAL)
      .setHeightFilter(-2.f, 4.f)
      .setRangeFilter(0.f, 18.f)
      .setEstimatorType(fastdem::EstimationType::Kalman)
      .setSensorModel(fastdem::SensorType::Constant)
      .enableRaycasting(false);
  const auto identity = Eigen::Isometry3d::Identity();
  double fusion_ms = 0;
  for (int scan = 0; scan < scans; ++scan) {
    size_t n;
    if (!(input >> n) || n == 0) return 2;
    fastdem::PointCloud cloud;
    cloud.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      float x, y, z;
      if (!(input >> x >> y >> z) || !std::isfinite(x) ||
          !std::isfinite(y) || !std::isfinite(z)) return 2;
      cloud.add(x, y, z);
    }
    const auto began = std::chrono::steady_clock::now();
    if (!mapper.integrate(cloud, identity, identity)) return 3;
    fusion_ms += std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - began).count();
  }
  fastdem::applyFeatureExtraction(map, .24f, 5);
  output << "x,y,height,low,high,slope,step\n" << std::setprecision(8);
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    const auto idx = *it;
    grid_map::Position p;
    if (!map.getPosition(idx, p)) return 3;
    using namespace fastdem::layer;
    output << p(0) << ',' << p(1) << ',' << map.at(elevation, idx) << ','
           << map.at(elevation_min, idx) << ',' << map.at(elevation_max, idx)
           << ',' << map.at(slope, idx) << ',' << map.at(step, idx) << '\n';
  }
  std::cout << "scans=" << scans << " fusion_ms=" << fusion_ms << '\n';
}
