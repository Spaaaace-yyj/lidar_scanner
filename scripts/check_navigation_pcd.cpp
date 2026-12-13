// End-to-end interoperability check using PCL's real PCD loader and the same
// transformPointCloud operation as LCRM small_gicp_relocalization::loadGlobalMap.
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

int main(int argc, char **argv) {
  if (argc != 19) { std::cerr << "scan.pcd map_frame.pcd followed by 16 TF matrix values\n"; return 2; }
  try {
    Eigen::Matrix4d transform;
    for (int i=0; i<16; ++i) transform(i/4,i%4)=std::stod(argv[3+i]);
    pcl::PointCloud<pcl::PointXYZI> file, expected, actual;
    if (pcl::io::loadPCDFile(argv[1], file)<0 || pcl::io::loadPCDFile(argv[2], expected)<0) return 3;
    if (file.empty() || file.size()!=expected.size()) return 4;
    pcl::transformPointCloud(file, actual, transform);
    double worst=0.;
    for (std::size_t i=0; i<actual.size(); ++i) {
      const auto &a=actual[i]; const auto &e=expected[i];
      const double error=std::sqrt(std::pow(a.x-e.x,2)+std::pow(a.y-e.y,2)+std::pow(a.z-e.z,2));
      if (!std::isfinite(error) || a.intensity!=e.intensity) return 5;
      worst=std::max(worst,error);
    }
    std::cout << "PCL loaded " << actual.size() << " points; runtime TF max error=" << worst << " m\n";
    return worst<2e-5?0:6;
  } catch (const std::exception &error) { std::cerr << error.what() << '\n'; return 7; }
}
