// End-to-end interoperability check using PCL's real PCD loader and the same
// AS-IS loading as dev_new_urdf small_gicp_relocalization::loadGlobalMap.
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

int main(int argc, char **argv) {
  if (argc != 3) { std::cerr << "scan.pcd map_frame.pcd\n"; return 2; }
  try {
    pcl::PointCloud<pcl::PointXYZ> actual;
    pcl::PointCloud<pcl::PointXYZI> file, expected;
    if (pcl::io::loadPCDFile(argv[1], actual)<0 || pcl::io::loadPCDFile(argv[1], file)<0 || pcl::io::loadPCDFile(argv[2], expected)<0) return 3;
    if (actual.empty() || actual.size()!=expected.size() || file.size()!=expected.size()) return 4;
    double worst=0.;
    for (std::size_t i=0; i<actual.size(); ++i) {
      const auto &a=actual[i]; const auto &e=expected[i];
      const double error=std::sqrt(std::pow(a.x-e.x,2)+std::pow(a.y-e.y,2)+std::pow(a.z-e.z,2));
      if (!std::isfinite(error) || file[i].intensity!=e.intensity) return 5;
      worst=std::max(worst,error);
    }
    std::cout << "PCL loaded " << actual.size() << " map points AS-IS; max coordinate error=" << worst << " m\n";
    return worst==0.?0:6;
  } catch (const std::exception &error) { std::cerr << error.what() << '\n'; return 7; }
}
