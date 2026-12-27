// Conservative PCL MovingLeastSquares file interface.
// Input/output XYZ metres. RGB is transferred separately in Python when needed.
#include <pcl/io/ply_io.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/surface/mls.h>

#include <cerrno>
#include <cstdlib>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "usage: f35_pcl_mls input.ply output.ply radius_m [order=2] [threads=4]\n";
    return 2;
  }
  const std::string input_path = argv[1];
  const std::string output_path = argv[2];
  const double radius = std::stod(argv[3]);
  const int order = argc > 4 ? std::stoi(argv[4]) : 2;
  const int threads = argc > 5 ? std::stoi(argv[5]) : 4;
  if (!(radius > 0.0) || order < 0) {
    std::cerr << "invalid radius/order\n";
    return 2;
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr input(new pcl::PointCloud<pcl::PointXYZ>);
  if (pcl::io::loadPLYFile<pcl::PointXYZ>(input_path, *input) != 0 || input->empty()) {
    std::cerr << "failed to load non-empty PLY: " << input_path << "\n";
    return 3;
  }
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  pcl::MovingLeastSquares<pcl::PointXYZ, pcl::PointXYZ> mls;
  mls.setInputCloud(input);
  mls.setSearchMethod(tree);
  mls.setSearchRadius(radius);
  mls.setPolynomialOrder(order);
  mls.setComputeNormals(false);
  mls.setNumberOfThreads(static_cast<unsigned>(threads));

  pcl::PointCloud<pcl::PointXYZ> output;
  try {
    mls.process(output);
  } catch (const std::exception& exc) {
    std::cerr << "MLS exception: " << exc.what() << "\n";
    return 4;
  }
  if (output.empty()) {
    std::cerr << "MLS produced empty cloud\n";
    return 5;
  }
  if (pcl::io::savePLYFileBinary(output_path, output) != 0) {
    std::cerr << "failed to save: " << output_path << "\n";
    return 6;
  }
  std::cout << "input_points=" << input->size() << " output_points=" << output.size()
            << " radius_m=" << radius << " order=" << order << "\n";
  return 0;
}
