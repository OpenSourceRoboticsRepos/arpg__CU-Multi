// Headless exercise of the upstream CU-Multi visualization toolkit classes
// (PoseHandler, PointCloud): load GT poses + lidar timestamps, load each scan,
// interpolate its pose, transform to world, voxel-downsample, accumulate a map,
// then render it with PCLVisualizer (offscreen under Xvfb) and save a PNG.
#include <cmath>
#include <iostream>
#include <map>
#include <string>
#include <pcl/io/obj_io.h>
#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <cu_multi_vis_toolkit/pointcloud.h>
#include <cu_multi_vis_toolkit/pose.h>

int main(int argc, char **argv) {
  if (argc < 3) { std::cerr << "usage: vis_demo <seq_dir/> <out.png> [mesh.obj]\n"; return 2; }
  std::string seq = argv[1], png = argv[2];
  std::map<double, Pose> poseMap;
  std::map<double, int> tsMap;
  PointCloud pc;
  if (!PoseHandler::loadPoses(seq + "poses/", poseMap)) return 1;
  if (!pc.loadTimestamps(seq + "lidar/timestamps.txt", tsMap)) return 1;
  std::cout << "[vis] poses: " << poseMap.size() << ", lidar timestamps: " << tsMap.size() << std::endl;

  pcl::PointCloud<pcl::PointXYZI>::Ptr map(new pcl::PointCloud<pcl::PointXYZI>);
  double maxErr = 0; size_t raw = 0;
  for (size_t i = 0; i < tsMap.size(); ++i) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr c(new pcl::PointCloud<pcl::PointXYZI>), ds(new pcl::PointCloud<pcl::PointXYZI>);
    double ts;
    std::string f = seq + "lidar/pointclouds/lidar_pointcloud_" + std::to_string(i) + ".bin";
    if (!pc.setCurrentCloud(f, c) || !pc.setCurrentTimestamp((int)i, tsMap, ts)) return 1;
    raw += c->size();
    Pose p = PoseHandler::interpolatePose(ts, poseMap);
    Pose n = PoseHandler::getNearestPose(ts, poseMap);
    maxErr = std::max(maxErr, std::abs(p.x - n.x) + std::abs(p.y - n.y));
    pc.transform(c, p);
    pc.downsample(c, ds, 0.5f);
    *map += *ds;
  }
  // map consistency: road points (z ~ 0 in world) should land near z=0 after transform
  size_t ground = 0; for (auto &q : map->points) if (std::abs(q.z) < 0.1) ++ground;
  std::cout << "[vis] raw points: " << raw << ", accumulated downsampled map: " << map->size()
            << ", |z|<0.1 m: " << ground << ", interp-vs-nearest pose diff: " << maxErr << std::endl;
  pcl::io::savePCDFileBinary(png.substr(0, png.size() - 4) + ".pcd", *map);

  pcl::visualization::PCLVisualizer viewer("CU-Multi Visualization Toolkit (headless)");
  viewer.getRenderWindow()->GlobalWarningDisplayOff();
  viewer.setSize(1024, 768);
  viewer.setBackgroundColor(1, 1, 1);
  pcl::visualization::PointCloudColorHandlerGenericField<pcl::PointXYZI> h(map, "z");
  viewer.addPointCloud<pcl::PointXYZI>(map, h, "map");
  if (argc > 3) {
    pcl::PolygonMesh mesh;
    if (pcl::io::loadOBJFile(argv[3], mesh) == 0) { viewer.addPolygonMesh(mesh, "mesh"); std::cout << "[vis] mesh loaded: " << mesh.polygons.size() << " polygons" << std::endl; }
  }
  viewer.addCoordinateSystem(2.0);
  viewer.setCameraPosition(0, -90, 90, 0, 0, 0, 0, 0, 1);
  // spinOnce() segfaults in XPending with PCL 1.12/VTK 9.1 (fixed upstream in PCL 1.13); render directly
  viewer.getRenderWindow()->Render();
  viewer.saveScreenshot(png);
  std::cout << "[vis] screenshot: " << png << std::endl;
  return (map->size() > 1000 && ground > 100) ? 0 : 1;
}
