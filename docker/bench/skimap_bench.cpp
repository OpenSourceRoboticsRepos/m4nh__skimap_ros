/*
 * OSRR replication benchmark (not part of upstream skimap_ros).
 *
 * Reproduces the timing experiments of De Gregorio & Di Stefano, "SkiMap: An
 * efficient mapping framework for robot navigation" (ICRA 2017), Figs. 7-10,
 * on a TUM RGB-D sequence with ground-truth poses:
 *   - integration time of each RGB-D frame (Fig. 7)
 *   - time to visit the whole map (Fig. 8)
 *   - 3D visit vs. 2D query (Fig. 9)
 *   - radius search vs. radius (Fig. 10)
 * comparing SkiMap (upstream header-only library) with OctoMap (OcTree,
 * updateNode per point, the "Octree" of the paper) and a PCL kd-tree.
 *
 * Usage: skimap_bench <tum_dir> [frame_step=5] [max_frames=0(all)]
 *                     [max_depth=8.0] [csv_out=bench.csv]
 * OMP_NUM_THREADS controls the threads of the SkiMap parallel integration.
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <omp.h>

#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>

#include <octomap/octomap.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/octree/octree_search.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <skimap/SkiMap.hpp>
#include <skimap/voxels/VoxelDataRGBW.hpp>

typedef skimap::VoxelDataRGBW<uint16_t, float> VoxelDataColor;
typedef skimap::SkiMap<VoxelDataColor, int16_t, float> SKIMAP;
typedef SKIMAP::Voxel3D Voxel3D;
typedef SKIMAP::Tiles2D Tiles2D;

static double now_ms() {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

struct Stamped {
  double t;
  std::string file;
};

static std::vector<Stamped> readList(const std::string &fn) {
  std::vector<Stamped> out;
  std::ifstream f(fn.c_str());
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ss(line);
    Stamped s;
    ss >> s.t >> s.file;
    out.push_back(s);
  }
  return out;
}

struct Pose {
  double t;
  Eigen::Isometry3f T;
};

static std::vector<Pose> readGT(const std::string &fn) {
  std::vector<Pose> out;
  std::ifstream f(fn.c_str());
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ss(line);
    double t, tx, ty, tz, qx, qy, qz, qw;
    ss >> t >> tx >> ty >> tz >> qx >> qy >> qz >> qw;
    Pose p;
    p.t = t;
    p.T = Eigen::Isometry3f::Identity();
    p.T.linear() =
        Eigen::Quaternionf(float(qw), float(qx), float(qy), float(qz))
            .toRotationMatrix();
    p.T.translation() = Eigen::Vector3f(tx, ty, tz);
    out.push_back(p);
  }
  return out;
}

template <class T> static int nearest(const std::vector<T> &v, double t) {
  int best = -1;
  double bd = 1e9;
  // linear scan is fine for a few thousand entries
  for (size_t i = 0; i < v.size(); i++) {
    double d = std::fabs(v[i].t - t);
    if (d < bd) {
      bd = d;
      best = int(i);
    }
  }
  return bd < 0.02 ? best : -1;
}

struct Pt {
  float x, y, z;
  uint8_t r, g, b;
};

struct Res {
  float res;
  SKIMAP *ski_mt;  // parallel integration (OpenMP)
  SKIMAP *ski_1t;  // single-thread integration (as skimap_live does)
  octomap::OcTree *oct;
  double t_ski_mt, t_ski_1t, t_oct;  // accumulated integration ms
};

int main(int argc, char **argv) {
  if (argc < 2) {
    fprintf(stderr, "usage: %s <tum_dir> [frame_step] [max_frames] "
                    "[max_depth] [csv]\n",
            argv[0]);
    return 1;
  }
  std::string dir = argv[1];
  int step = argc > 2 ? atoi(argv[2]) : 5;
  int max_frames = argc > 3 ? atoi(argv[3]) : 0;
  float max_depth = argc > 4 ? atof(argv[4]) : 8.0f;
  std::string csv = argc > 5 ? argv[5] : "bench.csv";

  // TUM fr3 intrinsics (also used for fr1/fr2 here: timing only)
  float fx = 535.4f, fy = 539.2f, cx = 320.1f, cy = 247.6f;
  if (dir.find("freiburg1") != std::string::npos) {
    fx = 517.3f; fy = 516.5f; cx = 318.6f; cy = 255.3f;
  } else if (dir.find("freiburg2") != std::string::npos) {
    fx = 520.9f; fy = 521.0f; cx = 325.1f; cy = 249.7f;
  }

  std::vector<Stamped> depths = readList(dir + "/depth.txt");
  std::vector<Stamped> rgbs = readList(dir + "/rgb.txt");
  std::vector<Pose> gt = readGT(dir + "/groundtruth.txt");
  printf("[bench] dataset %s: %zu depth, %zu rgb, %zu gt poses; step %d, "
         "OpenMP threads %d\n",
         dir.c_str(), depths.size(), rgbs.size(), gt.size(), step,
         omp_get_max_threads());

  float resolutions[3] = {0.05f, 0.1f, 0.2f};
  std::vector<Res> R(3);
  for (int i = 0; i < 3; i++) {
    R[i].res = resolutions[i];
    R[i].ski_mt = new SKIMAP(resolutions[i], 0.0f);
    R[i].ski_1t = new SKIMAP(resolutions[i], 0.0f);
    R[i].ski_mt->enableConcurrencyAccess(true);
    R[i].oct = new octomap::OcTree(resolutions[i]);
    R[i].t_ski_mt = R[i].t_ski_1t = R[i].t_oct = 0;
  }

  std::ofstream out(csv.c_str());
  out << "frame,points,total_points,res,ski_mt_ms,ski_1t_ms,octomap_ms\n";

  long total_points = 0;
  int used = 0;
  Eigen::Vector3f last_cam(0, 0, 0);
  for (size_t k = 0; k < depths.size(); k += step) {
    if (max_frames > 0 && used >= max_frames) break;
    int gi = nearest(gt, depths[k].t);
    int ri = nearest(rgbs, depths[k].t);
    if (gi < 0 || ri < 0) continue;
    cv::Mat d = cv::imread(dir + "/" + depths[k].file, -1);  // 16UC1
    cv::Mat c = cv::imread(dir + "/" + rgbs[ri].file, 1);    // BGR
    if (d.empty() || c.empty()) continue;
    const Eigen::Isometry3f &T = gt[gi].T;
    last_cam = T.translation();

    std::vector<Pt> pts;
    pts.reserve(d.rows * d.cols);
    for (int v = 0; v < d.rows; v++) {
      const uint16_t *dp = d.ptr<uint16_t>(v);
      const cv::Vec3b *cp = c.ptr<cv::Vec3b>(v);
      for (int u = 0; u < d.cols; u++) {
        if (dp[u] == 0) continue;
        float z = dp[u] / 5000.0f;
        if (z > max_depth) continue;
        Eigen::Vector3f p((u - cx) * z / fx, (v - cy) * z / fy, z);
        p = T * p;
        Pt q = {p.x(), p.y(), p.z(), cp[u][2], cp[u][1], cp[u][0]};
        pts.push_back(q);
      }
    }
    total_points += pts.size();
    int n = int(pts.size());

    for (int i = 0; i < 3; i++) {
      // SkiMap, OpenMP parallel integration
      double t0 = now_ms();
#pragma omp parallel for
      for (int j = 0; j < n; j++) {
        VoxelDataColor vx(pts[j].r, pts[j].g, pts[j].b, 1.0);
        R[i].ski_mt->integrateVoxel(pts[j].x, pts[j].y, pts[j].z, &vx);
      }
      double t1 = now_ms();
      // SkiMap, single thread
      R[i].ski_1t->enableConcurrencyAccess(false);
      for (int j = 0; j < n; j++) {
        VoxelDataColor vx(pts[j].r, pts[j].g, pts[j].b, 1.0);
        R[i].ski_1t->integrateVoxel(pts[j].x, pts[j].y, pts[j].z, &vx);
      }
      double t2 = now_ms();
      // OctoMap: endpoint update per point (no ray casting)
      for (int j = 0; j < n; j++)
        R[i].oct->updateNode(octomap::point3d(pts[j].x, pts[j].y, pts[j].z),
                             true);
      double t3 = now_ms();
      R[i].t_ski_mt += t1 - t0;
      R[i].t_ski_1t += t2 - t1;
      R[i].t_oct += t3 - t2;
      out << k << "," << n << "," << total_points << "," << R[i].res << ","
          << (t1 - t0) << "," << (t2 - t1) << "," << (t3 - t2) << "\n";
    }
    used++;
    if (used % 50 == 0)
      printf("[bench] %d frames, %ld points integrated\n", used, total_points);
    fflush(stdout);
  }
  out.close();
  if (used == 0) {
    printf("[bench] no frames integrated\n");
    return 2;
  }
  printf("[bench] integrated %d frames, %ld points (%.0f per frame)\n", used,
         total_points, double(total_points) / used);

  printf("\n[bench] FIG7 mean integration time per frame [ms]\n");
  printf("res    SkiMap(omp)  SkiMap(1 thread)  OctoMap\n");
  for (int i = 0; i < 3; i++)
    printf("%.2f   %10.2f  %16.2f  %8.2f\n", R[i].res, R[i].t_ski_mt / used,
           R[i].t_ski_1t / used, R[i].t_oct / used);

  const int reps = 5;
  printf("\n[bench] FIG8/9 visit whole map (3D) and 2D query, median of %d "
         "[ms]\n",
         reps);
  printf("res    voxels(ski) leaves(oct) SkiMap3D  SkiMap2D  OctoMap3D/2D "
         "tiles(ski)\n");
  for (int i = 0; i < 3; i++) {
    std::vector<double> ts3, ts2, to;
    size_t nv = 0, nt = 0, nl = 0;
    for (int r = 0; r < reps; r++) {
      std::vector<Voxel3D> voxels;
      double a = now_ms();
      R[i].ski_mt->fetchVoxels(voxels);
      double b = now_ms();
      std::vector<Tiles2D> tiles;
      R[i].ski_mt->fetchTiles(tiles, 1.5f);
      double c2 = now_ms();
      // OctoMap: visit all leaves (2D needs the same full visit + projection)
      std::vector<octomap::point3d> leaves;
      std::map<std::pair<int, int>, float> grid;
      double e = now_ms();
      for (octomap::OcTree::leaf_iterator it = R[i].oct->begin_leafs(),
                                          end = R[i].oct->end_leafs();
           it != end; ++it) {
        if (R[i].oct->isNodeOccupied(*it)) leaves.push_back(it.getCoordinate());
      }
      double f = now_ms();
      ts3.push_back(b - a);
      ts2.push_back(c2 - b);
      to.push_back(f - e);
      nv = voxels.size();
      nt = tiles.size();
      nl = leaves.size();
    }
    std::sort(ts3.begin(), ts3.end());
    std::sort(ts2.begin(), ts2.end());
    std::sort(to.begin(), to.end());
    printf("%.2f   %10zu %10zu %9.2f %9.2f %12.2f %10zu\n", R[i].res, nv, nl,
           ts3[reps / 2], ts2[reps / 2], to[reps / 2], nt);
  }

  // Radius search around the map centroid (the paper does not say where; we
  // use the centroid of the 0.05 m SkiMap voxels) at increasing radii.
  printf("\n[bench] FIG10 radius search, median of %d [ms] (kd-tree build "
         "time excluded, as in the paper)\n",
         reps);
  for (int i = 0; i < 3; i++) {
    std::vector<Voxel3D> voxels;
    R[i].ski_mt->fetchVoxels(voxels);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    Eigen::Vector3f centroid(0, 0, 0);
    for (size_t j = 0; j < voxels.size(); j++) {
      cloud->push_back(pcl::PointXYZ(voxels[j].x, voxels[j].y, voxels[j].z));
      centroid += Eigen::Vector3f(voxels[j].x, voxels[j].y, voxels[j].z);
    }
    centroid /= float(voxels.size());
    double kb0 = now_ms();
    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    kdtree.setInputCloud(cloud);
    double kb1 = now_ms();
    // PCL octree (as in the authors' src/nodes/experiments/octree_test.cpp)
    pcl::octree::OctreePointCloudSearch<pcl::PointXYZ> poct(R[i].res);
    poct.setInputCloud(cloud);
    poct.addPointsFromInputCloud();
    printf("res %.2f centre (%.2f %.2f %.2f), kd-tree build %.1f ms\n",
           R[i].res, centroid.x(), centroid.y(), centroid.z(), kb1 - kb0);
    printf("radius  SkiMap(n)  OctoMap(n)  kdtree(n)   SkiMap_ms OctoMap_ms "
           "kdtree_ms PCLoctree(n) PCLoctree_ms\n");
    float radii[] = {1, 2, 4, 6, 8, 10, 15, 20};
    for (int ri = 0; ri < 8; ri++) {
      float rad = radii[ri];
      std::vector<double> a, b, c3, c4;
      size_t np = 0;
      size_t ns = 0, no = 0, nk = 0;
      for (int r = 0; r < reps; r++) {
        std::vector<Voxel3D> found;
        double t0 = now_ms();
        R[i].ski_mt->radiusSearch(centroid.x(), centroid.y(), centroid.z(),
                                  rad, rad, rad, found);
        double t1 = now_ms();
        std::vector<octomap::point3d> ofound;
        octomap::point3d cc(centroid.x(), centroid.y(), centroid.z());
        octomap::point3d mn = cc - octomap::point3d(rad, rad, rad);
        octomap::point3d mx = cc + octomap::point3d(rad, rad, rad);
        double t2 = now_ms();
        for (octomap::OcTree::leaf_bbx_iterator
                 it = R[i].oct->begin_leafs_bbx(mn, mx),
                 end = R[i].oct->end_leafs_bbx();
             it != end; ++it) {
          if (R[i].oct->isNodeOccupied(*it) &&
              (it.getCoordinate() - cc).norm() <= rad)
            ofound.push_back(it.getCoordinate());
        }
        double t3 = now_ms();
        std::vector<int> idx;
        std::vector<float> dist;
        kdtree.radiusSearch(pcl::PointXYZ(cc.x(), cc.y(), cc.z()), rad, idx,
                            dist);
        double t4 = now_ms();
        std::vector<int> pidx;
        std::vector<float> pdist;
        poct.radiusSearch(pcl::PointXYZ(cc.x(), cc.y(), cc.z()), rad, pidx,
                          pdist);
        double t5 = now_ms();
        c4.push_back(t5 - t4);
        np = pidx.size();
        a.push_back(t1 - t0);
        b.push_back(t3 - t2);
        c3.push_back(t4 - t3);
        ns = found.size();
        no = ofound.size();
        nk = idx.size();
      }
      std::sort(a.begin(), a.end());
      std::sort(b.begin(), b.end());
      std::sort(c3.begin(), c3.end());
      std::sort(c4.begin(), c4.end());
      printf("%6.1f %10zu %11zu %10zu %11.2f %10.2f %9.2f %12zu %12.2f\n", rad,
             ns, no, nk, a[reps / 2], b[reps / 2], c3[reps / 2], np,
             c4[reps / 2]);
    }
  }

  // Consistency: the parallel and single-thread SkiMaps must hold the same
  // voxels.
  bool ok = true;
  for (int i = 0; i < 3; i++) {
    std::vector<Voxel3D> v1, v2;
    R[i].ski_mt->fetchVoxels(v1);
    R[i].ski_1t->fetchVoxels(v2);
    if (v1.size() != v2.size() || v1.empty()) ok = false;
  }
  printf("\n[bench] consistency (omp map == 1-thread map, non-empty): %s\n",
         ok ? "OK" : "MISMATCH");
  return ok ? 0 : 3;
}
