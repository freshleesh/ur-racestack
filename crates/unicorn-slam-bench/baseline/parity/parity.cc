// Cartographer C++ parity harness: reads parity_input.txt (written by
// `cargo run -p unicorn-slam --example parity_inputs`), runs Cartographer's own 2D components
// and prints their outputs for the Rust tests. Built and run in unicorn-slam-baseline:jazzy.
// Uses Cartographer (Apache-2.0), Copyright 2016 The Cartographer Authors.
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/2d/probability_grid_range_data_inserter_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/ceres_scan_matcher_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/fast_correlative_scan_matcher_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/real_time_correlative_scan_matcher_2d.h"
#include "cartographer/mapping/value_conversion_tables.h"
#include "cartographer/sensor/internal/voxel_filter.h"
#include "cartographer/sensor/range_data.h"

using namespace cartographer;

static sensor::PointCloud ReadCloud(std::istream& in, int n) {
  std::vector<sensor::RangefinderPoint> pts;
  for (int i = 0; i < n; ++i) {
    std::string a, b; in >> a >> b;
    pts.push_back({Eigen::Vector3f(std::strtof(a.c_str(), nullptr), std::strtof(b.c_str(), nullptr), 0.f)});
  }
  return sensor::PointCloud(pts);
}

int main(int argc, char** argv) {
  std::ifstream in(argv[1]);
  mapping::ValueConversionTables tables;
  mapping::ProbabilityGrid grid(mapping::MapLimits(0.05, Eigen::Vector2d(2.5, 2.5), mapping::CellLimits(100, 100)), &tables);
  mapping::proto::ProbabilityGridRangeDataInserterOptions2D io;
  io.set_hit_probability(0.55); io.set_miss_probability(0.49); io.set_insert_free_space(true);
  mapping::ProbabilityGridRangeDataInserter2D inserter(io);
  std::string tok;
  printf("%.9g\n", 0.0);
  while (in >> tok) {
    if (tok == "insert") { int n; in >> n; }
    else if (tok == "scan") {
      std::string ox, oy; int nr, nm; in >> ox >> oy >> nr >> nm;
      sensor::RangeData rd{Eigen::Vector3f(std::strtof(ox.c_str(), nullptr), std::strtof(oy.c_str(), nullptr), 0.f), ReadCloud(in, nr), ReadCloud(in, nm)};
      inserter.Insert(rd, &grid);
    } else if (tok == "voxel") {
      std::string r; int n; in >> r >> n;
      auto c = ReadCloud(in, n);
      auto f = sensor::VoxelFilter(c, std::strtof(r.c_str(), nullptr));
      printf("voxel %zu\n", f.size());
      for (auto& p : f) printf("%.9g %.9g\n", p.position.x(), p.position.y());
    } else if (tok == "adaptive") {
      std::string ml, mr; int mn, n; in >> ml >> mn >> mr >> n;
      sensor::proto::AdaptiveVoxelFilterOptions o;
      o.set_max_length(std::strtof(ml.c_str(), nullptr)); o.set_min_num_points(mn); o.set_max_range(std::strtof(mr.c_str(), nullptr));
      auto f = sensor::AdaptiveVoxelFilter(ReadCloud(in, n), o);
      printf("adaptive %zu\n", f.size());
      for (auto& p : f) printf("%.9g %.9g\n", p.position.x(), p.position.y());
    } else if (tok == "query") {
      int n; std::string x, y, t; in >> n >> x >> y >> t;
      auto cloud = ReadCloud(in, n);
      transform::Rigid2d init({std::strtod(x.c_str(), nullptr), std::strtod(y.c_str(), nullptr)}, std::strtod(t.c_str(), nullptr));
      // Grid dump.
      const auto& l = grid.limits();
      printf("grid %.17g %.17g %.17g %d %d\n", l.resolution(), l.max().x(), l.max().y(), l.cell_limits().num_x_cells, l.cell_limits().num_y_cells);
      const auto gp = grid.ToProto();
      for (int yy = 0; yy < l.cell_limits().num_y_cells; ++yy) {
        for (int xx = 0; xx < l.cell_limits().num_x_cells; ++xx) {
          printf("%d ", (int)gp.cells(xx + yy * l.cell_limits().num_x_cells));
        }
        printf("\n");
      }
      mapping::scan_matching::proto::RealTimeCorrelativeScanMatcherOptions ro;
      ro.set_linear_search_window(0.1); ro.set_angular_search_window(20. * M_PI / 180.);
      ro.set_translation_delta_cost_weight(0.1); ro.set_rotation_delta_cost_weight(0.1);
      mapping::scan_matching::RealTimeCorrelativeScanMatcher2D rt(ro);
      transform::Rigid2d rp;
      double rs = rt.Match(init, cloud, grid, &rp);
      printf("rtcsm %.17g %.17g %.17g %.9g\n", rp.translation().x(), rp.translation().y(), rp.rotation().angle(), rs);
      mapping::scan_matching::proto::FastCorrelativeScanMatcherOptions2D fo;
      fo.set_linear_search_window(1.0); fo.set_angular_search_window(30. * M_PI / 180.); fo.set_branch_and_bound_depth(7);
      mapping::scan_matching::FastCorrelativeScanMatcher2D fm(grid, fo);
      float fs = 0; transform::Rigid2d fp;
      bool ok = fm.Match(init, cloud, 0.5f, &fs, &fp);
      printf("fast %d %.17g %.17g %.17g %.9g\n", ok ? 1 : 0, fp.translation().x(), fp.translation().y(), fp.rotation().angle(), fs);
      mapping::scan_matching::proto::CeresScanMatcherOptions2D co;
      co.set_occupied_space_weight(1.); co.set_translation_weight(10.); co.set_rotation_weight(40.);
      co.mutable_ceres_solver_options()->set_use_nonmonotonic_steps(false);
      co.mutable_ceres_solver_options()->set_max_num_iterations(20);
      co.mutable_ceres_solver_options()->set_num_threads(1);
      mapping::scan_matching::CeresScanMatcher2D cm(co);
      transform::Rigid2d cp; ceres::Solver::Summary sum;
      cm.Match(init.translation(), rp, cloud, grid, &cp, &sum);
      printf("ceres %.17g %.17g %.17g %.9g\n", cp.translation().x(), cp.translation().y(), cp.rotation().angle(), sum.final_cost);
      // Low-weight variant (localization rotation weight 0.1).
      co.set_rotation_weight(0.1);
      mapping::scan_matching::CeresScanMatcher2D cm2(co);
      cm2.Match(init.translation(), rp, cloud, grid, &cp, &sum);
      printf("ceres_rw0.1 %.17g %.17g %.17g %.9g\n", cp.translation().x(), cp.translation().y(), cp.rotation().angle(), sum.final_cost);
    }
  }
  return 0;
}
