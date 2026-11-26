// obstacle_perception / kdtree_cluster.hpp
// 欧氏聚类：KD-Tree 半径搜索 + BFS（手写，主线） / PCL EuclideanCluster（基准）
#pragma once

#include <vector>

#include "obstacle_perception/types.hpp"

namespace obstacle_perception {

class ClusterExtractor {
 public:
  struct Params {
    float tolerance{0.15F};      // 邻域半径 (m)
    int min_points{15};          // 小于此点数丢弃
    int max_points{5000};        // 大于此点数丢弃（多半是地面残留/墙）
    bool use_kdtree{true};       // true=KD-Tree 加速；false=暴力搜索（仅用于对比实验）
  };

  explicit ClusterExtractor(const Params& params);

  // 主入口
  // - method == "hand" → 走 extractHand
  // - method == "pcl"  → 走 extractPcl
  // indices 按集合处理：忽略重复/越界下标和非有限 XYZ 点，输出保留原 cloud 下标。
  ClusterResult extract(const CloudConstPtr& cloud,
                        const std::vector<int>& indices,
                        const std::string& method) const;

  // 手写实现：BFS/Flood-Fill
  // indices：参与聚类的点索引（一般是 nonground_indices），清理规则同主入口。
  ClusterResult extractHand(const Cloud& cloud,
                            const std::vector<int>& indices) const;

  // 供测试：查询某点半径内的邻居索引。use_kdtree 决定走 KD-Tree 还是暴力。
  // 查询点可在 indices 外；越界或非有限查询点返回空，邻居遵守同样的集合规则。
  std::vector<int> regionQuery(const Cloud& cloud,
                               const std::vector<int>& indices,
                               int query_index) const;

 private:
  ClusterResult extractPcl(const Cloud& cloud,
                           const std::vector<int>& indices) const;

  Params params_;
};

}  // namespace obstacle_perception
