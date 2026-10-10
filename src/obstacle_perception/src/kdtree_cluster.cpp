// obstacle_perception / kdtree_cluster.cpp
// 【你手写】W5 的核心任务。实现前请先读 docs/SPEC.md §5.2。
#include "obstacle_perception/kdtree_cluster.hpp"

#include <algorithm>
#include <cmath>
#include <queue>

namespace obstacle_perception {

ClusterExtractor::ClusterExtractor(const Params& params) : params_(params) {}

ClusterResult ClusterExtractor::extract(const CloudConstPtr& cloud,
                                        const std::vector<int>& indices,
                                        const std::string& method) const {
  ClusterResult result;
  if (!cloud || indices.empty()) {
    return result;
  }

  if (method == "hand") {
    return extractHand(*cloud, indices);
  }
  if (method == "pcl") {
    return extractPcl(*cloud, indices);
  }
  return result;
}

ClusterResult ClusterExtractor::extractHand(const Cloud& cloud,
                                            const std::vector<int>& indices) const {
  ClusterResult result;

  // TODO(你, W5)：BFS / Flood-Fill（SPEC §5.2）
  //
  // 数据结构建议：
  //   std::vector<char> visited(cloud.size(), 0);
  //   std::vector<std::vector<int>> clusters;   // 每簇存的点索引
  //
  // 流程：
  //   for (int seed : indices)
  //     if (visited[seed]) continue;
  //     std::queue<int> q; q.push(seed); visited[seed] = 1;
  //     std::vector<int> cur;
  //     while (!q.empty())
  //       int p = q.front(); q.pop(); cur.push_back(p);
  //       for (int nb : regionQuery(cloud, indices, p))
  //         if (!visited[nb]) { visited[nb] = 1; q.push(nb); }
  //     if ((int)cur.size() >= params_.min_points && (int)cur.size() <= params_.max_points)
  //       clusters.push_back(cur);
  //
  // 然后对每簇算 min_pt / max_pt / centroid 填入 Cluster。
  // 计时：写入 result.elapsed_ms。
  //
  // 注意：regionQuery 内部是否用 KD-Tree 由 params_.use_kdtree 决定。
  //      默认必须走 KD-Tree；暴力分支只用于性能对比实验。

  (void)cloud;
  (void)indices;
  return result;
}

std::vector<int> ClusterExtractor::regionQuery(const Cloud& cloud,
                                               const std::vector<int>& indices,
                                               int query_index) const {
  // TODO(你, W5)：
  //   use_kdtree == true  → 用 pcl::search::KdTree / pcl::KdTreeFLANN 做 radiusSearch
  //                         （注意：KD-Tree 要在整个 cloud 上建一次，不要每点重建！）
  //   use_kdtree == false → 暴力遍历 indices，|p - q| <= tolerance 的留下（仅供对比）
  // 返回的是点索引（指向 cloud），不是 indices 数组的下标。
  (void)cloud; (void)indices; (void)query_index;
  return {};
}

ClusterResult ClusterExtractor::extractPcl(const Cloud& cloud,
                                           const std::vector<int>& indices) const {
  // TODO(你, W5, 对比实验用)：
  //   1) 构造 indices 子点云（pcl::ExtractIndices 或手工拷贝）
  //   2) pcl::EuclideanClusterExtraction<pcl::PointXYZ>
  //      setClusterTolerance(cluster_tolerance) / setMinClusterSize / setMaxClusterSize
  //   3) 把 PCL 输出的 cluster（子云下标）映射回原始 cloud 索引
  (void)cloud; (void)indices;
  return {};
}

}  // namespace obstacle_perception
