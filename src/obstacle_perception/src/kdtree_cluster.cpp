// obstacle_perception / kdtree_cluster.cpp
// 欧氏聚类：KD-Tree 半径搜索 + BFS（手写，主线） / PCL EuclideanCluster（基准）。
// 实现契约见 docs/SPEC.md §5.2。
#include "obstacle_perception/kdtree_cluster.hpp"

#include <pcl/point_cloud.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <queue>

namespace obstacle_perception {

namespace {
// 构造一个不拥有所有权的 ConstPtr 别名，避免把整片点云拷贝进 KD-Tree
Cloud::ConstPtr aliasCloud(const Cloud& cloud) {
  return Cloud::ConstPtr(&cloud, [](const Cloud*) {});
}

bool finitePoint(const PointT& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

// Treat the subset as a set of original cloud indices, regardless of is_dense.
pcl::IndicesPtr finiteUniqueIndices(const Cloud& cloud, const std::vector<int>& indices) {
  pcl::IndicesPtr selected(new std::vector<int>);
  selected->reserve(indices.size());
  std::vector<char> seen(cloud.size(), 0);
  for (int index : indices) {
    if (index < 0 || static_cast<std::size_t>(index) >= cloud.size()) {
      continue;
    }
    const auto position = static_cast<std::size_t>(index);
    if (!seen[position] && finitePoint(cloud[position])) {
      seen[position] = 1;
      selected->push_back(index);
    }
  }
  return selected;
}

void computeBboxAndCentroid(const Cloud& cloud,
                            const std::vector<int>& indices,
                            Cluster& cluster) {
  cluster.indices = indices;
  if (indices.empty()) {
    return;
  }
  Eigen::Vector3f mn = Eigen::Vector3f::Constant(std::numeric_limits<float>::max());
  Eigen::Vector3f mx = Eigen::Vector3f::Constant(std::numeric_limits<float>::lowest());
  Eigen::Vector3f sum = Eigen::Vector3f::Zero();
  for (int idx : indices) {
    const auto& p = cloud[idx];
    const Eigen::Vector3f v(p.x, p.y, p.z);
    mn = mn.cwiseMin(v);
    mx = mx.cwiseMax(v);
    sum += v;
  }
  cluster.min_pt = mn;
  cluster.max_pt = mx;
  cluster.centroid = sum / static_cast<float>(indices.size());
}

double elapsedMs(const std::chrono::steady_clock::time_point& t0) {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - t0)
      .count();
}
}  // namespace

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
  const auto t0 = std::chrono::steady_clock::now();
  const auto selected = finiteUniqueIndices(cloud, indices);
  if (selected->empty()) {
    result.elapsed_ms = elapsedMs(t0);
    return result;
  }

  // 成员标记：只在 indices 集合内的点参与聚类
  std::vector<char> in_set(cloud.size(), 0);
  for (int idx : *selected) {
    in_set[static_cast<std::size_t>(idx)] = 1;
  }

  // 只为有效子集建一次树；查询结果仍是原 cloud 下标。
  pcl::search::KdTree<PointT>::Ptr tree;
  if (params_.use_kdtree) {
    tree.reset(new pcl::search::KdTree<PointT>);
    tree->setInputCloud(aliasCloud(cloud), selected);
  }

  std::vector<char> visited(cloud.size(), 0);
  std::vector<std::vector<int>> raw_clusters;

  for (int seed : *selected) {
    if (visited[static_cast<std::size_t>(seed)]) {
      continue;
    }

    // BFS / Flood-Fill 扩展一个簇
    std::queue<int> q;
    q.push(seed);
    visited[static_cast<std::size_t>(seed)] = 1;
    std::vector<int> cur;
    while (!q.empty()) {
      const int p = q.front();
      q.pop();
      cur.push_back(p);

      if (params_.use_kdtree && tree) {
        std::vector<int> nn_idx;
        std::vector<float> nn_dist;
        if (tree->radiusSearch(cloud[p], params_.tolerance, nn_idx, nn_dist) > 0) {
          for (int nb : nn_idx) {
            if (in_set[static_cast<std::size_t>(nb)] &&
                !visited[static_cast<std::size_t>(nb)]) {
              visited[static_cast<std::size_t>(nb)] = 1;
              q.push(nb);
            }
          }
        }
      } else {
        // 暴力搜索（仅用于 KD-Tree vs 暴力 的对比实验）
        const float tol2 = params_.tolerance * params_.tolerance;
        for (int idx : *selected) {
          if (visited[static_cast<std::size_t>(idx)]) {
            continue;
          }
          const float dx = cloud[idx].x - cloud[p].x;
          const float dy = cloud[idx].y - cloud[p].y;
          const float dz = cloud[idx].z - cloud[p].z;
          if (dx * dx + dy * dy + dz * dz <= tol2) {
            visited[static_cast<std::size_t>(idx)] = 1;
            q.push(idx);
          }
        }
      }
    }

    const int size = static_cast<int>(cur.size());
    if (size >= params_.min_points && size <= params_.max_points) {
      raw_clusters.push_back(std::move(cur));
    }
  }

  result.clusters.reserve(raw_clusters.size());
  for (auto& raw : raw_clusters) {
    Cluster cluster;
    computeBboxAndCentroid(cloud, raw, cluster);
    result.clusters.push_back(std::move(cluster));
  }
  result.elapsed_ms = elapsedMs(t0);
  return result;
}

std::vector<int> ClusterExtractor::regionQuery(const Cloud& cloud,
                                               const std::vector<int>& indices,
                                               int query_index) const {
  std::vector<int> out;
  if (query_index < 0 ||
      static_cast<std::size_t>(query_index) >= cloud.size() ||
      !finitePoint(cloud[static_cast<std::size_t>(query_index)])) {
    return out;
  }
  const auto selected = finiteUniqueIndices(cloud, indices);
  if (selected->empty()) {
    return out;
  }

  if (!params_.use_kdtree) {
    // 暴力 O(n)
    const float tol2 = params_.tolerance * params_.tolerance;
    for (int idx : *selected) {
      const float dx = cloud[idx].x - cloud[query_index].x;
      const float dy = cloud[idx].y - cloud[query_index].y;
      const float dz = cloud[idx].z - cloud[query_index].z;
      if (dx * dx + dy * dy + dz * dz <= tol2) {
        out.push_back(idx);
      }
    }
    return out;
  }

  // KD-Tree 半径搜索（单次查询接口；BFS 主路径在 extractHand 里复用同一棵树）
  pcl::search::KdTree<PointT> tree;
  tree.setInputCloud(aliasCloud(cloud), selected);
  std::vector<int> nn_idx;
  std::vector<float> nn_dist;
  if (tree.radiusSearch(cloud[query_index], params_.tolerance, nn_idx, nn_dist) > 0) {
    out = std::move(nn_idx);
  }
  return out;
}

ClusterResult ClusterExtractor::extractPcl(const Cloud& cloud,
                                           const std::vector<int>& indices) const {
  ClusterResult result;
  const auto t0 = std::chrono::steady_clock::now();
  const auto selected = finiteUniqueIndices(cloud, indices);

  // 构造子点云 + 下标映射（子点云下标 → 原 cloud 下标）
  Cloud::Ptr sub(new Cloud);
  sub->reserve(selected->size());
  std::vector<int> map_sub_to_orig;
  map_sub_to_orig.reserve(selected->size());
  for (int idx : *selected) {
    sub->push_back(cloud[idx]);
    map_sub_to_orig.push_back(idx);
  }
  if (sub->empty()) {
    result.elapsed_ms = elapsedMs(t0);
    return result;
  }

  pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
  tree->setInputCloud(sub);

  std::vector<pcl::PointIndices> cluster_indices;
  pcl::EuclideanClusterExtraction<PointT> ec;
  ec.setClusterTolerance(params_.tolerance);
  ec.setMinClusterSize(params_.min_points);
  ec.setMaxClusterSize(params_.max_points);
  ec.setSearchMethod(tree);
  ec.setInputCloud(sub);
  ec.extract(cluster_indices);

  result.clusters.reserve(cluster_indices.size());
  for (const auto& ci : cluster_indices) {
    std::vector<int> orig_indices;
    orig_indices.reserve(ci.indices.size());
    for (int si : ci.indices) {
      orig_indices.push_back(map_sub_to_orig[static_cast<std::size_t>(si)]);
    }
    Cluster cluster;
    computeBboxAndCentroid(cloud, orig_indices, cluster);
    result.clusters.push_back(std::move(cluster));
  }
  result.elapsed_ms = elapsedMs(t0);
  return result;
}

}  // namespace obstacle_perception
