#pragma once

#include <vector>

#include "spatial_hash/grid.h"
#include "spatial_hash/neighbor_utils.h"

namespace spatial_hash {

template <typename BlockT>
class VoxelLayer;

/**
 * @brief Neighbor search over voxel layers. For now only supports searching over const layers.
 */
template <typename BlockT>
struct VoxelNeighborSearch : public NeighborSearch {
  using VoxelType = typename BlockT::VoxelType;

  VoxelNeighborSearch(const VoxelLayer<BlockT>& layer, size_t connectivity);

  virtual ~VoxelNeighborSearch() = default;

  /**
   * @brief Get the global voxel indices of all neighbors of a given voxel.
   * @param index The global voxel index of the voxel to find neighbors for.
   * @param include_self Whether to include the voxel itself in the list of neighbors.
   */
  GlobalIndices neighborIndices(const GlobalIndex& index, const bool include_self = false) const {
    return NeighborSearch::neighborIndices(index, include_self);
  }

  /**
   * @brief Get the indices of all neighbors of a given voxel.
   * @param key The key of the voxel to find neighbors for.
   * @param include_self Whether to include the voxel itself in the list of neighbors.
   */
  std::vector<VoxelKey> neighborKeys(const VoxelKey& key, const bool include_self = false) const;

  /**
   * @brief Get pointers to all allocated neighbor voxels of a given voxel.
   * @param index The global voxel index of the voxel to find neighbors for.
   * @param include_self Whether to include the voxel itself in the list of neighbors.
   */
  std::vector<const VoxelType*> neighborVoxels(const GlobalIndex& index,
                                               const bool include_self = false) const;

  /**
   * @brief Get pointers to all allocated neighbor voxels of a given voxel.
   * @param key The key of the voxel to find neighbors for.
   * @param include_self Whether to include the voxel itself in the list of neighbors.
   */
  std::vector<const VoxelType*> neighborVoxels(const VoxelKey& key,
                                               const bool include_self = false) const {
    return neighborVoxels(globalIndexFromKey(key, layer_.voxels_per_side), include_self);
  }

  // TODO(lschmid): In the future support a non-const version of this that can also allocated
  // neighbor voxel blocks.

 protected:
  const VoxelLayer<BlockT>& layer_;
};

template <typename BlockT>
VoxelNeighborSearch<BlockT>::VoxelNeighborSearch(const VoxelLayer<BlockT>& layer,
                                                 size_t connectivity)
    : NeighborSearch(connectivity), layer_(layer) {}

template <typename BlockT>
std::vector<VoxelKey> VoxelNeighborSearch<BlockT>::neighborKeys(const VoxelKey& key,
                                                                const bool include_self) const {
  std::vector<VoxelKey> neighbors;
  neighbors.reserve(static_cast<size_t>(connectivity) + static_cast<size_t>(include_self));
  for (const auto& neighbor_index :
       neighborIndices(globalIndexFromKey(key, layer_.voxels_per_side), include_self)) {
    neighbors.push_back(keyFromGlobalIndex(neighbor_index, layer_.voxels_per_side));
  }

  return neighbors;
}

template <typename BlockT>
std::vector<const typename VoxelNeighborSearch<BlockT>::VoxelType*>
VoxelNeighborSearch<BlockT>::neighborVoxels(const GlobalIndex& index,
                                            const bool include_self) const {
  std::vector<const VoxelType*> neighbors;
  neighbors.reserve(static_cast<size_t>(connectivity) + static_cast<size_t>(include_self));
  for (const auto& neighbor_index : neighborIndices(index, include_self)) {
    const auto voxel = layer_.getVoxelPtr(neighbor_index);
    if (voxel) {
      neighbors.push_back(voxel);
    }
  }

  return neighbors;
}

}  // namespace spatial_hash
