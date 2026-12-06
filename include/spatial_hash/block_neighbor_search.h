#pragma once

#include <vector>

#include "spatial_hash/neighbor_utils.h"

namespace spatial_hash {

template <typename BlockT>
class Layer;

/**
 * @brief Neighbor search over block layers. For now only supports searching over const layers.
 */
template <typename BlockT>
struct BlockNeighborSearch : public NeighborSearch {
  BlockNeighborSearch(const Layer<BlockT>& layer, size_t connectivity);
  virtual ~BlockNeighborSearch() = default;

  /**
   * @brief Get pointers to all allocated neighbor blocks of a given block.
   * @param block_index The index of the block to find neighbors for.
   * @param include_self Whether to include the block itself in the list of neighbors.
   */
  std::vector<const BlockT*> neighborBlocks(const BlockIndex& block_index,
                                            const bool include_self = false) const;

  // TODO(lschmid): In the future support a non-const version of this that can also allocated
  // neighbor blocks.

 protected:
  const Layer<BlockT>& layer_;
};

template <typename BlockT>
BlockNeighborSearch<BlockT>::BlockNeighborSearch(const Layer<BlockT>& layer, size_t connectivity)
    : NeighborSearch(connectivity), layer_(layer) {}

template <typename BlockT>
std::vector<const BlockT*> BlockNeighborSearch<BlockT>::neighborBlocks(
    const BlockIndex& block_index,
    const bool include_self) const {
  std::vector<const BlockT*> neighbors;
  neighbors.reserve(static_cast<size_t>(connectivity) + static_cast<size_t>(include_self));
  for (const auto& index : neighborIndices(block_index, include_self)) {
    const auto block = layer_.getBlockPtr(index);
    if (block) {
      neighbors.push_back(block.get());
    }
  }

  return neighbors;
}

}  // namespace spatial_hash
