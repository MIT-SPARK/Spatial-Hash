/** -----------------------------------------------------------------------------
 * Copyright (c) 2024 Massachusetts Institute of Technology.
 * All Rights Reserved.
 *
 * AUTHORS:     Lukas Schmid <lschmid@mit.edu>
 * AFFILIATION: MIT SPARK Lab, Massachusetts Institute of Technology
 * YEAR:        2024
 * LICENSE:     BSD 3-Clause
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * -------------------------------------------------------------------------- */
#include "spatial_hash/grid.h"

#include <cstdint>

namespace spatial_hash {

namespace {

size_t countTrailingZeros(size_t value) {
#if defined(__GNUC__) || defined(__clang__)
  return static_cast<size_t>(__builtin_ctzll(static_cast<uint64_t>(value)));
#else
  size_t count = 0;
  while ((value & 1) == 0) {
    value >>= 1;
    ++count;
  }
  return count;
#endif
}

}  // namespace

BlockIndex blockIndexFromGlobalIndex(const GlobalIndex& global_index,
                                     const size_t voxels_per_side) {
  return BlockIndex(global_index.x() / voxels_per_side,
                    global_index.y() / voxels_per_side,
                    global_index.z() / voxels_per_side);
}

VoxelIndex localIndexFromGlobalIndex(const GlobalIndex& global_index,
                                     const size_t voxels_per_side) {
  return VoxelIndex(global_index.x() % voxels_per_side,
                    global_index.y() % voxels_per_side,
                    global_index.z() % voxels_per_side);
}

GlobalIndex globalIndexFromLocalIndices(const BlockIndex& block_index,
                                        const VoxelIndex& local_index,
                                        const size_t voxels_per_side) {
  return GlobalIndex(local_index.x() + block_index.x() * voxels_per_side,
                     local_index.y() + block_index.y() * voxels_per_side,
                     local_index.z() + block_index.z() * voxels_per_side);
}

GlobalIndex globalIndexFromKey(const VoxelKey& key, const size_t voxels_per_side) {
  return globalIndexFromLocalIndices(key.first, key.second, voxels_per_side);
}

VoxelKey keyFromGlobalIndex(const GlobalIndex& global_index, const size_t voxels_per_side) {
  return VoxelKey(blockIndexFromGlobalIndex(global_index, voxels_per_side),
                  localIndexFromGlobalIndex(global_index, voxels_per_side));
}

VoxelIndex voxelIndexFromLinearIndex(const size_t linear_index, const size_t voxels_per_side) {
  if (voxels_per_side != 0 && (voxels_per_side & (voxels_per_side - 1)) == 0) {
    const size_t shift = countTrailingZeros(voxels_per_side);
    const size_t mask = voxels_per_side - 1;
    const size_t yz = linear_index >> shift;
    return VoxelIndex(static_cast<int>(linear_index & mask),
                      static_cast<int>(yz & mask),
                      static_cast<int>(yz >> shift));
  }
  const size_t yz = linear_index / voxels_per_side;
  const size_t x = linear_index - yz * voxels_per_side;
  const size_t z = yz / voxels_per_side;
  const size_t y = yz - z * voxels_per_side;
  return VoxelIndex(static_cast<int>(x), static_cast<int>(y), static_cast<int>(z));
}

size_t linearIndexFromVoxelIndex(const VoxelIndex& index, const size_t voxels_per_side) {
  return index.x() + voxels_per_side * (index.y() + index.z() * voxels_per_side);
}

}  // namespace spatial_hash
