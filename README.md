[![Spatial Hash: Build and Test](https://github.com/MIT-SPARK/Spatial-Hash/actions/workflows/ci.yaml/badge.svg)](https://github.com/MIT-SPARK/Spatial-Hash/actions/workflows/ci.yaml)

# Spatial Hash
A minimal library for spatial data structures based on voxel-block-hashing.

## Table of contents
- [Credits](#credits)
- [Installation](#installation)
- [Neighbor search](#neighbor-search)

## Credits
This library was inspired by data structures used in [voxblox](https://github.com/ethz-asl/voxblox).
It was developed by [Lukas Schmid](https://schmluk.github.io/) at the [MIT-SPARK Lab](http://mit.edu/sparklab) and is released under a [BSD-3-Clause License](LICENSE)! Additional contributions welcome! This work was supported in part by the Swiss National Science Foundation and Amazon.

## Installation

1. Install dependencies:
    ```
    sudo apt install libeigen3-dev libgtest-dev
    ```
    Alternatively, if building with catkin or ROS,
    ```
    rosdep install --from-paths . --ignore-src -r -y
    ```
    will install all required dependencies (from either the `src` directory of the workspace or the repo directory itself).

2. Clone repository:
    ```
    cd ~/catkin_ws/src
    git clone git@github.mit.edu:SPARK/Spatial-Hash.git spatial_hash
    ```
3. Build & install via cmake:
    ```
    cd spatial_hash
    mkdir build
    cd build
    cmake ..
    make -j

    # optionally install this package
    sudo make install
    ```

    For ROS, build via catkin:
    ```
    catkin build spatial_hash
    ```

4. Setup pre-commit for contributing:
    ```
    pip install pre-commit
    pre-commit install
    ```

Invalid grid resolutions, voxel dimensions, and neighbor connectivity throw
`std::domain_error`. Accessing an unallocated block with `getBlock` throws
`std::out_of_range`; use the nullable lookup when a missing block is expected.
This development version no longer links or exports glog.

## Neighbor search

Use `NeighborSearch` to find adjacent grid indices:

```cpp
#include <spatial_hash/neighbor_utils.h>

auto neighbors = spatial_hash::NeighborSearch(6).neighborIndices(
    spatial_hash::Index::Zero().eval());
```

For searches over allocated blocks or voxels, include `spatial_hash/block_neighbor_search.h` or `spatial_hash/voxel_neighbor_search.h`, respectively.
These provide `BlockNeighborSearch<BlockT>` and `VoxelNeighborSearch<BlockT>` for your layer's block type.
