# Detailed Code Dive

The overarching implementation is specified [here](https://github.com/naraharip2017/ros_tsdf/wiki/Overarching-Implementation). Please read that document first.

This document will detail the implementation in the code going file by file. There will be details of how to use the package and what modifications need to be made with different parameter choices. Finally, there will be a section on future work as of 3/21/21.

## tsdf_container.cuh

The file first defines several constants. The comments there are self explanatory of the use of each constant.

In general pay attention to num_heap_blocks value as you change voxel size, truncation distance, or garbage collect distance parameters or the voxels_per_side constant. Eventually the size of the heap should be shifted to dynamically be set in relation to all these values, but for now you can verify the num_heap_blocks variable is large enough by having print statements output and noting the count of the block heap free index.

Next, are the struct definitions of the major data structures needed for the TSDF. Again comments should provide explanation of each member variables of the structs.

The TSDFContainer class provides an object with a hash table and block heap for the host and gpu side.

tsdf_container.cu simply provides definitions for the TSDFContainer class.

## tsdf_handler.cu


## Example Node Dive 

[Node](https://github.com/nightduck/AirSim/blob/master/ros2/src/cinematography/src/mapping.cpp)

[Launch File](https://github.com/nightduck/AirSim/blob/master/ros2/src/cinematography/launch/mapping_pipeline.launch.py)

[Debug Visualization](https://github.com/nightduck/AirSim/blob/master/ros2/src/cinematography/src/debug_viz.cpp)
