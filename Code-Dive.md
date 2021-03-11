# Detailed Code Dive

The overarching implementation is specified [here](https://github.com/naraharip2017/ros_tsdf/wiki/Overarching-Implementation). Please read that document first.

This document will detail the implementation in the code going file by file. There will be details of how to use the package and what modifications need to be made with different parameter choices. Finally, there will be a section on future work as of 3/21/21.

## tsdf_container.cuh

**Constants**

The file first defines several constants. The comments there are self explanatory of the use of each constant.

In general pay attention to num_heap_blocks value as you change voxel size, truncation distance, or garbage collect distance parameters or the voxels_per_side constant. Eventually the size of the heap should be shifted to dynamically be set in relation to all these values, but for now you can verify the num_heap_blocks variable is large enough by having print statements output and noting the count of the block heap free index.

**Structs** 

Next, are the struct definitions of the major data structures needed for the TSDF. Again comments should provide explanation of each member variables of the structs.

**TSDFContainer class**

The TSDFContainer class provides an object with a hash table and block heap for the host and gpu side.

tsdf_container.cu simply provides definitions for the TSDFContainer class.

## tsdf_handler.cuh

**Constants** 

The file first defines two constants. 

OCCUPIED_VOXELS_SIZE: The max amount of voxels expected to be published after any lidar frame is processed. This depends on the publishing distance, voxel size, and truncation distance. Eventually the size should be dynamically set based off these parameters, but to verify the value is high enough for the current settings check the print statement with "Occupied Voxels" which is set in the node example shown below.

MAX_LINKED_LIST_BLOCKS: This constant is used to set the max amount of linked list blocks to remove sequentially during garbage collection. If there are more than 1000 linked list blocks to remove they will be removed after processing the next lidar scan assuming the block is still outside of the garbage collect distance. 

**Variables** 

The file then has several variables that are set based off user defined parameters. Eventually these should be defined in unified memory.

**TSDFHandler class**

The file then declares the TSDFHandler class. Each method will be explored in more detail in the next section. The class has 3 member variables: 

TSDFContainer * tsdf_container: object to hold the hash table and block heap for the tsdf

Vector3f * occupied_voxels_d: device array to store position of voxels that are in publishing range to copy back to CPU and publish.

* A separate array is needed to hold the position of voxels since the positions are not stored in the voxel data structure itself. The position is determined based off the voxel block position from its hash entry and the position of the voxel in the blocks voxel data structure

Voxel * sdf_weight_voxel_vals_d: device array to store sdf and weight values of voxels that are in publishing range to copy back to CPU and publish

**initGlobalVars**

This function initializes the global variables declared above to the user defined parameters

## tsdf_handler.cu

This file contains the bulk of the code for the project.

## params.hpp

**Params Struct**

Note: make max weight do something

This header file declares and defines a struct that is used to copy user defined parameters to the GPU. The struct takes the parameters voxel size, truncation distance, max weight, publish distance squared, and garbage collect distance squared and allocates and copies them to the GPU. This object is then used to define the variables specified in the TSDFHandler.cuh file. 

## publisher.hpp

This header file declares a custom publisher class to publish the TSDF using msg types specified in the tsdf_package_msgs package.

The class contains references to two host side arrays that are used to store data on voxels that are to be published during processing of a lidar scan. The data from GPU is copied to these two arrays. The publish method is then passed the number of voxels that are to be published during that scan and the data in each array up to this index is published on a ros topic.

publisher.cpp defines the publisher class.

## transformer.hpp

This header file declares a transformer class that is used to convert between point cloud formats and to get the origin of the lidar frame in the same frame as the point cloud frame. 

transformer.cpp definges the transformer class.






## Example Node Dive 

[Node](https://github.com/nightduck/AirSim/blob/master/ros2/src/cinematography/src/mapping.cpp)

[Launch File](https://github.com/nightduck/AirSim/blob/master/ros2/src/cinematography/launch/mapping_pipeline.launch.py)

[Debug Visualization](https://github.com/nightduck/AirSim/blob/master/ros2/src/cinematography/src/debug_viz.cpp)
