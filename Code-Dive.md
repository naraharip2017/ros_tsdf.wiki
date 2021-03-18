# Code Dive

The overarching implementation is specified [here](https://github.com/naraharip2017/ros_tsdf/wiki/Overarching-Implementation). Please read that document first.

This document will supplement the comments in the package by describing the workflow that occurs when receiving a point cloud and how the overarching implementation actually occurs. There will be details of how to use the package and what modifications need to be made with different parameter choices. Finally, there will be a section on future work as of 3/21/21.

First, an example node utilizing the library will be presented and used to show the workflow for the ros_tsdf package.

## Example Node Dive 

[Example Node](https://github.com/nightduck/AirSim/blob/master/ros2/src/cinematography/src/mapping.cpp)

The example node is written for ROS2 Dashing and utilizes the ros_tsdf library to generate a tsdf. 

**Parameters**

Parameters are declared to copy over to GPU

* voxel_size
* truncation_distance
* max_weight
* publish_distance_squared
* garbage_collect_distance_squared
* lidar_frame

The node calls initGlobalVars to copy the parameters to the GPU and to initialize other global variables that will be discussed later.

a subscriber is created for lidar scans and a publisher for the tsdf.

For setting the parameters and the topics for the subscriber and publisher a [launch file](https://github.com/nightduck/AirSim/blob/master/ros2/src/cinematography/launch/mapping_pipeline.launch.py)
can be utilized. 

Run the launch file using the following: 

```
ros2 launch cinematography mapping_pipeline.launch.py
```

**Remappings**

* lidar: topic for input lidar
* tsdf: topic to output tsdf

There are two remappings for the topic names used in the subscriber and publisher.

While easier to modify parameters through the launch file, additional debug print information is provided if needed by running the node and passing parameters + remappings via the command line.

Once a lidar scan is received the following workflow occurs:

1. A Transformer object converts the lidar position into the same frame as the lidar data
2. A TSDFHandler object handles integrating the lidar scans into a tsdf
3. A Publisher object uses the tsdf publisher to output the tsdf

## Transformer

The transformer object is used to convert between point cloud formats and to get the origin of the lidar frame in the same frame as the point cloud frame. 

The transformer object is declared in transformer.hpp and defined in transformer.cpp

## TSDFHandler

The TSDFHandler object contains the bulk of the code for the project including cuda functions for updating the TSDF.

The Object is declared in tsdf_handler.cuh and defined in tsdf_handler.cu. Also, in tsdf_handler.cu are cuda kernels and their supporting gpu functions for updating a TSDF.

### tsdf_handler.cuh

**Constants** 

**Important:** The file first defines a constant that is important for the end user to adjust if neccessary

PUBLISH_VOXELS_MAX_SIZE: The max amount of voxels expected to be published after any lidar frame is processed. This depends on the publishing distance, voxel size, and truncation distance. If this value is set too low and print statements are being outputted an error print message will be given stating the value is too low. During publishing the number of voxels being published will also be printed out to give additional information on what this value should be set to based off parameter choice.

The file then declares several additional constants that are needed on the GPU. These are initialized via the initGlobalVars method, which should be called upon initialization of a node utilizing the ros_tsdf library.

**TSDFHandler class**

The file then declares the TSDFHandler class. The workflow of the methods and their use will be discussed further below. 

There are 3 member variables a part of the class.

1. TSDFContainer * tsdf_container: object to hold the hash table and block heap for the tsdf.

* This object will be explored in greater detail in the next major section

2. Vector3f * publish_voxels_pos_d: device array to store position of voxels that are in publishing range to copy back to CPU and publish.

3. Voxel * publish_voxels_data_d: device array to store sdf and weight values of voxels that are in publishing range to copy back to CPU and publish

* Separate arrays are needed to hold the position of voxels and their sdf + weight data since the positions are not stored in the voxel data structure itself. The position is determined based off the voxel's position in its block's voxel data structure and the voxel block's position stored in its hash entry within the hash table

### tsdf_handler.cu

As there is thorough documentation on what each method does within the code, mainly the workflow of the code will be explained here. For more complex methods, some additional information will be provided to supplement the documentation within the code.

Within the ros2 node, the TSDFHandler object calls its processPointCloudAndUpdateVoxels method on every lidar scan.

```
    void processPointCloudAndUpdateVoxels(pcl::PointCloud<pcl::PointXYZ>::Ptr point_cloud, Vector3f * lidar_position_h, 
    Vector3f * publish_voxels_pos_h, int * publish_voxels_size_h, Voxel * publish_voxels_data_h);
```

Each lidar point cloud will be passed to this method, along with the lidar position in the same frame as the point cloud and additional data structures to store voxels to be published that will be copied to from the GPU after the point cloud has been integrated into the TSDF.

The method will copy over data to the gpu and then call 3 additional TSDFHandler class functions.

* allocateVoxelBlocksAndUpdateVoxels
* retrievePublishableVoxels
* garbageCollectDistantBlocks

```
    void allocateVoxelBlocksAndUpdateVoxels(pcl::PointXYZ * lidar_points_d, Vector3f * lidar_position_d, int * lidar_points_size_d, 
    int point_cloud_size_h, HashTable * hash_table_d, BlockHeap * block_heap_d);
```

This method handles 3 tasks:
1. Getting voxel blocks traversed on the lines between the lidar position and each lidar point (up to a truncation distance away from the lidar points)
2. Allocating the voxel blocks in the tsdfHandler's hash table and block heap on gpu if not already allocated
3. Getting the voxels traversed on the lines between the lidar position and each lidar points (up to a truncation distance away form the lidar points) and updating them with the current lidar data being processed.

There are 3 methods called from here that handle each of these tasks, which are respectively 
* getVoxelBlocks
* allocateVoxelBlocks
* getVoxelsAndUpdate

```
    void allocateVoxelBlocks(Vector3f * lidar_points_d, int * point_cloud_voxel_blocks_size_d, HashTable * hash_table_d, BlockHeap * block_heap_d);
```

The other 2 method are straightforward, but this method will be given some additional detail here.

allocateVoxelBlocks calls allocateVoxelBlocksCuda to allocate voxel blocks on the gpu.

For allocating blocks, either one lock is used on the bucket the block hashes to or multiple locks are needed if the block is being inserted into the linked list for its bucket: one lock for the bucket the block is being inserted to and a lock on the bucket the current end of linked list hash entry resides in. The locks are necessary to avoid data races with multiple blocks inserting and modifying hash entries in the same bucket.

So, any block that can not retrieve the locks it needs will be ignored during that call of allocateVoxelBlocksCuda and will attempt to be allocated on another call. Threads can not simply wait around for locks since CUDA does not support accessing the same lock between any two threads in the same block during a method call, so the cuda kernel is called multiple times to avoid this issue.

There is a potential issue of an infinite loop if a large amount of blocks are inserted and there is no applicable space left for a block to be allocated. This scenario can happen as a result of the hash table being full, but also since the last hash entry position in a bucket is reserved for the head of its linked list, there is the possibility of there being space in the hash table for additional blocks, but no applicable space left for a block to insert. If this scenario becomes an issue, simply increase the size of the hash table.

```
    void retrievePublishableVoxels(Vector3f * lidar_position_d, Vector3f * publish_voxels_pos_h, int * publish_voxels_size_h, Voxel * 
    publish_voxels_data_h, HashTable * hash_table_d, BlockHeap * block_heap_d);
```

This method calls retrievePublishableVoxelsCuda and copies voxels that are within publishing distance of the lidar position into publish_voxels_pos_h and publish_voxels_data_h. The amount of voxels to be published is copied into publish_voxels_size_h. 

The reason publish_voxels_pos_h and publish_voxels_data_h are separate is since the voxel data type does not include the position of that voxel. The position is calculated using the position for the voxel block stored in its hash entry and the index of the voxel in the voxel blocks' voxels array. That position is then stored in it's own array and at the same index in an additional array is the voxel's sdf and weight values.

```
    void garbageCollectDistantBlocks(Vector3f * lidar_position_d, HashTable * hash_table_d, BlockHeap * block_heap_d);
```

This method removes voxel blocks that are further than a certain distance from the lidar position from the gpu hash table and block heap.

Blocks that are not part of linked list are removed first and then blocks a part of linked list are removed sequentially to avoid data race issues. 

The garbageCollectDistantBlocksCuda method removes blocks that are not part of linked list and stores the positions of blocks that can be removed and are part of linked lists. At a max only up to the constant GARBAGE_LINKED_LIST_BLOCKS_MAX_SIZE amount of linked list blocks will be removed per frame, but if during the next lidar scan if there are additional blocks and they are still past garbage collection distance they will attempt to be removed then. 

## TSDFContainer

The TSDFContainer object provides the hash table and block heap described in the overarching implementation document.

The object along with structs for data structures are declared in tsdf_container.cuh and the definition of the object is provided in tsdf_container.cu.

### tsdf_container.cuh

**Constants**

The file first defines several constants. The comments there are self explanatory of the use of each constant.

**Important:** In general, pay attention to num_heap_blocks value while changing voxel size, truncation distance, or garbage collect distance parameters or the voxels_per_side constant. If print statements are outputted then an error print statement will be given if the block heap overflows. 

**Structs** 

Next, are the struct definitions of the major data structures needed for the TSDF.

**TSDFContainer class**

The TSDFContainer class provides an object with a hash table and block heap for the host and gpu side.

tsdf_container.cu simply provides definitions for the TSDFContainer class. 

## Publisher

The Publisher object publishes voxels with data within the user-defined publish distance parameter.

### publisher.hpp

This header file declares a custom publisher class to publish the TSDF using msg types specified in the tsdf_package_msgs package.

The class contains references to two host side arrays that are used to store data on voxels that are to be published during processing of a lidar scan. The data from GPU is copied to these two arrays. The publish method is then passed the number of voxels that are to be published during that scan and the data in each array up to this index is published on a ros topic.

publisher.cpp simply defines the publisher class.

## Visualization

[Debug Visualization](https://github.com/nightduck/AirSim/blob/master/ros2/src/cinematography/src/debug_viz.cpp)

The debug node provides code for creating a sample visualization of the tsdf produced by ros_tsdf in RVIZ. The file has a subscriber for the tsdf with callback fetchTSDF. Delta timing is implemented so the tsdf renders only every 5s. 

There are two markers that are rendered. Green indicates >=0 sdf value for the voxel and red indicates <0 sdf.


## Future Work

1. While low priority, mapping could be improved in areas with many thin structures by trying different weighting schemes. There is anout an additional weighting scheme commented out in the getWeightUpdate method which drops the weight of points inside an object. This can be important if there are a lot of thin structures in the environment. If it is ever decided to use this other weighting scheme and there is an improvement in certain environments, a weighting-scheme parameter can be introduced that would choose the weighting scheme at run time. 

2. Using a gpu dynamic data structure like vector if Nvidia ever releases one or a third party library (stdgpu, boost, kokkos) then there are several hard coded arrays that could be replaced with this structure. As of now there are no error checks on these arrays, they are set relatively high. But this is an area for improvement as well to dynamically set the size of these arrays and could improve space complexity. 

3. Dynamic parameters. 

* Merging of points in same voxel - can set it up to merge past a certain distance or even could implement w/ all voxels.
The idea is detailed in section 4b [here](http://helenol.github.io/publications/iros_2017_voxblox.pdf).

**How to do it**

* Decreasing truncation distance for points further than a certain distance

**How to do it**

* Incorporate direction of travel and reduce truncation distance/merge lidar points not in direction of travel

**How to do it**


