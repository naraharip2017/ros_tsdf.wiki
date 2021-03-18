# Algorithm Details

The TSDF algorithm is mainly based off information in these papers: 
* [Voxel Hashing](https://graphics.stanford.edu/~niessner/papers/2013/4hashing/niessner2013hashing.pdf)
* [Building Complex Models from Range Images](https://graphics.stanford.edu/papers/volrange/volrange.pdf)
* [Voxblox](http://helenol.github.io/publications/iros_2017_voxblox.pdf)
* [Voxel Traversal Algorithm](http://citeseerx.ist.psu.edu/viewdoc/download?doi=10.1.1.42.3443&rep=rep1&type=pdf)

## Managing and Storing Voxels

### Voxels and Voxel Blocks

Each Voxel in a grid contains a sdf & weight value

```
struct Voxel{
    float sdf;
    float weight;
}
```

The whole voxel grid is stored as a set of voxel blocks each composed of voxels and only allocated blocks(blocks with data) are stored. Managing the blocks is done through a hash table. The hash table and blocks are stored on the GPU.

```
struct VoxelBlock{
    Voxel voxels[Num Voxels Per Block];
}
```

Given a voxel's coordinates and the bottom left coordinates of the voxel block it belongs to, the voxel's position in the voxel array can be obtained by the following:

```
/**
* given diff between a voxel coordinate and the bottom left block of the block it is in return the position of the voxel in the blocks voxel array
* @param diff voxel coordinates - bottom left position of its block
* @return the position for that voxel in the voxels array for its block
*/
size_t getLocalVoxelIndex(Vector3f diff){
  diff /= VOXEL_SIZE;
  return floor(diff(0)) + (floor(diff(1)) * VOXELS_PER_SIDE) + (floor(diff(2)) * VOXELS_PER_SIDE * VOXELS_PER_SIDE);
}
```

Conversely moving from a voxel's local voxel index in a block to its coordinates in the world is given by the following:

```
/**
* given a voxels index in its block's voxel array and the bottom left coordinates of the block calculate the voxel's coordinates
* @param voxel_index the voxel's index in its block's voxel array
* @param bottom_left_block_pos the bottom left coordinate of the voxel's block
* @return the coordinates of the voxel
*/
__device__
Vector3f getVoxelCoordinatesFromLocalVoxelIndex(int voxel_index, Vector3f * bottom_left_block_pos){
  float z = voxel_index / (VOXELS_PER_SIDE * VOXELS_PER_SIDE);
  voxel_index -= z*VOXELS_PER_SIDE*VOXELS_PER_SIDE;
  float y = voxel_index / VOXELS_PER_SIDE;
  voxel_index -= y*VOXELS_PER_SIDE;
  float x = voxel_index;

  Vector3f v;
  v(0) = x * VOXEL_SIZE + HALF_VOXEL_SIZE + (* bottom_left_block_pos)(0);
  v(1) = y * VOXEL_SIZE + HALF_VOXEL_SIZE + (* bottom_left_block_pos)(1);
  v(2) = z * VOXEL_SIZE + HALF_VOXEL_SIZE + (* bottom_left_block_pos)(2);

  return v;
}
```

For voxels inside the same block
* blocks next to each other differing in just the x direction are next to each other in the voxel's array
* blocks next to each other differing in just the y direction are VOXEL_SIZE away from each other in the voxel's array
* blocks next to each other differing in just the z direction are VOXEL_SIZE * VOXEL_SIZE away from each other in the voxel's array

### Block Heap

The block heap is simply a contiguous section of memory on the gpu that is preallocated to store voxel blocks.

The block heap is allocated once upon initialization and divided into contiguous blocks (size of voxel blocks)

The heap contains a list w/ indices to positions to allocate new blocks. A new block is allocated using the last index in the list. 

If a voxel block is freed its index is appended to the end of the list. 

The list is accessed in parallel so synchronization is necessary by increments or decrements to the end of the list pointer using an atomic operation.

### Hash Table

The Hash Table contains hash entries that point to blocks in the block heap so allocating/updating/deleting blocks can be done in constant time rather than linearly searching the block heap. 

The table is broken up into buckets and is hashed based off the block's position in the world. If a bucket overflows, using the offset variable the hash entries that belong to the same bucket form a linked list. The head of the linked list will be the last available place in the bucket the hash entries hash to.

```
struct HashEntry { //points to voxel block in the block heap
    float position[3]; //position of block in the world grid
    int offset; //used if a bucket overflows
    int block_heap_pos; //position of voxel block in block heap
}
```

**Hashing function**
```
H(x,y,z) = (x*p1 ^ y*p2 ^ z*p3) % n

(x,y,z): position
p1,p2,p3: large primes
n: table size
```

**Hash Table Operations**

_Insertion_: Iterate over hashed bucket and linked list entries. If find an element w/ the same world space coordinates return the reference. Otherwise insert at first empty position in the bucket or linked list and insert. Update offset field of last linked list entry if adding to linked list.
For linked list insert if we are looking for a free space in the next bucket then do not insert into the last element of the bucket. That is reserved for the head of the linked list of that bucket.

* To avoid race condition issues buckets are locked atomically for writing when a suitable empty position is found. Eliminates duplicate entries and ensures linked list consistency. If a bucket is locked for writing, all other allocations for the same bucket are delayed till the next iteration.

_Retrieval_: Search through bucket and linked list for world point matching. Do not stop at empty entries since buckets could be sparse due to deletion.

_Deletion_: Delete blocks not a part of linked list first then delete linked list blocks sequentially to avoid data races

![](https://github.com/naraharip2017/ros_tsdf/blob/main/docs/images/Hash%20Table%20Operations.JPG)

Source: Voxel Hashing

## Allocating Voxel Blocks from Lidar Data

Data is integrated from lidar to voxel blocks through ray casting

For each lidar point in a scan (in parallel):

1. Get line between lidar point and lidar position
2. Retrieve points at ends of line segment truncation distance away from lidar point 
3. Using algorithm from voxel traversal paper, retrieve blocks along line segment

The center of each voxel block is calculated using the following function:

```
Voxel Block Center(x,y,z) = (floorFun(x) + voxel_block_size / 2, floorFun(y) + voxel_block_size / 2, floorFun(z) + voxel_block_size / 2)
where:
floorFun(x) = Math.floor(x*scale) / scale;
scale = 1/voxel_block_size;
```

Each traversed voxel block is then allocated if not already done in the hash table and block heap to store voxel data for that block. 

![](https://github.com/naraharip2017/ros_tsdf/blob/main/docs/images/Voxel%20Hashing%20Data%20Structure.JPG)

Source: Voxel Hashing

## Voxel Data Update

Using a similar process as above for voxel blocks every voxel traversed is retrieved in parallel. The position of the block that voxel belongs to is retrieved and then hashed to the hash table to find the block in the block heap and update the voxel. 

The weight and distance are updated using the following equations:

D<sub>i+1</sub> = (W<sub>i</sub> * D<sub>i</sub> + w(d(x,p,s)) * d(x,p,s)) / (W<sub>i</sub> + w(d(x,p,s)))

W<sub>i+1</sub> = min(W<sub>i</sub> + w(d(x,p,s)), W<sub>max</sub>)

```
d(x,p,s) = ||p-x||sign((p-x) * (p-s))
w(d) = 1/(fabs(d) + 1);

where:
x: center position of current voxel
p: 3D lidar point position
s: sensor origin position
```

Voxels are locked before updating their values so if multiple lidar points would need to update the same voxel it is done sequentially

## Publishing TSDF

After updating voxels all blocks that are within a user specified publishing distance are retrieved and their voxels are copied to the CPU to be published.

## Garbage Collection

After retrieving voxels to be published all blocks that are further than a user specified garbage collection distance away from the lidar position are removed. 

* Blocks that are part of a linked list in the hash table are processed sequentially after removing all other blocks that can be removed in parallel

## Visualization

For an example of visualizing the TSDF please see the fetchTSDF method in the debug node in this package: https://github.com/nightduck/AirSim

The visualization works in RVIZ in real time

## General Workflow Example

The following is a general workflow of how lidar data from an Airsim drone was used to generate a TSDF

1. Preallocate Hash Table and Block Heap on GPU
2. Copy User Parameters to GPU
3. For each point cloud convert to pcl::PointCloud<pcl::PointXYZ>
4. Retrieve lidar position and convert to point cloud frame
5. Retrieve voxel blocks traversed for each lidar point
6. For each voxel block check if it exists or allocate a new block
7. Retrieve voxels traversed for each lidar point
8. For each voxel update its SDF and weight
9. Retrieve voxels to be published
10. Garbage Collect voxel blocks further than garbage collect distance
11. Publish voxels
11. Visualize if desired