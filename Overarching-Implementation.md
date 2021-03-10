# Algorithm Details

Algorithm is mainly based off information in these papers: 
* [Voxel Hashing](https://graphics.stanford.edu/~niessner/papers/2013/4hashing/niessner2013hashing.pdf)
* [Building Complex Models from Range Images](https://graphics.stanford.edu/papers/volrange/volrange.pdf)
* [Voxblox](http://helenol.github.io/publications/iros_2017_voxblox.pdf)
* [Voxel Traversal Algorithm](http://citeseerx.ist.psu.edu/viewdoc/download?doi=10.1.1.42.3443&rep=rep1&type=pdf)

## Managing and Storing Voxels

### Voxels and Voxel Blocks

Each Voxel in a grid contains a TSDF & weight value

```
struct Voxel{
    float sdf;
    float weight;
}
```

The whole voxel grid is stored as a set of voxel blocks each composed of voxels and only allocated blocks(blocks with surface information) are stored. Managing the blocks is done through a hash table. The hash table and blocks are stored on the GPU.

```
struct VoxelBlock{
    Voxel voxels[Num Voxels Per Block];
}
```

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
    int pointer;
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

_Insertion_: Iterate over hashed bucket and linked list entries. If find an element w/ the same world space coordinates return the reference Otherwise insert at first empty position in the bucket or linked list and insert. Update offset field of last linked list entry if adding to linked list.
For linked list insert if we are looking for a free space in the next bucket then do not insert into the last element of the bucket. That is reserved for the head of the linked list of that bucket.

* To avoid race condition issues buckets are locked atomically for writing when a suitable empty position is found. Eliminates duplicate entries and ensures linked list consistency. If a bucket is locked for writing, all other allocations for the same bucket are delayed till the next iteration.

_Retrieval_: Search through bucket and linked list for world point matching. Do not stop at empty entries since buckets could be sparse due to deletion.

_Deletion_: Delete blocks not a part of linked list first then delete linked list blocks sequentially to avoid data races

## Allocating Voxel Blocks from Lidar Data

Data is integrated from lidar to voxel blocks through ray casting

For each lidar point in a scan (in parallel):

1. Get line between lidar point and lidar position
2. Retrieve points at ends of line segment truncation distance away from lidar point 
3. Using algorithm from voxel traversal paper, retrieve blocks along line segment

The center of each voxel block is calculated using the following function:

```
Voxel Center(x,y) = (floorFun(x) + (voxel_size / 2), floorFun(y) + voxel_size/ 2)
where:
floorFun(x) = Math.floor(x*scale) / scale;
scale = 1/voxel_size;
```

Each traversed voxel block is then allocated if not already done in the hash table and block heap to store voxel data for that block. 

## Surface Update

Using a similar process as above for voxel blocks every voxel traversed is retrieved in parallel. The block that voxel belongs to is retrieved and then the voxel to update is retrieved from the hash table and block heap. 

The weight and distance are updated using the following equations:

D<sub>i+1</sub> = (W<sub>i</sub> * D<sub>i</sub> + w(d(x,p,s)) * d(x,p,s)) / (W<sub>i</sub> + w(d(x,p,s)))

W<sub>i+1</sub> = min(W<sub>i</sub> + w(d(x,p,s)), W<sub>max</sub>)

```
d(x,p,s) = ||p-x||sign((p-x) * (p-s))
w(d) = 1/(fabs(d) + 1);

where:
x: center position of current voxel
p: 3D lidar point
s: sensor origin 
```


Updating weight and depth. Kinect Fusion paper says constant weight can be used, but there are improved weighting schemes that have been developed where weight will trail off behind surfaces: http://www.roboticsproceedings.org/rss09/p35.pdf

Input Depth Integration
Allocate new voxel blocks and insert hash entries into hashtable. Only occupied voxels are allocated and empty space is not
Sweep each allocated block to update the SDF, color, weight
Garbage collection of voxel blocks which are too far away from isosurface and contain no weight
Remove voxel entry from hashtable and freeing allocated memory
Voxel blocks are only allocated around reconstructed surface geometry
Voxel blocks can be retrieved from hash table using integer world coordinates (x,y,z) // lidar point -> voxel -> voxel block coordinates

Surface Update

Distances and weights updated using equations mentioned earlier. 
A cuda block is allocated per lidar point with a thread for every voxel within truncation distance of the lidar point on the line between the lidar point and lidar sensor. 
Voxels are locked before updating their values so if multiple lidar points would need to update the same voxel it is done sequentially

Visualization/Publishing
HashTable is accessed in parallel and every block is checked whether it is within a publishing distance. If it is, a cuda block is allocated per voxel block and a thread per voxel. Then all voxels that have a weight greater than 0 are published with their data and position. If visualization is set to true then a visualization marker is created per voxel that is to be published and can be seen in rviz.

Garbage Collection
Remove all blocks further than a garbage collection distance away from lidar position. Blocks that are part of a linked list in the hash table are processed sequentially after removing all other blocks that can be removed in parallel

Streaming - Not implemented since there is sufficient memory on GPU but keeping notes here if necessary for future
If needed can move memory between Host and Device. Depending on voxel resolution, can create a large initial map on GPU memory
Intermediate buffers for moving data between GPU and CPU. 
On host world is logically divided into chucks. Voxel block are appended to these chunks using a linked list. For each voxel block, voxel block descriptor(hash entry) is stored as well as voxel data 
This can be further elaborated on if streaming is necessary.
If memory becomes a major issue then this paper stores all voxel block on CPU and just hash table on GPU: https://www.researchgate.net/publication/338707435_Real-Time_3D_Reconstruction_of_Thin_Surface_Based_on_Laser_Line_Scanner

Size of Hash Table: 34mb hash table: 2^21 entires each containing 12 bytes
Bucket Size: 2
1 Gb heap memory: 8^3 voxels per block (8 byte per voxel - 5 if not using color) corresponds to 2^18 voxel blocks
The disparity between size of hash table and voxel blocks leads to very few collisions. Voxel Hashing paper says 700 on all of the table. Longest linked list is 3.

General Steps
Preallocate Hash Table and Block Heap
Process Point Cloud. Convert to pcl::PointCloud<pcl::PointXYZ>
Retrieve Lidar position and convert to world frame
Process Point cloud
Retrieve voxel blocks traversed for each lidar point
For each voxel block check if it exists or allocate a new block
Retrieve voxels traversed for each lidar point
For each voxel update its SDF and weight
Retrieve voxels to be published and if needed visualized
Garbage Collect voxel blocks further than garbage collect distance
Publish voxels and visualization