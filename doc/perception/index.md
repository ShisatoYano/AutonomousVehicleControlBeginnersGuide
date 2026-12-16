# Chapter 9: Perception: Finding Objects

```{note}
This chapter is being written. Section 9.1 has its theory. Its code walkthrough, experiments and exercises are planned. Sections 9.2 and 9.3 are planned.
```

Object detection from a LiDAR point cloud in Python: search for neighboring points with a kd-tree, then fit rectangles to the clusters (L-shape fitting). This chapter also covers line fitting with RANSAC.

## Sections

- [9.1 Nearest Neighbor Search with a k-d Tree](/doc/perception/kd_tree.md): [`point_cloud_search`](/src/simulations/perception/point_cloud_search)
- 9.2 Rectangle Fitting: [`point_cloud_rectangle_fitting`](/src/simulations/perception/point_cloud_rectangle_fitting)
- 9.3 Line Fitting with RANSAC: [`ransac_line_fitting`](/src/simulations/perception/ransac_line_fitting)

## The system so far

The vehicle detects the objects around it as rectangles.

Shown today by `point_cloud_rectangle_fitting`.

## Before this chapter

[Chapter 5](/doc/sensors/index.md).
