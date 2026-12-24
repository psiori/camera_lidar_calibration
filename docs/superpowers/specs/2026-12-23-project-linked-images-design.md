# Project linked images onto the shared point cloud

## Intent

Show the images from all datasets linked to the active recording on its shared point cloud, so the user can inspect their combined coverage and alignment. Draw a camera frustum for each linked image and keep one blend slider for the whole cloud.

## Scope and behavior

- For an active linked calibration dataset with a fused recording cloud, use every dataset in that recording. Continue to show only the active image in the image preview, and keep the active camera gizmo and correspondence workflow.
- Give images a stable, arbitrary rank based on their order in the recording's dataset list. For each point, use the color from the first ranked image that contains its projection. Parallel execution must not change this choice. Dataset selection must not change the rank.
- Keep the existing behavior for points outside every image: their camera color is black. The blend slider continues to mix the LiDAR color with the combined camera colors.
- Draw all linked image frustums at their recording poses. Make the active frustum distinguishable, and keep its existing gizmo interactive. Other frustums are display only. Reuse the current pinhole approximation, including for other camera models.
- Standalone and inspection datasets retain their existing behavior. Before the shared fused cloud and poses are available, retain the current preview behavior.
- Use the existing projection visibility rules. Checking whether another surface hides a point is outside this change, as are editable image priorities and color averaging.

## Approaches

The chosen approach divides points into independent chunks. Each point checks images in rank order and stops at the first valid projection. This permits parallel work while limiting extra per-point storage and keeping assignments deterministic.

The alternative projects every image independently and then combines the results by rank. It resembles the existing single-image projection, but can require a full point-color buffer for each image. The user chose point-parallel projection.

## Design

Prepare each image and its camera transform once per update. Each transform combines the shared camera-to-LiDAR calibration with that image's recorded LiDAR pose, mapping the shared cloud into that image's camera frame. Cache decoded images for the active group with bounded memory. Share prepared data read-only across workers, and verify that the camera projection implementation is safe to call concurrently. Divide the points into ranges and give each range exclusive ownership of its output colors; try ranked images in order within each range. Check coverage explicitly so a black image pixel can still win by rank. Use an existing supported parallel facility where practical, and bound concurrency. The blend slider stays a renderer setting and does not trigger projection.

If the images exceed the cache budget, process them in rank-ordered batches and preserve each point's assigned/unassigned state between batches. This keeps the same result without loading all images at once.

Recompute combined colors when the cloud, linked image set, image poses, camera parameters, or calibration transform changes. Changing the selected linked dataset alone must not change ranks or combined colors. Keep the interface responsive during expensive projection and ensure an older result cannot replace a newer one. Avoid retaining one full color buffer per image. Keep the existing active image preview and active camera manipulation connected to the selected dataset.

Extend the existing frustum overlay to accept multiple posed frustums. Compute each camera pose in the shared cloud frame from the same recording pose and calibration used for projection. Use the existing frustum shape and dimensions; differentiate the active frustum without adding another interactive gizmo or drawing it twice. Clear linked frustums when leaving the recording.

Keep fused PCD export consistent with the displayed combined camera colors. If projection is still running, export must wait for the current result or ask the user to retry; it must not silently save stale colors. Keep the existing exported coordinate frame.

If an image cannot be read or its associated pose cannot be resolved, report which dataset failed and continue with valid linked images, rather than silently using an incorrect pose. Image files are normally available for loaded datasets, but external files can move or become unreadable. If no linked image can be projected, preserve the current black camera-color fallback.

## Constraints and verification

Preserve existing sessions and do not add persistent rank data: dataset order supplies rank. Preserve the existing single-image flow outside the linked fused-cloud case. Check that overlapping projections choose the first ranked image, selecting a linked dataset does not change the colors, the slider controls the combined colors, and each frustum follows its image pose. Check response time and memory with a large cloud and several images, including changes to the calibration while projection is running. Update existing tests only where changes to current behavior require it; do not add tests unless requested.
