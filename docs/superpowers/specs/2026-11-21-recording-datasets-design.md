# Datasets from a recording

## Intent

Create several calibration datasets from one long image and LiDAR recording. The user selects images at stationary stops or while the rig moves. A single fused cloud and its tracked scan poses serve all selected images, reducing repeated processing and memory use.

## Workflow

The Datasets tab offers a recording import alongside the existing Add dataset action. A dedicated dialog opens image and scan folders and lets the user step through images. It displays each image and its nearest raw scan, their timestamps, and their time difference. The user selects images and chooses an association mode for each one, then reviews the selections. Images and scans are assumed to share a clock, even though there is no hardware synchronization. Closest-scan mode requires a scan within one second and assumes the rig is stationary. Interpolation mode requires scans at or before and at or after the image timestamp, each within one second. It interpolates position linearly and rotation using SLERP between the scan-start poses. An exact timestamp match uses that scan pose. The sequences need not start at the same time.

Confirming the selections closes the dialog and creates linked dataset entries. The user then configures scan time, mask, and fusion settings in the Datasets tab and runs fusion. Fusion processes the recording once. A failure makes the whole group unusable and displays an error. Successful fusion makes the cloud and scan poses available to every entry. Interpolation supports images captured while the rig moves, with accuracy affected by clock differences.

The recording dialog can be reopened to add, replace, or remove selected images. Selection changes retain the fusion result when the recording inputs and fusion settings are unchanged. Each selection is checked against the one-second limit for its chosen association mode. Replacing an image clears its old manual correspondences. The existing image mask remains shared across the session.

## Shared recording and datasets

A shared recording owns the scan list, scan and fusion settings, fusion result, and per-scan poses. Each linked dataset owns its image, association mode, and matched scan reference or surrounding scan references. Its effective pose is derived from the saved scan poses and image timestamp. The fused cloud is stored and cached once. Viewing uses the associated pose for the selected image. At the start of refinement, the app creates a temporary transformed cloud for each image so the existing optimizer can use the same camera-to-LiDAR calibration for all datasets. These temporary clouds are released after refinement.

Linked datasets have a chain icon in the top row. Selecting one shades the other tabs in the same group. The group is added and removed together. Fusion and settings changes apply to the group. Existing scan masks remain shared by scan dimensions across the session. A change that affects fusion marks the group as needing fusion again.

Existing individually added datasets continue to use their own inputs, settings, cloud, and existing timestamp validation. They can coexist with linked datasets and participate in the same calibration. Existing sessions must continue to load.

## Approaches considered

- A recording import in the Datasets tab provides a dedicated selection dialog and reuses the existing fusion controls. This is the chosen approach.
- Extending Add dataset would put the longer multi-image workflow into a dialog currently designed for one image and one scan sequence.

## Implementation decisions

The builder should choose the exact storage and cache representation, ensure shared cloud ownership survives session save and reload, and treat reported fusion or tracking errors and invalid or missing scan poses as a group failure. No automatic pose-quality detector is specified. The builder should verify that the viewer, correspondence picking, and optimizer all apply each dataset's pose consistently. Refinement may use additional memory for temporary transformed clouds. The raw scan preview is for browsing before fusion and is separate from the fused cloud.
