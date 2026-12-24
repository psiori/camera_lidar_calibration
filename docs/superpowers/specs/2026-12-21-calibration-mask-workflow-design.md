# Calibration mask workflow

Make it easier to select useful LiDAR points and reuse a finished image mask across the calibration datasets in a session. A split recording can have many image selections, and its first LiDAR scan may not show the structures needed to draw a mask.

## Approaches

A limit in Fusion settings could vary by recording, but the effect would be harder to see before fusion. Put **Maximum range (m)** in the LiDAR mask editor instead. It uses the same preview and sharing rules as the scan mask. Keep the range limit as a distance setting so it can exclude different returns in each scan.

Copy the image mask once when the user confirms the editor. Copying after each polygon leaves early copies incomplete, and a single shared image mask would replace the ability to keep a custom mask on a dataset.

## LiDAR mask editor

- Add **Rotate 90°** and a scan slider with a label such as **Scan 12 of 240**. Rotation affects the preview, mask overlay, and drawing controls together. Drawings and saved masks use the original scan coordinates. Browsing changes the scan shown while keeping the same mask.
- Add **Minimum range (m)** and **Maximum range (m)**, each with an off state. The preview updates as either limit changes and shows the combined effect of both distance limits and the polygon mask on the selected scan.
- Measure range from the LiDAR for each return in each raw scan. Keep returns within the enabled limits only if they also pass the polygon mask. Apply the same filtering before fusion wherever the scan mask applies.
- Save both limits with the mask for each scan width and height in the session. Datasets with matching scan dimensions share those limits. Older sessions start with both limits off. Keep the distance settings separate from the mask PNG because the returns that exceed them vary by scan.
- When either limit changes, make clear that any existing fused clouds made with the old limits need to be fused again. Changing the preview scan or rotation does not require fusion.

## Image optimization mask

- **Keep** and **Remove** update the active preview while the user draws. **OK** applies the finished mask to the active dataset and copies it to calibration datasets with matching image dimensions and no image mask.
- Leave existing masks in place. Treat copies made before this change as existing masks because the saved data does not mark which masks were copied automatically.
- **Save session** stores the masks. The separate mask **Save** action continues to provide a reusable PNG.

## Calibration dataset tabs

Reserve a separate strip below the tabs for the horizontal scrollbar. Keep the full height of the tab buttons and readiness indicators visible while scrolling.
