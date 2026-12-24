# Known issues

## Inspection scan mask preview

Browsing scans in the LiDAR mask editor for an inspection dataset can leave the range-filter overlay showing exclusions from the previous scan. The scan image updates, but the overlay does not always refresh.

Status: Fixed in the current workspace. The editor now refreshes the mask overlay when the inspection scan changes.
