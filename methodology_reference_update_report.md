# Methodology Reference Update Report

## Methodology subsections edited

- `3 METHODOLOGY`
- `REFERENCES`

The thesis file currently has Chapter 3 as one methodology section without numbered subsections, so the edits were kept within that section rather than adding a new subsection structure.

## Citations added

- `[1]` Durrant-Whyte and Bailey, 2006: added to support the definition of SLAM and the distinction between mapping with pose support and full SLAM.
- `[2]` Thrun, Burgard, and Fox, 2005: added to support probabilistic robotic mapping, range-sensor interpretation, occupancy-grid mapping, and cautious fusion of uncertain sensor observations.
- `[3]` Achtelik et al., 2009: added to support the suitability of laser-based sensing/odometry concepts in GPS-denied aerial robotics contexts.
- `[4]` Madgwick, 2010: added to support the use of lightweight IMU orientation filtering for attitude estimation.
- `[5]` Borenstein and Koren, 1991: added to support grid-based mobile-robot interpretation and the need to reduce false obstacle effects from uncertain range data.

## Why citations were added

- SLAM theory needed support because Chapter 3 describes map building and pose estimation in GPS-denied environments.
- LiDAR and 2D range sensing needed support because the methodology justifies a lightweight geometric sensing approach.
- Occupancy-grid mapping needed support because the chapter now explains why free, occupied, and unknown cells are suitable for this project.
- IMU attitude handling needed support because the chapter explains roll/pitch effects on a horizontal 2D LiDAR scan plane.
- Filtering and staged validation needed support because the chapter explains why raw scan points should be checked before being used for mapping claims.

## Reference issues found

- The existing `REFERENCES` section was empty, so five new references were added. This was necessary because Chapter 3 otherwise could not cite any supporting sources without broken citation numbers.
- No duplicate references were found.
- `[4]` is an internal report rather than a journal article, but it is commonly cited for the Madgwick orientation filter. Replace it with a peer-reviewed IMU/AHRS source later if your supervisor requires only journal or conference references.
- `[5]` is broad mobile-robot range-sensor work rather than a direct LiDAR-SLAM reference. It supports the filtering/false-obstacle rationale, not the full SLAM pipeline.

## Sentences rewritten for academic clarity

- Rewrote the opening methodology paragraph to define SLAM and justify 2D LiDAR use without claiming complete autonomy.
- Rewrote the sensor verification paragraph to frame laptop/LidarViewer testing as staged subsystem validation.
- Rewrote the embedded phase paragraph to state honestly that the implementation is LiDAR scanning and occupancy-grid mapping with pose support, not full loop-closure SLAM.
- Added a concise occupancy-grid paragraph to explain why discrete free/occupied/unknown cells are used.
- Added a concise IMU paragraph to explain why roll and pitch matter for a horizontal 2D LiDAR scan plane.
- Added a filtering and validation paragraph to support the reliability of scan interpretation before drawing mapping conclusions.
