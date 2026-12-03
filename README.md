# Bobcat Fix

A browser bench for multi-sensor localization of a campus golf cart at the University of California, Merced. It is a proof of concept for an undergraduate research cart: fixed acoustic stations on campus, a speaker and microphone array on the cart, and radar, lidar, an IMU, and wheel odometry fused in one filter.

The idea follows Abualsaud and Gerstoft, “Quaternion-Based Acoustic SLAM for 3D Drone Localization and Source Mapping,” *IEEE Open Journal of Signal Processing*, 2026, [doi:10.1109/OJSP.2026.3689806](https://doi.org/10.1109/OJSP.2026.3689806). That paper fuses acoustic angle-of-arrival and time-difference-of-arrival with an IMU, and it represents orientation with quaternions because a drone moves in 3D. This bench keeps the same acoustic measurements and adds radar, lidar, and wheel odometry, but the cart stays on the ground, so the filter is an extended Kalman filter on the plane. Heading is one angle, not a quaternion. A quaternion attitude state is the right next step if a roof array’s tilt has to be estimated.

The default run is EKF-SLAM: the cart pose and the landmark positions are one state, with the cross-covariance kept. Uncheck **EKF-SLAM** to fall back to known-map localization, where every station coordinate is fixed.

The map is the real campus. Building footprints, roads, paths, parking lots, and water come from OpenStreetMap and are stored in `data/ucm-campus.geojson`, so the app runs offline. The campus extent is OSM way [170555864](https://www.openstreetmap.org/way/170555864) (University of California, Merced), padded by about 80 m. Coordinates are projected to a local east-north frame in meters, origin 37.366° N, 120.424° W.

**Map data © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, [ODbL](https://opendatacommons.org/licenses/odbl/).**

## Architecture

```mermaid
flowchart LR
  subgraph browser [Browser]
    UI[React UI]
    SIM[Simulator]
    EKF[Planar EKF]
    SENS[Acoustic, radar, lidar, IMU, wheels]
    CHIRP[Chirp matched filter]
    UI --> SIM
    SIM --> SENS --> EKF
    UI --> CHIRP
    CHIRP --> EKF
  end
  subgraph laptop [Node on the laptop]
    HTTPS[HTTPS :8443 and HTTP :8091]
    WS["WebSocket /signal"]
    HTTPS --- WS
  end
  PHONE[Phone browser]
  MAP[(UC Merced GeoJSON)]
  MAP --> SIM
  browser --- HTTPS
  PHONE --- HTTPS
  WS --- CHIRP
```

Sensor models, the filter, chirp math, and drawing are separate modules under `src/sensors`, `src/fusion`, `src/live`, and `src/viz`. The campus graph and the default drive loop live in `src/world`.

The vehicle block is position, heading, speed, gyro bias, and one acoustic clock bias in meters. Wheel speed and yaw rate are the prediction inputs. Acoustic ranges are either time-difference-of-arrival (the vehicle clock cancels) or one-way time-of-arrival (the clock bias is estimated). Angle-of-arrival, radar range and Doppler, and lidar hits on building corners are further updates. Buildings occlude sound and stop lidar rays. Updates whose Mahalanobis distance is past a gate are dropped, which is how multipath is rejected. A heatmap shows the position Cramér–Rao bound for the current station layout. Where the geometry cannot fix a point, the cell stays red.

## EKF-SLAM

With **EKF-SLAM** on, each landmark adds `[lx, ly]` to the state. Landmarks do not move, so the motion model updates the vehicle block and carries the vehicle–landmark cross-covariance with it (`P_vl ← F P_vl`). A range residual pulls the cart and the landmark in opposite directions. A bearing residual does the same for the direction perpendicular to the ray. The filter is the Joseph form, so the whole covariance, including that cross term, stays symmetric.

The gauge is fixed in two ways. The first two stations (Kolligian and the next building on the loop) are surveyed anchors: they are initialized within about 0.2 m and given a 0.25 m prior. The cart itself starts with a GPS-like prior, about 1.5 m. Every other station starts about 4 m away from its true pole, with a 3.5 m prior, which is the “we taped it down roughly” case.

Two stationary sources are not on the map: a fountain and an HVAC unit. The first time the cart hears one, the filter stores the bearing and the pose and does not yet add a landmark (a delayed, inverse-depth style hold). A second bearing from at least 3 m of baseline triangulates the source and inserts it at 6 m of uncertainty. Later bearings associate by Mahalanobis distance and are gated. After the source is in the state, a coarse range update tightens it. A source that fails the gate is not matched to a different source.

Specular wall echoes are optional measurements on the station that produced them, not new free landmarks. The wall is known from the footprint, so the image of the station is a Householder reflection of the station state. The range along that image is a weak, gated update. Gold crosses on the map are true landmark positions. The ellipse around a station or a source is the 2-sigma estimate and should shrink onto the cross. Unheard sources stay as open diamonds until the second bearing.

The side panel reports cart RMSE, the known-map filter’s RMSE on the same drive, mean landmark error, and the median cart-position NEES. A consistent 2D position estimate has NEES near 2; the median is used because a single rejected-then-reacquired fix spikes the average. The error trace plots the cart (orange), the landmarks (gold), and the known-map filter (blue-gray).

## Run it on Windows

Install [Node.js 22](https://nodejs.org/) or newer. In PowerShell, from this folder:

```powershell
npm install
npm test
npm run dev
```

`npm run dev` starts Node with `--experimental-strip-types`, so Node 22.16 can run the TypeScript server. Node 22.18 and newer strip types by default; the flag is still accepted.

`npm run dev` prints URLs. On the laptop, open the simulation at [http://127.0.0.1:8091](http://127.0.0.1:8091). That address is a secure context, so the browser will allow a microphone later, and it does not need the certificate.

Leave that process running. The first time it starts, it writes a self-signed certificate under `certs/` that includes `localhost` and the laptop’s current IPv4 addresses.

### Put the phone on the same Wi-Fi

1. Find the laptop’s Wi-Fi address. The dev server prints it. You can also run `ipconfig` and use the IPv4 address of the Wi-Fi adapter.
2. If Windows Firewall asks, allow Node.js on private networks. If it does not ask and the phone cannot connect, allow inbound TCP 8443 for `node.exe`.
3. On the phone, open `https://<laptop-ip>:8443` (the `https` and the port matter).
4. Accept the certificate warning.
   - Android Chrome: Advanced, then proceed to the site.
   - iPhone or iPad: Safari often will not use the microphone until the certificate is trusted. On the phone, open `https://<laptop-ip>:8443/cert.pem`, install the downloaded profile (Settings, Profile Downloaded, Install), then enable full trust under Settings, General, About, Certificate Trust Settings. Return to the site and reload.
5. Tap **Enable microphone** or **Enable motion** from a button press. iOS only grants those after a tap, and only on HTTPS.

`npm start` serves a production build (`npm run build` first) on the same ports.

### Refresh the campus snapshot

```powershell
node scripts/fetch-campus.mjs
```

The script queries the Overpass API for buildings, highways, parking, and water inside the campus bounds and rewrites `data/ucm-campus.geojson`. It tries more than one Overpass server. You need a network connection only for the refresh. The committed file is what the app loads.

## Simulation

The cart starts beside Kolligian Library and follows a loop of about 3.6 km on real roads and paths, past the classroom buildings, science and engineering, social sciences, student services, and the Gallo recreation center. Default stations sit just outside those buildings, aimed at the route.

- Orange is truth. Cyan is the estimate, with a 2-sigma ellipse.
- Drag a station, add one, or switch a sensor off. The heatmap and the error trace show what that sensor was contributing.
- **Dead reckoning** keeps the IMU and the wheels and turns the rest off, so the ellipse grows.
- **W / S** and **A / D** (or the arrow keys) switch to manual driving.
- **3D** keeps this map and switches to a sensing view. Buildings use the OSM height or `building:levels` already in the snapshot (10 m if a footprint has neither, 8 m for dorms). Roads and paths are ribbons on the ground. **Chase** follows the cart, **Orbit** is a free camera, and **Top** looks down. The solid cart is truth. The translucent cart is the filter, with a 3D covariance ellipsoid, and each station or discovered source has its own ellipsoid. Lidar is a facade point cloud colored by range. Radar returns are cones whose length is the range rate. Cyan tubes are direct acoustic paths, purple tubes are echoes the filter kept, and magenta tubes are echoes it rejected. The HUD repeats the current errors and can turn lidar, radar, acoustics, or depth fusion off. A D435-class depth camera adds a pale-blue frustum, a depth cloud, and a small depth image.

## RealSense

The simulated camera looks forward (about 87° by 58°, 0.3 m to 10 m). Depth noise grows with range squared, `sigma = 0.0015 z²`. While **Depth fusion** is on, the scan does three things. Point-to-plane matches against the extruded facades update the cart pose. A facade between the cart and a station marks that acoustic path NLOS, so mitigation can drop the echo. **RealSense gyro** replaces the cart gyro as the yaw-rate input. A second SLAM filter gets every update except the depth matches. The HUD reports cart RMSE and landmark error with and without that depth.

The source menu chooses where the cloud comes from.

- **simulated** is the facade scan above.
- **live** and **bag replay** are frames from `tools/realsense_bridge.py` on the WebSocket. The cloud is drawn on the cart. It is not fused, because a recording is not this campus.
- **upload** reads an ASCII `.ply` or a JSON `{ "points": [[x, y, z], ...] }` in the browser. Full `.bag` files stay in the Python bridge; the RealSense SDK owns that format.

### Windows

Install [Python 3](https://www.python.org/downloads/windows/) and the Intel RealSense SDK, then:

```powershell
py -3 -m pip install pyrealsense2
py -3 tools/realsense_bridge.py --live --ws ws://127.0.0.1:8091/signal
```

Record a bag in **Intel RealSense Viewer** (record, then stop, and save the `.bag`). Replay it with:

```powershell
py -3 tools/realsense_bridge.py --bag C:\captures\cart.bag --ws ws://127.0.0.1:8091/signal
```

Leave `npm run dev` running first. The bridge dials the same port as the page. If Windows Firewall asks, allow Python on private networks for that socket. The page is already allowed on 8091 and 8443 for the phone. Choose **live** or **bag replay** in the HUD. A D435i or D455 gyro is forwarded when the stream has one; a D435 without an IMU still sends depth.

`py -3 tools/realsense_bridge.py --fake` prints one synthetic frame and does not open a camera. That is what the unit test runs.

Presets, noise sliders, and the air-temperature control (it sets the speed of sound) are in the side panel. Reset redraws the per-station clock errors.

## Live ranging

One browser can be the cart and another can be a ground station. A second phone or laptop can join the same WebSocket and become another station.

1. On the laptop, open the HTTPS URL, choose **Live devices**, choose **Ground station**, and click **Mark this device** on the map where that station really is.
2. On the phone, choose **Vehicle**. Click **Set start pose** once, where the cart is starting, if you want the filter to run. Without that pose the app still shows ranges, and it does not pretend to have a position.
3. Leave **Digital loopback** on. Set a virtual range and press **Start ranging**. The vehicle announces a chirp; the station builds a delayed, noisy copy and runs the matched filter. The recovered range should match the slider within a few centimeters. This does not use the room.
4. Press **Self-test matched filter** on one device to run that check locally, with no second browser.
5. For sound through the air, turn digital loopback off, enable the microphone on the station and play chirps from the vehicle. Hold the phone speaker toward the laptop microphone, a few meters apart, in a quiet room. The detector is a linear chirp from 3.2 to 5.0 kHz, 60 ms, matched by FFT correlation. Station replies use a different downward sweep so the two calls do not look the same.

Clock sync is an NTP exchange over the socket: each device estimates the offset to the laptop’s clock, preferring the samples with the smallest round trip. Two-way acoustic ranging cancels a constant offset, because only each device’s own turnaround interval is used. One-way ranging does not. The panel shows the offset, the round trip, and the uncertainty.

**A single station measures range only.** The map draws that as a circle. Range does not decide which direction the cart is in. A second station, or motion fused over time, is what makes a track. The phone’s accelerometer is a poor odometer; the live estimate is a ranging bench, not a navigator.

## Multipath

Echoes are ray-traced, in the spirit of Jansen and Steckel, SonoTraceLab (arXiv 2403.06847). Each building footprint is extruded with its OSM `height` or `building:levels` (3.2 m per storey, otherwise 10 m, 8 m for dorms). A chirp produces the direct path when the 3D segment clears those walls, plus specular image-source reflections, a ground bounce, and a diffuse scatter when the direct path is blocked. Amplitude falls with spherical spreading, air absorption at the selected band, and a reflection loss. The plain detector keeps the loudest peak, which can be an echo. Mitigation, the default, keeps the first arrival that is still a real lobe, gates it against the pose prior (chi-square on the predicted range), inflates the variance with a Huber weight, drops a station that disagrees with the others, and treats a lidar or radar return in front of the station as a blocked path. The side panel reports RMSE with mitigation and with the loudest-peak detector, and it counts true and false rejections. Purple rays are echoes, labeled LOS, multipath, or NLOS.

The same first-arrival rule and pose gate run on live chirps. **Save last chirp** downloads a WAV and a JSON sidecar. **Replay a saved WAV** runs that capture back through the detector. On the laptop, open `http://127.0.0.1:8091` (localhost is a secure context, so the microphone works without the certificate). The page asks for the microphone with echo cancellation, noise suppression, and automatic gain all off. On Windows, also turn off spatial sound and the "audio enhancements" checkbox for that device, or the chirp is filtered before the page sees it.

### A short outdoor check

Take a phone and the laptop. Measure the spacing with a tape and write it down.

1. Open space, away from walls. Laptop is the ground station (marked on the map), phone is the vehicle. Digital loopback off, mitigation on. Play chirps. The kept range should sit near the tape distance. Save the WAV.
2. Same spacing, phone aimed so the path skims a building wall. A loud echo often arrives after the direct path. With mitigation on, the first arrival should stay near the tape distance and a late peak should be gated out. Turn mitigation off and the loud echo can pull the range long.
3. Step behind the building so the direct path is blocked. The page should label the geometry NLOS in simulation; outdoors you should see the detector either reject the late echo or report a longer path. Save that WAV too.
4. Replay both files at the desk with **Replay a saved WAV** and confirm the same peaks.

## Tests

```powershell
npm test
```

The suite covers the filter (analytic Jacobians against finite differences, a three-station fix, outlier rejection, clock-bias estimation), EKF-SLAM (a synthetic loop where a roughly placed station converges, cart NEES, cross-covariance, delayed source initialization, and a short campus drive), the RealSense depth model (range-squared noise, a facade scan, NLOS blocking, a point-to-plane pose update, and the bridge's fake frame), chirp detection, the two-way range formula, NTP, road-face tracing, the local meter projection, the OSM campus (named buildings, stations outside footprints, occlusion, fused error falling), and a real WebSocket loopback between two clients.

## Limitations

- Footprints and centerlines are OpenStreetMap, not a survey. Do not use them as a safety map.
- The ray tracer is 2.5D: vertical walls, a flat ground, and at most two specular bounces, plus one diffuse scatter. It is not a full wave solver. A roof array can clear a short building; a tall one still blocks.
- Ultrasonic mode only shortens the range and raises absorption. Laptop speakers are weak above about 8 kHz, and phone speakers roll off too.
- Radar and lidar are simulated against the map. Nothing in live mode talks to a radar or a lidar.
- The phone’s motion axes depend on how it is mounted. The bench assumes the phone is flat, screen up, top of the phone toward the front of the cart. Indoor compass headings are often wrong; the compass update is low weight.
- Browser audio has output and input latency. Two-way ranging removes a constant clock offset, not a one-sided buffer delay. Calibrate that before trusting a meter-level number.
- The self-signed certificate is for a lab network. Do not put this server on the public internet.

## Next steps

- Survey real station coordinates and replace the schematic pole placement. A handful of rooftop arrays around the academic core, with a shared clock, is the layout the heatmap is for.
- Replace the simulated radar and lidar with the cart’s existing sensors and publish the fused pose on ROS, next to the current odometry.
- Move from a heading angle to a quaternion attitude if the array is not rigidly level, which is the step the drone paper takes and this ground cart can postpone.
- Put a known chirp codebook on the stations so identification does not depend on the WebSocket announcement.
- Log a drive past Kolligian and the science buildings and compare the filter to RTK, or to the cart’s lidar localization, before anyone trusts it to steer.
