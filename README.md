# Bobcat Fix

A browser bench for multi-sensor localization of a campus golf cart at the University of California, Merced. It is a proof of concept for an undergraduate research cart: fixed acoustic stations on campus, a speaker and microphone array on the cart, and radar, lidar, an IMU, and wheel odometry fused in one filter.

The idea follows Abualsaud and Gerstoft, “Quaternion-Based Acoustic SLAM for 3D Drone Localization and Source Mapping,” *IEEE Open Journal of Signal Processing*, 2026, [doi:10.1109/OJSP.2026.3689806](https://doi.org/10.1109/OJSP.2026.3689806). That paper fuses acoustic angle-of-arrival and time-difference-of-arrival with an IMU, and it represents orientation with quaternions because a drone moves in 3D. This bench keeps the same acoustic measurements and adds radar, lidar, and wheel odometry, but the cart stays on the ground, so the filter is an extended Kalman filter on the plane. Heading is one angle, not a quaternion. A quaternion attitude state is the right next step if a roof array’s tilt has to be estimated.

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

The state is position, heading, speed, gyro bias, and one acoustic clock bias in meters. Wheel speed and yaw rate are the prediction inputs. Acoustic ranges are either time-difference-of-arrival (the vehicle clock cancels) or one-way time-of-arrival (the clock bias is estimated). Angle-of-arrival, radar range and Doppler, and lidar hits on building corners are further updates. Buildings occlude sound and stop lidar rays. Updates whose Mahalanobis distance is past a gate are dropped, which is how multipath is rejected. A heatmap shows the position Cramér–Rao bound for the current station layout. Where the geometry cannot fix a point, the cell stays red.

## Run it on Windows

Install [Node.js 22](https://nodejs.org/) or newer. In PowerShell, from this folder:

```powershell
npm install
npm test
npm run dev
```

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
- **3D** extrudes the same footprints. Roof heights are not in the snapshot, so the extrusion is only a visual scale.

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

## Tests

```powershell
npm test
```

The suite covers the filter (analytic Jacobians against finite differences, a three-station fix, outlier rejection, clock-bias estimation), chirp detection, the two-way range formula, NTP, road-face tracing, the local meter projection, the OSM campus (named buildings, stations outside footprints, occlusion, fused error falling), and a real WebSocket loopback between two clients.

## Limitations

- Footprints and centerlines are OpenStreetMap, not a survey. Do not use them as a safety map.
- Acoustics are 2D. A roof array would clear its own roof; stations here sit outside the footprint, and any building across the line of sight blocks the ray. Diffraction and a real room impulse response are not modeled. Multipath is an occasional extra delay.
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
