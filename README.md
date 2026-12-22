# ROS2 Shimmer3 PPG HR 

# Future Improvements
- Move on from obsolete BlueZ rfcomm in `bluez-obsolete-utils` to `bluetoothctl`
- Better source the Docker environment, incorporating commands into the DockerFile instead of copy-pasting into each new terminal.
- Get `matplooter_node.py` up and running (currently incomplete and inactive). Launch parameter `liveplot` currently defaults to false and the window does not appear.
- Appears to be a non fatal error `[shimmer3_node-1] Can't open RFCOMM control socket: Address family not supported by protocol`
- `matplotter_node.py` reuses the same global variable as `bpm_detector` but is hardcoded, which is not clean, and prevents efficiently changing `live_bpm` publishing rate
- `live_bpm` takes between 10 and 30s seconds from startup to publish non-zero data.

# Troubleshooting
- The device node `/dev/rfcomm0` will not be detected if `shimmer3_node` is running. Attempting to run `start.py` in another terminal will end the ongoing process, but not stop the node from spinning.
- If `start.py` does not connect to Bluetooth device, try opening a second terminal and running.
    ```
    bluetoothctl
    scan on
    ```
- If launching returns this error, `[ERROR] [1759514528.907245939] [shimmer3_node]: Could not open serial port [Errno 6] could not open port /dev/rfcomm0: [Errno 6] No such device or address: '/dev/rfcomm0'`, double check
    ```
    ls -l /dev/rfcomm0*
    ```

# Basic Code Structure
`start.py`
- Tests Bluetooth connection (skips rebinding if `/dev/rfcomm0` already exists)
- Auto-detects the USB serial device (`/dev/ttyACM*`, falling back to `/dev/ttyUSB*`)
- Removes any existing `shimmer3` container, then builds and runs a fresh one with host networking (`--net=host`, `--ipc=host`, `--pid=host`) and the detected devices attached. You are now inside the container.

`shimmer3.launch.py`
- Configures launch parameters and other default constants 
- Defines and spins (and eventually destroys on shutdown) nodes:
  -  `shimmer3_node`
      - Connects to Bluetooth
      - Streams and publishes shimmer3 data as singles or chunks 
      - `biosensors/shimmer3_gsr/gsr` (kOhm) and `biosensors/shimmer3_gsr/ppg` (mV): `std_msgs/Float32`, one message per sample, no timestamp. The detectors below read these.
      - `biosensors/shimmer3_gsr/stamped` (added 2026-12-22): every sample with its time, for recording and analysis. `sensor_msgs/JointState`, used only as a standard "header + named values" message so the recorder needs no custom package: `name = [gsr_kohm, ppg_mv, device_time_s]` with the values in `position`.
        - `device_time_s`: the sensor's own sample clock (32768 Hz, unwrapped). Spacing between samples is exact, and a step of 2+ sample periods means lost samples.
        - `header.stamp`: when the sample was taken, on the ROS clock. Computed from the device clock plus the smallest Bluetooth delay seen in the last 10 s (`device_clock.py`), so it has no transmission jitter and follows clock drift, but is late by the constant minimum Bluetooth delay (a few ms). The `Float32` topics arrive ~40-120 ms after capture: each packet is only published once the next two have arrived, plus Bluetooth batching.
        - The stamps need ~10 s after connecting (or after a stream interruption) to settle; start the node well before recording.
  -  `bpm_detector_node`
      - Subscribes to  `shimmer3_node`'s `biosensors/shimmer3_gsr/ppg` topic for live ppg data.
      - Uses `heartpy`'s machine learning models to clean data and determine peaks from a rolling buffer.
      - Calculates bpm from peaklist, providing some cleaning using reasonable upper limits and sample-to-sample heartrate variability (e.g, its unreasonable for two samples 1/50th of a second apart to register heartrates as wide apart as 20bpm) 
      - Publishes heartrate as a single `live_bpm` and rolling buffer `bpm_buffer` for plotting. 
  -  `gsr_detector_node`
      - Subscribes to `shimmer3_node`'s `biosensors/shimmer3_gsr/gsr` topic (skin resistance, kOhm).
      - Converts it to skin conductance (uS = 1000 / kOhm), smooths it (1 Hz low-pass) and splits it into the slow tonic level (0.05 Hz low-pass) and the fast phasic rest.
      - Detects skin conductance responses (SCRs): a peak that rose at least `scr_min_amplitude` above where its steep rise began, within the 5 s before the peak.
      - Publishes at 10 Hz, only while raw samples arrive: `live_gsr` (uS), `gsr_tonic` (uS), `gsr_phasic` (uS), and one `gsr_scr` message per detected SCR (its amplitude, uS).
      - Outside the sensor's valid range it publishes 0 and says why in its status line: no skin contact (below 0.1 uS, i.e. above 10 MOhm - an open circuit even reads negative kOhm) or shorted electrodes (above 125 uS, i.e. below 8 kOhm, the GSR+'s lower limit).
      - Reference values: the GSR+ measures 8 kOhm-4.7 MOhm (125-0.2 uS); skin is typically 1-21 uS ([GSR+ user guide](https://www.shimmersensing.com/support/documentation/shimmer3/hardware/gsr-plus/)). `Shimmer3_GSR_and_PPG_Sample_Data/` holds Shimmer's own sample recording (GSR 0.7-1.4 uS, earlobe PPG with a clear pulse) for comparison.
      - Never put the electrodes or the PPG clip on a person while the Shimmer is in its USB dock (Shimmer safety note).
      - These are for live monitoring. The raw kOhm topic stays the ground truth for analysis; recompute from it offline (e.g. with NeuroKit2) rather than relying on the live SCRs.
  -  `matplotter_node`
      - Subscribes to `bpm_detector_node`'s `bpm_buffer` and outputs a window
      - Can be toggled via launch parameter, on by default. 

# Requirements
- Bluetooth capability (dongle?)
- Install python libraries:
  ```bash
  $ pip3 install open-e4-client pexpect websocket-client
  ```

# Installation
```bash
cd 
git clone --branch main https://github.com/SMARTlab-Purdue/ros2-foxy-wearable-biosensors.git shimmer3
```

# Usage

The first time connecting Shimmer3 device to your computer, you will need to enter the device's pairing code, which is, according to the Shimmer User Manual, by default, `1234`. <br>
This will cause the device to temporarily connect to your computer via Bluetooth then disconnect, signalling it is ready to run.

*Determine RFCOMM channel*

In our case, it is `6`
```
bluetoothctl
sdptool browse <MAC-ADDRESS>
```

*Establish Bluetooth Connection, and build and run Docker Container*

The Dcont is built including `-v $(pwd)/src:/shimmer3/src \`, mounting the `src` folder on the host's computer to the Dcont's running `src` folder, so any edits made to files in that folder (packages) will be reflected and updated.

Every run of `start.py` removes any existing `shimmer3` container and starts a fresh one, so only changes under `src/` persist between runs.
```
python3 start.py
```

*Virtual Environment, Build and Source etc.* 

Copy paste this into the bash after running `python3 start.py`. <br>
(There is probably a better and simple way to incorporate this into the Dockerfile, but I was not able to work it out successfully:'))
```
source /opt/venv/bin/activate # source virtual environment
source /opt/ros/jazzy/setup.bash # source ROS2
sudo chown -R ros:ros /shimmer3/install /shimmer3/build /shimmer3/log
colcon build --merge-install && source install/setup.bash
source /shimmer3/install/setup.bash # source workspace
export PS1="\[\e[38;2;13;183;237m\][CONTAINER \u@\h \w]\$ \[\e[0m\]" # recolor the container prompt to Docker blue for convenience and ✨aeshetic✨
```

*Launch Package*

The above commands do not launch the shimmer3 package. You can do this manually from within the container.

```
ros2 launch shimmer3_pkg shimmer3.launch.py # launch file
```
Launch Parameters:<br>
`ppg_buffer_length`: PPG buffer length with which BPM is found. The smaller, the less filtering, and the more noise.<br>
`hrv_limit`: Maximum plausible change in heart rate between successive beats<br>
`scr_min_amplitude`: Smallest skin conductance rise (uS) counted as an SCR. Default 0.02; raise it (e.g. 0.05) if `gsr_scr` fires on noise.<br>
`liveplot`: Toggles Matplot window.  Default on.

*Reading the log*

After connecting, each node prints one status line every 10 s (`status_period` parameter): INFO when its signal is fine, WARN or ERROR with the likely cause when not. A healthy run looks like:
```
[INFO] [shimmer3_node]: Connected. Streaming GSR + PPG at 50 Hz.
[INFO] [shimmer3_node]: Stream OK: 50.0 Hz, no samples lost
[INFO] [bpm_detector_node]: PPG OK: 50.0 Hz, heart rate 72 bpm
[INFO] [gsr_detector_node]: GSR OK: 50.0 Hz, 4.21 uS, 1 SCR in the last 10 s
```
Until `shimmer3_node` has connected, the detectors print "waiting for shimmer3_node to start streaming".
- `shimmer3_node` - the Bluetooth stream: connection attempts (with `rfcomm`'s own error, e.g. "Device or resource busy" = another program holds the sensor), lost samples (from the sensor's own clock), bytes skipped to find the packet boundaries again (a packet is only published if the next one follows it on the sensor's clock, so damaged packets are dropped, never published), pauses, and no data at all.
- `bpm_detector_node` - PPG: reads 0 mV (clip unplugged / unpowered), no clear pulse (clip off, loose, moving), implausible or noisy heart rate. The first 10 s say "collecting" while its buffer fills. The clip reads ~0 mV for a few seconds after the stream starts, so the checks skip its first 5 s.
- `gsr_detector_node` - GSR: no skin contact (open circuit), electrodes shorted (pads touching, wet), or contact unstable for part of the window (loose fit or plug; under 0.5 s in a window is ignored as a glitch).

*To stop and remove ALL containers*
```
deactivate # venv
sudo docker stop $(sudo docker ps -q)
sudo docker rm $(sudo docker ps -a -q)
```
