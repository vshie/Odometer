# BlueOS Odometer Extension

The BlueOS Odometer Extension tracks your vehicle's usage stats and maintenance history, providing you with valuable data about your vehicle's operational life and history. When understanding failure rates and the cost of system operations vs. time, data is key! This extension aspires to be like the odometer of your car - but perhaps easier to fiddle with! 

![Odometer interface: instrument cluster, oscilloscope, time in mode, motor run hours, trip log and service record](https://raw.githubusercontent.com/vshie/Odometer/main/docs/interface.png)

## Features

- **Uptime Tracking**: Counts total minutes of vehicle operation
- **Armed/Disarmed Time**: Tracks how long your vehicle has been in armed vs. disarmed states
- **Per-Thruster Run Hours**: Individual run-hour tracking for each thruster
- **Thruster Duty Cycle**: Average throttle per thruster while armed
- **Battery Monitoring**: Records battery voltage and detects battery swaps
- **Maintenance Log**: Add and track repair, replacement, and maintenance events, plus BlueOS Self Test runs imported automatically
- **Sea State** (boats): wave height and period estimated from the autopilot's own logs, filled into the per-minute log and each trip
- **Data Export**: Download all collected data as CSV files, or a PDF report
- **Cockpit Widget**: Session distance, total hours and lifetime energy at a glance

## Interface

The page is laid out like an instrument panel, with a **Night** (backlit dash) and **Bench** (80s test-gear) look; the switch at the top right picks one and is remembered.

- **Header:** vehicle name and autopilot system ID, plus tell-tale lamps for link, armed, low voltage (3.2 V/cell for 4S or 6S packs), hard use (this session) and GPS fix.
- **Cluster:** battery volts (4S/6S maximum marks and low-voltage zones), current, CPU temperature and share of time armed, with mechanical counters for total hours, this session and armed hours. Gauges update every few seconds.
- **Scope:** battery volts, CPU temperature and speed (boats) or depth (ROVs) over this session, the last 24 hours or 7 days, plus wave height on a boat once some has been estimated (CH4). Hover or touch for values.
- **Time in mode**, **motor/thruster run hours** with average throttle, devices, lifetime energy, distance and battery swaps.
- **Trip log:** one row per session (with sea state on a boat), with CSV export of the full per-minute log, a PDF report, and delete/clear.
- **Service record:** filter by type (all records by default); pick a type to add one, optionally resetting motor run hours. Records can be re-dated or deleted, and exported as CSV.

## Installation

Once launched in the Extensions Manager, install this extension directly from the Extensions page in your BlueOS web interface.

## Manual Install

To install Odometer manually from the BlueOS Extension Manager, choose **Install from Scratch** from the + icon in the lower right of the Installed Extensions page and use:

```text
Image: vshie/blueos-odometer
Tag: 2.0.2
```

(Use the `beta` tag for the latest development build.)

Copy and paste this permissions JSON when BlueOS asks for extension permissions:

```json
{
  "ExposedPorts": {
    "80/tcp": {},
    "8765/tcp": {}
  },
  "HostConfig": {
    "CpuPeriod": 100000,
    "CpuQuota": 100000,
    "Binds": [
      "/usr/blueos/extensions/odometer/data:/app/data",
      "/usr/blueos/extensions/odometer/logs:/app/logs",
      "/root/.config/blueos/ardupilot-manager/firmware/logs:/app/autopilot_logs:ro"
    ],
    "ExtraHosts": ["host.docker.internal:host-gateway"],
    "PortBindings": {
      "80/tcp": [
        {
          "HostPort": ""
        }
      ],
      "8765/tcp": [
        {
          "HostPort": ""
        }
      ]
    }
  }
}
```

The other fields don't matter, make them something logical!

## How It Works

### Usage Tracking

The Odometer polls the Mavlink2Rest API once per minute to:

1. Increment the total uptime counter
2. Check armed status and increment the relevant counter (armed or disarmed). If the autopilot stops sending HEARTBEAT for more than 10 seconds, the vehicle is treated as offline (not armed), since Mavlink2Rest keeps serving its last cached message
3. Monitor battery voltage and detect battery swaps (when voltage increases by > 1V)
4. Record all this data to a persistent CSV file

### Connection

The extension finds the vehicle on its own:

- **BlueOS host:** it tries `host.docker.internal`, the container's default gateway (the Docker host), `192.168.2.2` and `blueos.local`, then keeps using whichever answers. The same host is used for the vehicle name and clock.
- **Autopilot system ID:** it is discovered from Mavlink2Rest (the system whose component 1 sends a fresh autopilot HEARTBEAT), so vehicles with `SYSID_THISMAV`/`MAV_SYSID` other than 1 are tracked. If that system goes quiet, it is rediscovered.

Changes are logged once (endpoint in use, autopilot found or lost, vehicle online/offline), and the current state is shown as a chip at the top of the page and returned under `connection` in `/stats`.

A startup is counted when the vehicle has rebooted (detected from the kernel boot ID), not when only the extension restarts. Dive time is only counted for ArduSub vehicles.

### Energy

Each power-on block (or hot battery swap) is a session. Session energy comes from the autopilot's `BATTERY_STATUS.energy_consumed` (falling back to `current_consumed` in mAh x average voltage), measured from the reading when the session started so an extension restart never counts the same energy twice. Lifetime energy is the sum of all closed sessions plus the current one.

### Per-Thruster / Per-Motor Tracking

The extension detects vehicle type from the MAVLink HEARTBEAT message and tracks run hours per thruster (ROVs) or per motor (boats):

- **ArduSub** (ROV): 4–8 thrusters (default 8)
- **BlueBoat/ArduRover** (boat with skid steer): 2 motors

Thrusters are mapped to output channels from the autopilot's `SERVOn_FUNCTION` parameters (Motor1-8 for ArduSub, ThrottleLeft/ThrottleRight for boats), so a 6-thruster BlueROV2 shows 6 thrusters. Until the parameters can be read, ArduSub defaults to 8 thrusters and boats to 2 on channels 1..N.

Output PWM is sampled every 5 seconds. A thruster's run time only accrues while the vehicle is armed and that thruster's output is more than 25 us from neutral (1500 us), so each thruster's hours reflect when it actually ran.

### Hard Use

A session is flagged as hard use when either:

- its peak battery current (sampled once per second while armed) exceeds **70 A on ArduSub** or **22 A on ArduRover/boats**, or
- a thruster/motor was above **80% throttle** (more than 320 us from neutral) for more than **20% of the armed time**.

Older sessions, recorded before throttle time was tracked, are judged on peak current alone. The flags on recorded sessions are re-evaluated whenever the rule or the vehicle type changes. The UI shows position grids to correlate numbers with physical layout (e.g. vertical vs horizontal thrusters for ROVs, port/starboard for boats).

Accessories (added via **Add Device**) accrue run time whenever their output differs from their configured **Off PWM** (default 1100 us, typical for lights; use 1500 for a gripper).

### Sea State (boats)

On an ArduRover boat, the extension reads the autopilot's dataflash logs (`.BIN`, mounted read-only from BlueOS) once
each has been closed for an hour, and estimates the sea state for every minute the boat spent in **AUTO**:

- **How:** earth-frame vertical acceleration from the IMU (rotated with the logged roll and pitch), band-passed to
  1–12.5 s periods and integrated twice to heave. **Hs** (significant wave height) is 4 × the standard deviation of heave
  over a 20-minute window; **Tp** is the peak of the heave spectrum and **Tm02** the mean period (steadier, and
  what the trip log shows). Roll rms is recorded alongside.
- **Only AUTO:** a boat running a mission holds a steady course and speed. Manual driving, docking and handling ashore
  would read as waves, so those minutes are left blank.
- **Swell, from GPS:** the IMU estimate can't see swell longer than 12.5 s. Where a GPS receiver's height tracks the
  IMU heave in the wave band (coherence of at least 0.7 over 2.5–6.7 s periods), the two are blended (GPS below
  0.15 Hz, IMU above, over 1–22 s) into a second, swell-inclusive Hs and its peak period. It's shown as a "swell" line
  in the trip log when it adds at least 5 cm. Below 0.10 m it reads 0: GPS noise alone reaches about 0.09 m. The
  headline Hs stays IMU-only, the figure that has matched conditions seen on the water; the swell figure hasn't been
  checked against observations yet. Each run's receiver, GPS lag and coherence are kept in `sea_state_logs.json`.
- **Where it goes:** the `sea_hs_m`, `sea_tp_s`, `roll_rms_deg`, `sea_tm02_s`, `sea_hs_swell_m` and `sea_tp_swell_s`
  columns of `odometer.csv` for the matching minutes
  (matched by GPS time, and only where the odometer also saw the vehicle armed), the trip log's SEA column (median Hs
  and mean period over the trip's AUTO time, plus swell where GPS adds it; "NO AUTO" if it had none), CH4 on the scope
  (hover shows swell too), and the PDF report.
- **Backfill:** every log already on the vehicle is processed on first run, oldest first. Processed logs are recorded in
  `sea_state_logs.json` and done again only if they change or the method is updated. Progress is under `sea_state` in
  `/stats`.

It is an estimate from a small boat, not a wave buoy: the method's results have matched conditions seen on the water,
but it hasn't been calibrated against a buoy at the same spot. While under way, Tp is the period at which the boat meets
the waves rather than the true wave period. The headline leaves out swell longer than 12.5 s: double integration turns
slow attitude and IMU drift into large false "swell", and widening the IMU band read well above what was really there.
That's what the GPS swell figure is for, and why it needs the coherence gate. Body-frame
AccZ alone reads high on a rolling day (roll leaks into it as false heave), which is why the attitude is used.

### Maintenance Logging

The maintenance log helps you track all important events related to your vehicle's upkeep. You can access it through the web interface, where you can:

1. **Add New Records**:
   - Select an event type (Repair, Replacement, Maintenance, Inspection, Thruster Sticking, or Note)
   - Add detailed description of the work performed
   - For **Replacement** or **Repair**: optionally select which thruster(s) were replaced/repaired and check "Reset run hours" to zero the run-time for those thrusters
   - For **Thruster Sticking**: select which thruster(s) were found sticking and required minor intervention
   - Records are automatically timestamped with the current time

2. **Edit Records**:
   - Click the pencil icon next to any record
   - Modify the date and time to reflect when the event actually occurred
   - This is useful for logging past maintenance events

3. **Delete Records**:
   - Click the trash icon next to any record
   - Confirm the deletion in two steps to prevent accidental deletions
   - This action cannot be undone

4. **View Records**:
   - Records are displayed in a table format
   - Each record shows the date/time, event type (color-coded), and details
   - Use the pagination controls to view more records
   - Records are sorted by date (newest first)

5. **Export Records**:
   - Download all maintenance records as a CSV file
   - Useful for backup or analysis in spreadsheet software

### Event Types

The maintenance log supports the following event types, each color-coded for easy identification:

- **Repair** (Red): For fixing issues or problems
- **Replacement** (Blue): For replacing components or parts
- **Maintenance** (Green): For documenting routine maintenance tasks
- **Inspection** (Amber): For system checks and inspections
- **Thruster Sticking** (Orange): For logging when a thruster motor was found sticking and required minor intervention
- **Note** (Grey): For general notes or observations

## BlueOS Self Test Integration

When the [BlueOS Self Test](https://github.com/vshie/BlueOS-SelfTest) extension is running on the same vehicle (found through BlueOS's helper service list), Odometer checks it every 5 minutes and adds each finished test run to the service record as a **Self Test** entry, dated when the run started. The entry summarises the overall result, each output tested, network, device and software checks, any power-sensor calibration applied, the operator and serial number, and names the run's log (linked to the full log while Self Test is running). Thrusters that failed are tagged on the record. A run left unfinished is imported once it is 2 hours old. Each run is imported once: deleting an imported entry does not bring it back.

## Cockpit Widgets

Odometer offers two widgets in Cockpit's edit menu, alongside the other extension widgets:

- **Odometer:** a small strip with this session's distance, total hours and lifetime kWh.
- **Odometer Service Record:** the service record, newest first, with the same type filter and form as the main page for adding records (including thruster tags and run-hour resets). It sits in Cockpit's collapsible container titled "Service Record" and starts expanded; collapse it from Cockpit's title bar. Re-dating and deleting records stay on the main page.

Both are advertised through `cockpit_extras.json` and load through BlueOS's extension proxy, so a placed widget keeps working after the extension is reinstalled. Odometer also streams its counters to Cockpit's data lake over a WebSocket on port 8765.

## Requirements

- BlueOS 1.3.1 or newer, with an ArduPilot autopilot (ArduSub or ArduRover) connected through Mavlink2Rest

## License

This project is licensed under the MIT License - see the LICENSE file for details.

