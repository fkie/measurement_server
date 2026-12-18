# fkie_measurement_server

Web server for collecting measurements, with a ROS 2 bridge. The server only needs the
Python standard library and has no dependency on ROS.

- Measurements are posted via HTTP POST, either individually or as a batch.
- In normal operation, they are stored in a JSON Lines file and kept in memory.
- The server can be reset at runtime via `POST /reset`: the current file is archived,
  the in-memory history is cleared and a new file is started, without restarting the process.
- A GUI receives new measurements live via Server-Sent Events (SSE), without polling.
- The ROS 2 bridge forwards measurement messages to the server and applies TF.

## Architecture

The server accepts measurements from the ROS 2 bridge and other HTTP clients.
A GUI can retrieve existing measurements and receive new ones through SSE.
The ROS 2 bridge is optional; the web server also runs independently of ROS.

~~~mermaid
flowchart LR

    BR["measurement_ros_bridge"]
    EXT["Senders<br/>curl, Python, C++"]

    subgraph SRV["measurement_server - Python stdlib only"]
        direction TB
        API["HTTP API<br/>POST / - single<br/>POST /batch - several"]
        MEM["In-memory history"]
        FILE[("JSON Lines file<br/>name.jsonl")]
        OUT["GET /measurements<br/>GET /events - SSE<br/>GET /info"]

        API -->|"validate + rate limit"| MEM
        MEM -->|"append"| FILE
        MEM --> OUT
        FILE -. "--play: replay<br/>--resolve: deduplicate
        by stamp" .-> MEM
    end

    GUI["GUI / Web client<br/>EventSource"]

    BR -->|"HTTP POST"| API
    EXT -->|"HTTP POST"| API
    OUT -->|"live push via SSE<br/>initial load via GET"| GUI
~~~

In play mode, the server reads measurements from a file instead of storing new
ones and rejects POST requests (including `/reset`). The `--resolve` option is a
separate operation: it writes a deduplicated file and exits.

## Requirements

- Python >= 3.10
- For the bridge: ROS 2 (Humble or newer) and [fkie_measurement_msgs](https://github.com/fkie/fkie_measurement_msgs)

## Installation

Web server only, without ROS:

~~~bash
cd fkie_measurement_server
pip install . --break-system-packages
measurement_server --port 32276
# or: python -m fkie_measurement_server
~~~

With ROS 2:

~~~bash
colcon build --packages-select fkie_measurement_server
source install/setup.bash
~~~

## Starting the web server

~~~bash
measurement_server --port 32276 --name test
~~~

All options are optional:

- `--port N`: port to listen on (default 32276)
- `--host ADDR`: bind address (default 0.0.0.0, use 127.0.0.1 for local use)
- `--name NAME`: file name `<NAME>.jsonl` (default `measurements`)
- `--data-dir DIR`: directory for measurement files (default `./measurement_data`)
- `--append`: append to the last file
- `--clear`: delete all files of this name and start over
- `--play FILE`: replay a file, nothing is stored, new POSTs are rejected (HTTP 409)
- `--play-speed F`: playback speed factor (default 1.0, 0 = no delay)
- `--resolve FILE`: keep only the last measurement per `stamp`, write a new file and exit
- `--resolve-output FILE`: output file for `--resolve` (default `<input>_resolved.jsonl`)
- `--max-rate HZ`: max. single measurements per second and client (default 10, 0 = unlimited)
- `--max-batch-rate HZ`: max. batches per second and client (default 0.1, 0 = unlimited)
- `--reset-id ID`: if set, `POST /reset` is only accepted with this ID (default: no protection). Allowed characters: letters, digits, `.`, `_`, `~`, `-` (max. 128). Not usable with `--play` or `--resolve`.
- `-v`: debug output

`--append`, `--clear`, `--play` and `--resolve` are mutually exclusive.

### Files

- Current file: `<data-dir>/<name>.jsonl`, one measurement per line (JSON Lines).
- On start without `--append`, an existing file is renamed to
  `<name>_<YYYYmmdd_HHMMSS>.jsonl` (timestamp = modification time of the file).
- `--clear` also deletes these renamed files.
- `--resolve` only compares the field `stamp`. The key can be extended with
  `RESOLVE_KEY_FIELDS` in `storage.py`, e.g. by `unique_serial_id` and `sensor`.
- `POST /reset` does the same as a start without `--append` while the server keeps running:
  the current file is renamed to `<name>_<YYYYmmdd_HHMMSS>.jsonl` and a new empty
  `<name>.jsonl` is created (see [Resetting the server](#resetting-the-server)).

## Sending measurements

Required fields:

- `stamp`: time in seconds (decimals = milliseconds)
- `x`, `y`: position (e.g. UTM)
- `yaw`: heading in rad (east = 0, as in ROS)
- `sensor`: sensor name
- `value`: measured value (number)

Optional: `frame_id`, `z`, `pitch`, `roll`, `utm_zone_number`, `utm_zone_letter`,
`unique_serial_id`, `manufacturer_device_name`, `device_classification`, `source_type`,
`unit`, `client`.

Single measurement:

~~~bash
curl -X POST "http://localhost:32276/?frame_id=world&stamp=25.500&x=366188&y=5609559&z=255&yaw=0.0&pitch=0&roll=0&utm_zone_number=32&utm_zone_letter=U&client=my-system&unique_serial_id=T-4000&manufacturer_device_name=Terminator%20Modell%204000&device_classification=T&sensor=threat-level&source_type=visual&unit=of%2010&value=6"
~~~

Several measurements in one call (JSON array or `{"measurements": [...]}`):

~~~bash
curl -X POST http://localhost:32276/batch -H "Content-Type: application/json" \
  -d '[{"stamp":25.5,"x":1,"y":2,"yaw":0,"sensor":"a","value":1},{"stamp":26.5,"x":1,"y":2,"yaw":0,"sensor":"a","value":0}]'
~~~

For batches: if one measurement is invalid, the whole batch is rejected and nothing is stored.

Python and C++ examples can be found [here](./examples/readme.md).

### Responses

- `201`: stored (`accepted`, `first_seq`, `last_seq`)
- `400`: required fields missing or invalid values (the text names the fields, batches include the index)
- `409`: server runs in play mode (also for `POST /reset`)
- `413`: body or batch too large (max. 10 MB or 10000 measurements)
- `429`: rate limit exceeded (header `Retry-After`)
- `500`: file not writable

### Rate limits (per client IP)

- Single measurements: at most 10 Hz
- Batches (more than 1 measurement): at most one batch every 10 s (0.1 Hz)
- Both counters are separate. Rejected requests are not counted.
- A tolerance of 5 % against timing jitter applies.

## Resetting the server

`POST /reset` starts a new recording without restarting the process:

- The current file is archived as `<name>_<YYYYmmdd_HHMMSS>.jsonl` (timestamp = modification
  time, a counter is appended on name collisions). The old data is kept.
- The in-memory history is cleared. `seq` starts at 1 again.
- A new empty `<name>.jsonl` is created.
- If the current file is empty or missing, no archive file is created.
- Connected SSE clients stay connected and receive a `reset` event (see below).
- The request body is ignored. The endpoint is not rate limited.

If the server was started with `--reset-id`, the ID must be sent as header `X-Reset-Id`
or as query parameter `id`. Without a matching ID the reset is refused and nothing is changed.

~~~bash
curl -X POST http://localhost:32276/reset                                  # without --reset-id
curl -X POST http://localhost:32276/reset -H "X-Reset-Id: my-secret-42"    # with --reset-id
curl -X POST "http://localhost:32276/reset?id=my-secret-42"                # alternative
~~~

Example response:

~~~json
{"status":"ok","cleared":42,"archived":"measurement_data/measurements_20261208_141900.jsonl","file":"measurement_data/measurements.jsonl"}
~~~

Responses:

- `200`: reset done (`cleared`, `archived` or `null`, `file`)
- `403`: the server requires a reset ID and it is missing or wrong
- `409`: server runs in play mode
- `500`: file could not be renamed or created (if renaming fails, nothing is changed)


A reset can also be triggered in the browser via the [admin page](#retrieving-data-gui)
(`/admin`). The page does not change anything by itself; it only sends `POST /reset`.

## Retrieving data (GUI)

- `GET /measurements?since=N&limit=M`: existing measurements (`since` = last known `seq`)
- `GET /events[?since=N]`: live stream (SSE). With `since`, missed measurements are sent
  first, then live data. `EventSource` resumes after a connection loss via `Last-Event-ID`.
  After `POST /reset`, all connected clients receive the event `reset` (with `id: 0`).
  Clients should then discard their local data, because `seq` starts at 1 again.
  A client that reconnects with an old `Last-Event-ID` from before the reset gets
  no matching backlog; it should load `GET /measurements` again.
- `GET /info`: status (mode, file, count, clients, limits, `reset_protected`). The reset ID itself is never shown.
- `GET /admin`: simple admin page in the browser (status and reset button). The reset ID
  is entered in the page and sent as header `X-Reset-Id`. Example: `http://localhost:32276/admin`

Example:

~~~javascript
const base = "http://localhost:32276";
const { measurements, last_seq } = await (await fetch(`${base}/measurements`)).json();
measurements.forEach(show);
const es = new EventSource(`${base}/events?since=${last_seq}`);
es.onmessage = (ev) => show(JSON.parse(ev.data));
es.addEventListener("reset", () => clearView()); // server was reset, seq starts at 1
~~~

## ROS 2 bridge

The bridge subscribes to measurement topics, applies TF where needed and forwards
the resulting measurements to the web server over HTTP.

The following diagram shows the bridge's default topic names. A sensor driver
only needs to publish one of the supported message types.

~~~mermaid
flowchart LR
    subgraph ROS["ROS 2"]
        direction LR
        DRV["Sensor driver<br/>e.g. fkie_measurement_sensor_simulator<br/>or another compatible ROS 2 driver"]
        TF["TF tree<br/>e.g. static_transform_publisher"]
        T1["/in_measurement<br/>Measurement"]
        T2["/in_measurement_located<br/>MeasurementLocated"]
        T3["measurement_array<br/>MeasurementArray"]
        BR["measurement_ros_bridge<br/>TF transformation<br/>One measurement per MeasurementValue<br/>Queue, batching and retries"]

        DRV --> T1
        DRV --> T2
        DRV --> T3
        T1 --> BR
        T2 --> BR
        T3 --> BR
        TF -.->|"TF lookup"| BR
    end

    API["measurement_server"]
    BR -->|"HTTP POST"| API
~~~

The driver's topic names must match the configured bridge subscriptions; use
topic configuration or remapping if needed. For example, the sensor simulator's
sample configuration publishes to `measurement`, while the bridge's default
single-measurement topic is `/in_measurement`.

Start the bridge:

~~~bash
ros2 run fkie_measurement_server measurement_ros_bridge \
  --ros-args -p server_host:=localhost -p server_port:=32276 -p global_frame:=world
~~~

Subscribed topics:

- `topic_sub_measurement_array` (`MeasurementArray`, default `measurement_array`, empty = disabled)
- `topic_sub_measurement` (`Measurement`, default `/in_measurement`, empty = disabled)
- `topic_sub_measurement_located` (`MeasurementLocated`, default `/in_measurement_located`, empty = disabled)

Parameters:

- `server_host` (default `localhost`)
- `server_port` (default `32276`)
- `client` (default empty)
- `global_frame` (default `world`): target frame for all poses, empty = TF disabled
- `tf_fallback_latest` (default `true`): use the latest transform if none exists for the message stamp
- `utm_zone_number` (default 32), `utm_zone_letter` (default `U`): fallback if the message has no zone
- `ignore_full_history` (default `true`): ignore messages with `full_history`
- `queue_size` (default 10000): send queue, on overflow measurements are dropped and logged
- `max_batch_size` (default 1000)
- `max_retries` (default 3), `request_timeout` (default 5.0 s)
- `min_single_interval` (default 0.11 s), `min_batch_interval` (default 10.5 s): keep the server limits

### TF handling

- Located measurements: the pose is transformed from its frame (`pose.header.frame_id`, otherwise
  `measurement.header.frame_id`) into `global_frame`. Position and orientation are transformed.
- Measurements without pose: the position is the origin of the sensor frame
  (`header.frame_id`) in `global_frame`. Without `frame_id` they are dropped.
- A pose without frame, or already in `global_frame`, is sent unchanged.
- The lookup uses the message stamp first. If that fails and `tf_fallback_latest` is true, the
  latest transform is used. If there is still no transform, the measurement is dropped and a
  warning is logged (throttled).
- Lookups never block. Measurements that arrive before the first TF data are dropped.
- The server receives `x`, `y`, `z` in `global_frame`, so `global_frame` should be a UTM-based frame.
- Orientation is converted from the quaternion to roll, pitch and yaw.
- One measurement is sent per `MeasurementValue`.

## Launch files

The launch file starts the server and the bridge:

~~~bash
ros2 launch fkie_measurement_server measurement_server.launch.xml port:=32276 name:=test

# Append to the last file
ros2 launch fkie_measurement_server measurement_server.launch.xml server_args:="--append"

# Play mode without bridge
ros2 launch fkie_measurement_server measurement_server.launch.xml \
  server_args:="--play measurement_data/test.jsonl" start_bridge:=false
~~~

The server is started as a normal process with `python3 -m fkie_measurement_server`.
The workspace must be sourced for this (or the package installed with `pip`).

## Development

~~~bash
pip install pre-commit
pre-commit install
pre-commit run --all-files
~~~

- Type checking with basedpyright (configuration in `pyproject.toml`)
- Update the versions in `.pre-commit-config.yaml` with `pre-commit autoupdate`

## Security and limits

- The server has no authentication. Use `--host 127.0.0.1` for local operation.
- The whole history is kept in memory.
- Several senders behind the same IP share the rate limit.
- `POST /reset` is protected only if the server was started with `--reset-id`. Without it, anyone who
  can reach the server (or any web page via CORS) can trigger a reset. No data is deleted, since the
  file is archived.
- The reset ID is sent in plain text (HTTP, no TLS) and is visible in the process list
  (`ps`) and shell history. It protects against accidental or casual resets, not against
  attackers in the network.
- Failed reset attempts are logged as warnings; the ID is masked in debug logs.
- Archived files accumulate until they are removed with `--clear` on the next start.
- `GET /admin` itself is not protected and shows the same status as `GET /info`. A reset
  from the page still needs the reset ID if `--reset-id` is set. The ID is not stored by the
  page. The page cannot be embedded in other pages (`X-Frame-Options`, CSP).

## License

MIT
