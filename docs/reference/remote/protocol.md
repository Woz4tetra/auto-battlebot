# Remote protocol

`proto/auto_battlebot/msg/status/status.proto` and `command/command.proto` define every status topic and command a browser or a Foxglove panel can use. Each message carries its topic name in a `status_topic` or `command_topic` option (`topic.proto`), with latch and rate for a status topic. C++ and the web read the topic from the generated descriptor. Units, ranges, and absence are in the `.proto` field comments; the tables below add behavior.

`include/remote/protocol.hpp` lists the generated types. `StatusBus`, `decode_command`, and the command queue are built from that list.

## Adding a topic

- Command: a message with a `command_topic` option in `command.proto`, its type in `RemoteCommand`, then a handler in `Runner::handle_commands`. The build fails until the handler exists.
- Status topic: a message with a `status_topic` option in `status.proto`, its type in `StatusMessages`, and a `status_bus->publish(...)` call at the producer.
- Run `scripts/gen_proto.sh`. `tests/remote/test_protocol.cpp` fails on a message in either file that the C++ list lacks, and on a type with a missing or duplicate topic.

## Encodings

Status messages are protobuf. Commands are accepted as protobuf or JSON, by the encoding the client advertised for its channel. The dashboard sends protobuf. Foxglove's Publish panel can only send JSON, so the relay offers `{"json", "protobuf"}` and JSON commands stay supported.

A Foxglove button that inits the field: Publish panel, topic `/command/reinit_field`, message `{}`.

## Decoding

`decode_command` picks the message type from the topic.

- JSON uses the `.proto` field names. Enums are the `.proto` value names: `{"action": "SYSTEM_ACTION_REBOOT_HOST"}`.
- JSON with a missing field that is not `optional` is refused, so a command with no `count` never reads as 0. Unknown fields are ignored. An empty payload reads as `{}`.
- Protobuf does not send a scalar at its zero value, so a missing scalar reads as zero. Missing sub-messages are refused.
- An enum that is `UNSPECIFIED` or a number this build does not know is refused in both encodings.

## Publishing

`StatusBus::publish` serializes on the topic of the message's type. It drops the call when the topic's `rate_hz` says it is too soon, and returns whether it published.

## Status fields

| Field | Meaning |
| --- | --- |
| `System.uptime_s` | Seconds since the app started |
| `System.autonomy_on_s` | Seconds since the autonomy switch last went on. Absent while it is off |
| `System.mcap_file_s` | Seconds since the current MCAP file started. Absent while MCAP recording is off |
| `LabelColor.color` | `#rrggbb`. `[ui.label_colors]` rejects anything else at config parse |
| `Sticks.linear`, `Sticks.angular` | Our robot's sticks as the transmitter read them back, normalized to [-1, 1] |
| `ImagePoint.u`, `ImagePoint.v` | Fractions of the camera image width and height, 0 to 1 on screen |
| `Target.manual` | The dashboard placed this point. The target selector did not pick it |
| `Tracks.field_x`, `Tracks.field_y` | Field size in meters, so the top-down view can draw the outline. Zero before init |
| `Battery.valid` | False until the first good read, and again after `invalid_read_grace` failed reads |
| `Battery.percent` | Estimated state of charge, 0 to 100 |
| `Battery.charging` | Current is flowing into the battery |
| `CameraSettings.profiles` | `DEFAULT` first, then the saved profiles |
| `CameraSettings.modified` | The live values changed since the active profile was applied or saved |

## Commands

| Command | Behavior |
| --- | --- |
| `SetAutoTracking` | On hands targeting back to the target selector. Off holds the target at the field center until a `SetManualTarget` moves it |
| `SetManualTarget` | Moves the held target while auto tracking is off. Refused while it is on, so a stray touch on a view never takes targeting away from the selector. Exactly one of `field` (a tap on the top-down view) or `image` (a tap on the camera view, projected onto the floor) is set |
| `SetRecording` | Runs on a worker thread. Stopping a camera's encoder can take seconds on a stalled pipeline, so the tick must not wait for it |
| `CameraProfile` | `APPLY` a saved profile or `DEFAULT`, `SAVE` the live values under `name`, or `DELETE` `name` |

## Field projection

`include/remote/field_projection.hpp` projects field geometry into the camera image as fractions of the image size, so the dashboard draws over any preview size. It is a pinhole model on the rectified image.

- `unproject_image_point` casts an image point onto the field floor (z = 0) and inverts `project_field_point`. It returns nullopt when the ray points at or above the horizon, or the field or intrinsics are missing. The result can land outside the field.
- `project_field_outline` samples each border side so a side that passes behind the camera is cut where it does, not dropped whole. Every returned polyline has at least two points. Empty when the field or intrinsics are missing.
- `project_camera_marker` projects the top-down view's camera triangle, which sits below the field's -y edge pointing away from it. Order is tip, then the two base corners. It has the same field-frame placement as the triangle in `web/src/components/TopDown.svelte`. Empty when any corner is behind the camera or the field or intrinsics are missing.

## Web client connection

`web/src/lib/connection.ts` is the Foxglove WebSocket client for `viz_relay`: one socket per page, reconnecting forever. Components subscribe by generated message schema, and `web/src/lib/protocol.ts` reads the topic from its option. A status payload that is not protobuf is dropped, so the app and the page must come from the same build. The connection keeps the wanted topics across reconnects and channel re-advertisements, so a subscriber never resubscribes itself.

- The Foxglove SDK server answers 400 unless `foxglove.sdk.v1` is offered. The client library speaks the same wire protocol, so the client offers both subprotocols.
- A handshake that has not opened within `CONNECT_TIMEOUT_MS` (2000) is abandoned. Unplugging the cable mid-attempt leaves the SYN unanswered, and iOS waits over a minute before failing it, with nothing else retrying meanwhile.
- A socket can say open long after its network is gone: the Ethernet link dropping, or Safari handing back a dead socket after the screen unlocks. No close event comes until TCP gives up, minutes later. Status arrives at 10 Hz, so after `SILENCE_MS` with nothing, the client asks the relay over plain HTTP whether it has the app. A failed probe, or an app that is connected while this socket hears nothing, means the socket is dead: it drops the socket and reconnects now. With the app down the relay is quiet on purpose and the socket stays.
