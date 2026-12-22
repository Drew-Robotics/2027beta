# Vision

Questions about the cameras and the pose estimate: why the estimate jumped, why a camera missed a tag, what a camera saw. Each is answered from the log alone. The field is fixed, and the log holds every camera's pose and result.

## The signals

Under `/Telemetry`:

- `Vision/Cameras/<camera>/`:
  - `Result` is every PhotonLib frame, as `proto:photonvision.proto.ProtobufPhotonPipelineResult`, logged when the robot read it. `TagPoses` (`Pose3d[]`) is the field pose of each tag in that frame's `targets`, one sample per `Result`. `TagCorners` (`Translation2d[]`, pixels) is every target's `detectedCorners`, four per tag in `targets` order.
  - A frame is judged as a multi-tag estimate when the coprocessor solved one, and otherwise, if it has a target, as a single-tag frame: range and bearing to the best tag turned into the field by the estimate's own heading at capture, so its rotation is never the PnP one.
  - `AverageTagDistance` (m, from the solved camera pose to the tags the solve used), `TagCount`, `StdDevs`, `Strategy`, `Accepted` and `Reason` are one sample each per judged frame. `Measurement` (`Pose3d`) and `Timestamp` (capture, robot clock, s) are one sample each per judged frame that had a pose, which is every one except `NoHeadingHistory`; `log.measurements` pairs them up.
  - `Strategy` is PhotonLib's `PoseStrategy` name: `MULTI_TAG_PNP_ON_COPROCESSOR` for a multi-tag estimate, `PNP_DISTANCE_TRIG_SOLVE` for a single-tag frame, whose `TagCount` is 1.
  - `StdDevs` is `(x, y, z, rotation)` from `StdDevModel`, so it grows with `AverageTagDistance`² and shrinks with `TagCount`². A single-tag frame's z and rotation are infinite: it carries no height and only our own heading.
  - `Reason` is empty when accepted, and otherwise one of `CapturedInTheFuture`, `CapturedBeforeReset`, `NoYawRateHistory`, `Spinning`, `OutsideField` (off the field by more than the margin), `OffTheFloor` (z outside the height limits), `TagsTooFar` (`AverageTagDistance` over the limit), or `NoHeadingHistory` (a single-tag frame captured before the estimator had a heading for it, as just after a reset). On a `NoHeadingHistory` row `AverageTagDistance` is the camera's own range to the tag.
  - `RobotToCamera` (`Transform3d`), `Intrinsics` (row-major 3×3) and `Distortion` are logged once.
- `Drive/Vision/{Measurement,Residual,Age,StdDevs}` repeat the accepted measurements as the estimator took them, with no camera name. `Drive/Vision/Replays` counts measurements that arrived after a newer one; each made the estimator re-apply the newer ones, which are not logged again.
- `Vision/Target/` is the target pose, a second estimate fed only one structure's tags, logged only while something is scoring by it: `Tags`, `Pose`, and `InUse`, which is false while `Pose` is only the field's estimate. `Cameras/<camera>/` holds its own verdicts, in the columns above from `AverageTagDistance` to `Reason`, `Measurement` and `Timestamp` included. `Vision/Measurement` and the rest repeat what it accepted.
- `Drive/Odometry/EstimatedPose` and `OdometryOnlyPose` are logged every loop.
- In sim only, `Sim/TruePose` and `Sim/Vision/<camera>/`:
  - `TruePose` is the camera's true pose, logged every loop.
  - `VisibleTags`, `HiddenTags` and `HiddenBy` are logged once per frame. `HiddenBy[i]` is the collision-model part that hid `HiddenTags[i]`. `VisibleTagPoses` and `HiddenTagPoses` (`Pose3d[]`) are the same tags as field poses, for AdvantageScope's 3D field.
  - `Resolution` and `DiagonalFov` are logged once.

## The tools

[`vision.py`](vision.py) decodes these signals, with no dependencies. [`field_plot.py`](field_plot.py) needs Pillow, and [`camera_view.py`](camera_view.py) needs trimesh, numpy and Pillow, so run scripts that use them with:

```bash
uv run --with 'trimesh[easy]' --with numpy --with pillow python -I script.py <log>
```

```python
sys.path.insert(0, ".claude/skills/analyze-match")
import vision, field_plot, camera_view

log = vision.VisionLog.read(path)  # log.cameras, log.is_sim, log.samples(name), log.at(name, s)
```

- Times are **seconds from the log's first record**. `log.start_nanos` converts a robot-clock stamp, such as a result's `capture_timestamp_nanos`.
- `log.at(name, s)` holds the last sample; `log.pose_at(name, s)` interpolates a pose between samples as `VisionSim` does, so use it for a pose at a capture time.
- `log.frame(camera, s)` returns the last `Result` at or before `s`, as `(log seconds, photon_result.Result)`. A frame is logged one loop or more after its capture.
- `log.measurements(camera)` returns each judged measurement, with its `capture_seconds` in log time.

Open each PNG you write with the Read tool and describe what it shows.

## Over the field

```python
field_plot.plot(log, out, "src/main/deploy/field/2026-rebuilt-collision.json", start=0, end=15)
```

This draws the collision model from above, then the tracks: true pose in green, odometry only in orange and estimate in blue. Each measurement is a black dot if it was accepted or a red x if it was rejected, with a grey line to the estimate at its capture time. The return value counts the accepted and rejected measurements, and `unavailable` lists the tracks the log lacks. Zoom the window onto whatever bucketing turned up.

**Why did the estimate jump?** Find the jump in `EstimatedPose` against `OdometryOnlyPose`, and in sim against `TruePose`. Then find the accepted measurements just before it, and their `StdDevs` and `Residual`. A measurement accepted with a large residual is the usual cause, and the plot shows it as a long grey line. A `resetPose` jumps all three tracks together.

## A missing tag

`log.why_not_seen(camera, tag, s)` answers from the frame at `s`. Its answer starts with one of these:

- `reported`: the frame has the tag.
- `hidden by <part>`: the sim's ray to a corner hit that collision-model part.
- `dropped by PhotonLib`: the sim saw the tag, but the frame lacks it. Corner noise pushed it off the image, or it was under the minimum area.
- `out of view`: the sim had the tag neither visible nor hidden. Render the view: each `TagView.status` says `facing away`, `behind the camera` or `out of frame`.
- `unavailable`: there is no frame, or this is a match log, which has no `Sim/Vision` to say why. Report it as unavailable, never as clear.

## What a camera saw

```python
view = camera_view.render(log, camera, s, out, "src/main/deploy/field/2026-rebuilt-collision.json")
```

This renders the last frame at or before `s`, from where the camera was when that frame was captured. The image is a 160-pixel-wide depth image through the **collision model**: white is near, black is 10 m away or no hit. Every tag the camera faces and has in frame is outlined in green if it is clear, or red if a part hides it. The corners the camera reported are yellow dots.

- `view.tags[id]` is a `TagView`. `status` is the render's verdict, `blockers` names the parts in the way, `reported` says whether the frame has the tag, and `logged` is the sim's own verdict.
- `view.disagreements` lists the tags where the render and the sim's logged sighting differ. Each one is a finding. Look at the part involved and the occlusion margin.
- `view.pose_source` is `true` in sim. On a match log it is `estimate`: `EstimatedPose` composed with `RobotToCamera`. Say that the view is the estimate's idea of what the camera saw.
- `view.intrinsics_source` says where the camera model came from. `logged intrinsics` without a logged resolution takes the resolution from the principal point. The `placeholder` fallback must be reported as a placeholder.
- The tag layout comes from the `fields-java` jar in the Gradle cache. Pass `layout=` to name a jar or JSON explicitly.

## Tests

Run them as the "Test the log analysis tools" step in `.github/workflows/ci.yml` does.

`test_signal_names` fails when the Java stops writing a name these tools read. When you rename a signal, rename it here as well.
