# Code map

Made by `node tools/code-map.mjs`; do not edit by hand. Find the file here first, then open only that file.

## App (Kotlin): `app/src/main/java/io/github/invinciblexray/andropi/`

**.**
- `AndroPiApp.kt` (20): Process-wide application class holding the singleton [AndroPiController].
**ai**
- `OptionalDetectionProvider.kt` (42): Isolated boundary for strictly optional neural AI detection (YOLO / SSD MobileNet).
**audio**
- `AudioManager.kt` (44): Robot auditory events for operational status and safety warnings.
**bridge**
- `BridgeCodec.kt` (348): One decoded telemetry line from the ESP32.
- `RoverLink.kt` (56): Connection state of a [RoverLink].
- `UsbSerialLink.kt` (278): Real ESP32 link over USB-OTG serial.
**camera**
- `AdaptiveCameraEngine.kt` (130): Adaptive camera engine that selects between Camera2 and CameraX based on user configuration and hardware capabilities.
- `Camera2CapabilityHelper.kt` (130): Probes device Camera2 capabilities to determine if Camera2 is safely supported without falling back into slow, broken, or emulated LEGACY HAL drivers.
- `Camera2Engine.kt` (351): Native Camera2-backed implementation of [CameraEngine].
- `Camera2EngineStub.kt` (53): Camera2 native engine extension point for future direct manual exposure, zero-copy hardware buffer access, and custom optical flow pipelines.
- `CameraConfig.kt` (30): Camera operational configuration.
- `CameraEngine.kt` (45): Universal camera engine abstraction for Rover Brain.
- `CameraXEngine.kt` (91): CameraX-backed implementation of [CameraEngine].
**control/safety**
- `SafetyController.kt` (303): Deterministic Safety Controller (The Ultimate Hardware Gatekeeper).
**core**
- `AndroPiController.kt` (2139): The unified orchestrator for the AndroPi Android Node.
- `AndroPiService.kt` (261): Foreground service that keeps AndroPi collecting, streaming video, and running perception continuously with the screen off or on.
- `Logbook.kt` (118): Bounded, in-memory event log surfaced on the Logs screen.
- `ModelTypes.kt` (186): Normalized 2D bounding box where coordinates are in [0.0, 1.0].
- `NodeStatus.kt` (274): Whether a given sensor can be read at all.
- `SafetyMirror.kt` (89): Local safety mirror — a secondary indicator, never an authority.
- `SelfCalibration.kt` (97): What the rover found out about itself while driving.
- `SettingsStore.kt` (423): Camera streaming and analysis resolution presets.
- `TelemetryAssembler.kt` (138): Assembles pure Phone Telemetry into a [TelemetryFrame].
- `Units.kt` (82): Unit conversions, math, and time formatting shared by sensors, perception, and networking.
**core/config**
- `RoverBrainConfig.kt` (89): Performance profile tailored to the device hardware class.
**core/model**
- `CameraFrame.kt` (76): Decoupled camera frame domain model for the Rover Brain perception pipeline.
- `CameraGeometry.kt` (71): Physical mounting geometry of the phone camera on the rover.
- `ManualSpeedSetting.kt` (53): Deterministic mapping of operator manual teleoperation speed settings to linear velocities (in meters/second) calibrated to produce exact target PWM duty cycles on the...
- `MotionCommand.kt` (27): Immutable command to drive the rover chassis.
- `Observations.kt` (36): Sensor-derived obstacle observation relative to robot base frame.
- `RobotPose.kt` (20): 2D / 3D spatial pose of the robot in the local odometry or map coordinate frame.
- `RoverSize.kt` (27): Outline of the rover seen from above, wheels and phone included.
- `SafetyState.kt` (61): Deterministic safety clearance levels.
- `SensorStates.kt` (100): Dynamic sensor availability status.
**core/time**
- `RobotClock.kt` (20): High-precision monotonic clock abstraction for robotics timing loops and kinematics.
**esp32/transport**
- `BluetoothTransportStub.kt` (48): Extension point for future Bluetooth Classic SPP / Bluetooth Low Energy (BLE) link.
- `MockTransport.kt` (60): Deterministic in-memory simulated transport for offline JVM tests and desktop emulation.
- `UsbTransport.kt` (98): Production USB-OTG transport implementing [RobotTransport].
- `WifiTransport.kt` (472): Production Wi-Fi TCP Stream transport implementing [RobotTransport].
- `WifiTransportStub.kt` (8): Type alias preserving binary/source compatibility for references to [WifiTransportStub], pointing directly to the production [WifiTransport] implementation.
**flight**
- `FlightFormat.kt` (162): Everything the vision was given for one picture, and what it made of it.
- `FlightRecorder.kt` (158): Why the last recording ended by itself, or could not start.
- `FlightTap.kt` (54): Sits between the vision and its sources and remembers what it was given for the picture in hand.
**fusion**
- `GeometricFreeSpaceEstimator.kt` (243): Geometric free-space estimator that projects physical sensors and visual evidence against the rover's physical footprint and safety margins.
- `RangeVisionCrossCheck.kt` (167): Cross-checks monocular visual expansion (TTC) against physical range telemetry (ultrasonic/ToF).
- `SensorFusionEngine.kt` (253): Fused world model state resulting from combining phone IMU/GNSS, ESP32 ultrasonics/ToF, and vision.
- `SensorGeometry.kt` (98): Standard robotics coordinate convention for Rover Brain:
- `SensorValidator.kt` (90): Validates distance sensors, IMU observations, and encoders against physical limits, freshness windows, and impossible jump discontinuities.
- `VisionMotionCompensator.kt` (81): Compensates visual optical flow against vehicle rotational motion detected by the phone IMU.
- `VisualFreeSpaceEvidence.kt` (49): Common boundary interface for free-space corridor evidence.
**hardware**
- `HardwareCapabilityManager.kt` (398): Pure hardware capability discovery engine.
- `HardwareTypes.kt` (201): High-level device classification for targeted hardware adaptation.
**localization**
- `DistanceScaleLearner.kt` (78): Compares the distance the camera measured on the floor with what a range sensor at the front says, while the rover drives straight at something.
- `GyroLearner.kt` (138): Finds out how wrong the gyro always is:
- `KnownPlaces.kt` (310): A place and a heading (radians, left positive).
- `LandmarkManager.kt` (218): Compact visual landmark with local 2D map position and a 16-byte binary patch descriptor.
- `LocalPose.kt` (119): Observable scale validity state for monocular visual motion estimation.
- `LocalRelocalizer.kt` (125): Outcome of a local relocalization attempt against stored keyframes.
- `LocalizationProvider.kt` (17): Robot localization & odometry estimation boundary interface.
- `PoseComparison.kt` (93): Holds two measurements of the same way against each other:
- `PoseComplementaryFilter.kt` (228): Lightweight 2D complementary filter fusing visual relative motion with phone IMU gyroscope angular rates, zero-velocity detection, and pose-jump protection.
- `StepBridge.kt` (58): The way driven during short gaps in the measuring.
- `TiltLearner.kt` (129): Finds out how far off the assumed tilt of the camera is, from the floor alone.
- `VisualInertialLocalizer.kt` (167): Concrete visual-inertial localizer implementing [LocalizationProvider].
- `VisualMotionEstimator.kt` (404): One frame-to-frame ground-plane odometry measurement.
**mapping**
- `LocalMapModels.kt` (59): State of a single spatial grid cell in the local map.
- `LocalSpatialMap.kt` (420): Bounded 2D spatial grid map with temporal decay and bounded keyframe storage.
- `LocalSpatialMapper.kt` (251): Concrete local spatial mapper implementing [MappingEngine].
- `MapCoordinateTransformer.kt` (98): 2D rigid-body coordinate transformer that converts egocentric polar sector observations and body-frame positions into persistent local map coordinates.
- `MappingEngine.kt` (18): 2D Local Costmap & Occupancy Grid mapping boundary interface.
- `ObstacleMemory.kt` (487): A point that stands above the floor, as measured from the camera:
- `PlaceView.kt` (85): A small grey picture of what the camera sees from one place, to recognise the place again.
- `RoomMemory.kt` (111): What stood around a place where the rover once started.
- `ThingMemory.kt` (77): Remembers recognised things (a chair, a bag) where they were seen, also when they are out of view.
**nav**
- `AutonomousNavigator.kt` (1223): Master Autonomous Navigation Orchestrator.
- `FollowMe.kt` (114): Keeps the goal of the navigator [GAP_M] behind one person.
**nav/arbiter**
- `CommandArbiter.kt` (212): Strict priority tiers for vehicle control commands.
**nav/avoidance**
- `LocalObstacleAvoidance.kt` (102): Tactical avoidance action produced by the local obstacle avoidance assessor.
**nav/control**
- `BackingOff.kt` (265): Wants the rover to turn on the spot where a corner would come too near to a thing, then it first goes back a few centimetres, slowly and straight, over floor it has se...
- `BlindStarts.kt` (105): A standing camera measures no distance, so the first centimetres are driven on an allowance.
- `DifferentialDriveController.kt` (285): Deterministic differential drive kinematic controller.
- `LookAround.kt` (617): The camera sees only ahead.
- `MotionIntent.kt` (56): Directional category of rover locomotion.
- `MotorStartLearner.kt` (110): Finds the duty from which the motors really start, so that nobody has to try values by hand.
- `RefusedWays.kt` (95): The safety gate may refuse to drive the way the navigator wants.
- `TurnSteps.kt` (283): Turns on the spot in short timed steps, pausing until the heading settles.
- `WayChooser.kt` (313): Chooses the direction of the next decimetres, like a dynamic window planner:
**nav/model**
- `LocalGoal.kt` (85): Local 2D navigation goal defined in the rover's local spatial frame (meters).
- `NavigationWorldModel.kt` (70): Aggregated navigation world model capturing spatial, perceptual, and kinematic state.
- `ObjectWorldProjection.kt` (167): Pure, stateless projection utility converting perception [TrackedObject]s into semantic [WorldObject] representations for the [NavigationWorldModel].
- `WorldObject.kt` (78): Metric certainty classification for monocular distance estimates.
**nav/planner**
- `AStarGridPlanner.kt` (648): 2D spatial waypoint along a planned route.
- `FarWay.kt` (147): Leads to a far goal over the places driven before.
- `PathValidator.kt` (88): Result of validating an active planned path against real-time spatial map evidence.
- `WayBack.kt` (215): Steering target along a route, with progress index and distance off route in metres.
**nav/safety**
- `BodyRoom.kt` (144): Whether the outline of the rover, a rectangle, has room for a motion among everything it remembers.
- `HoldStill.kt` (116): Between driving and the E-stop:
- `LosingSight.kt` (137): Notices that the camera is about to see nothing any more, while it still sees:
- `NavigationSafetyGate.kt` (533): Operator text for why nothing moves, or null while motion is allowed.
- `RoverSafetyInputs.kt` (51): What the safety chain (SafetyController, CommandArbiter, NavigationSafetyGate) looks at.
**nav/state**
- `AutonomousNavigationStateMachine.kt` (93): Deterministic operational states of the autonomous navigation architecture.
**nav/transport**
- `CurveKeeper.kt` (70): Makes the rover drive the gentle curve that was asked for.
- `RoverCommandSender.kt` (335): Validating transport sender managing command sequencing, timestamping, rate limiting, and keepalive heartbeats for the ESP32 rover chassis.
**net**
- `BackendClient.kt` (130): HTTP half of the backend contract.
- `BackendRadarClient.kt` (196): BackendRadarClient
- `Backoff.kt` (44): Bounded exponential backoff.
- `Dto.kt` (275): Wire types for the backend contract.
- `IngestSocket.kt` (295): Telemetry uplink and command downlink over `WS /ws/ingest/{vehicle_id}?token=…`.
- `RadarDto.kt` (100): One tracked object as it travels to the control room.
- `RadarPacketBuilder.kt` (80): Builds a VisionRadarPacketDto conforming to backend perception schemas.
- `ServerDiscovery.kt` (79): Discovers the optional AndroPi FastAPI backend server on the local Wi-Fi network (LAN) by listening to broadcast beacons and sending probe packets on UDP port 50007.
- `VideoTransport.kt` (210): Lightweight frame container carrying the encoded image and stream metadata.
**perception**
- `BearingEstimator.kt` (41): Calculates horizontal angular bearing relative to the camera boresight.
- `ByteTracker.kt` (498): High-performance Multi-Object Tracker based on the ByteTrack association algorithm augmented with IMU Camera Motion Compensation (IMU-CMC) for rough terrain.
- `DistanceEstimator.kt` (175): Monocular Visual Distance Estimator.
- `FrameGeometry.kt` (191): Geometry of the camera-frame -> model-tensor transform, and its inverse.
- `ObjectDetector.kt` (78): Supported object detector backends.
- `PerceptionEngine.kt` (51): Per-stage wall-clock cost of one perception pass, in microseconds.
- `PerceptionMailbox.kt` (246): Snapshot representation of a camera frame specifically for asynchronous perception.
- `PhysicalEstimator.kt` (103): Metric Physical Dimensions, Ground Footprint, and Mass Estimator.
- `RoadSegmentationEngine.kt` (73): Road-perception seam.
- `TfliteObjectDetector.kt` (472): Genuine on-device semantic object detector powered by TensorFlow Lite.
- `Tracker.kt` (33): Supported object tracker implementations in AndroPi.
- `Yolo26Detector.kt` (777): Genuine YOLO26n neural object detector implementation for Android.
**perception/benchmark**
- `BenchmarkMetrics.kt` (211): Thread-safe metrics collector for on-device detector benchmarking.
- `DetectorPerformanceSnapshot.kt` (33): Immutable snapshot of detector execution and benchmark performance.
- `DeviceBenchmarkReport.kt` (174): Lifecycle status of an on-device benchmark session.
- `DeviceBenchmarkSession.kt` (439): Deterministic benchmark session engine for on-device performance profiling (Phase 6E).
- `DeviceSystemMonitor.kt` (75): System monitor collecting non-invasive device, memory, and thermal state telemetry.
**perception/model**
- `DetectorFactory.kt` (115): DetectorCreationResult, DetectorFactory
- `DetectorMetadata.kt` (33): Model readiness status for benchmark tracking.
- `DetectorModelId.kt` (34): Model identifiers for on-device object detection benchmark and runtime selection.
- `ModelRegistry.kt` (78): Central registry of supported neural object detection models for benchmark and runtime selection.
**remote**
- `FrameCodec.kt` (105): Thrown when a read timeout occurs after at least one byte of a frame (or its header) was already read.
- `RemoteGate.kt` (560): Joins [RemoteControl] to the rover app on one 50 ms tick thread using a monotonic clock.
- `RemoteKeyStore.kt` (142): Stores the pairing code encrypted with an Android Keystore AES-256-GCM key inside `noBackupFilesDir`, so it stays off backups, DataStore, and logs.
- `RemoteServer.kt` (825): Dual-port TCP server for the rover's remote phone:
- `RemoteSettings.kt` (178): RemoteSection
- `RemoteVideo.kt` (112): ResizedJpeg, interface, RemoteVideoPacket, AndroidJpegResizer, RemoteVideoGate
**robot/mode**
- `RobotMode.kt` (23): High-level robot operational modes.
**robot/sensors**
- `SensorRegistry.kt` (246): Effective status of one sensor as shown to the operator.
**robot/transport**
- `RobotTransport.kt` (46): Universal transport abstraction for communicating between Rover Brain and the robot chassis / ESP32.
- `RoverTransportManager.kt` (242): Observable state of the active rover transport link.
- `TransportStatus.kt` (23): Universal connection state of a [RobotTransport].
- `TransportType.kt` (10): TransportType
**root**
- `RootDiagnostics.kt` (44): Non-invasive capability boundary for optional advanced root diagnostics.
**rust**
- `NativeBrain.kt` (185): The computing for the way, the map and the place of the rover in Rust (`rust/robobrain`).
- `NativeBrainCheck.kt` (235): Does the same made-up tasks with the Rust versions and the Kotlin ones, through the same functions the app uses, and compares every number, see [NativeBrain].
- `NativeDecide.kt` (507): When the rover turns, stops or goes back, in Rust (`decide.rs`):
- `NativeGate.kt` (365): The numbers of one call, in the order in which Rust takes them.
- `NativeMemory.kt` (270): The whole [ObstacleMemory] in Rust (`memory.rs`), with the same numbers.
- `NativePlaces.kt` (41): The computing of [KnownPlaces] in Rust (`floor_match.rs`, `pose_graph.rs`).
- `NativeSplit.kt` (160): Tells the floor from what stands on it in Rust (`split.rs`):
- `RustComparison.kt` (46): Compares the Rust versions with the Kotlin ones once, before Rust is used.
**sensors**
- `ArCoreCamera.kt` (971): ARCore camera pose expressed in AndroPi's horizontal floor frame relative to the first tracking frame after [ArCoreCamera.start]:
- `BatteryMonitor.kt` (80): Phone battery → the backend's `battery` field.
- `CameraController.kt` (574): Owns the unified CameraX pipeline for AndroPi:
- `CameraTiming.kt` (50): Where the time of the camera thread goes:
- `DeviceHealth.kt` (96): Monitors handset hardware resources:
- `FrameCadence.kt` (38): Chooses which pictures of the camera are used, so that on average as many come through as were asked for.
- `GyroYawTrack.kt` (95): Adds up every gyro sample into a heading, so that the turn between two camera pictures is known exactly, also when pictures are skipped or the turn rate changes betwee...
- `ImuSensor.kt` (447): Phone IMU → the backend's `imu_*` fields.
- `LocationSource.kt` (149): GPS → `latitude` / `longitude` (+ `speed` when the fix carries it).
- `NetworkMonitor.kt` (79): Tracks the default network for AndroPi.
- `PhoneTurn.kt` (44): Which way round the phone is held, from gravity:
- `TiltFilter.kt` (38): Tilt of the phone from accelerometer and gyro together.
- `VisibilityEstimator.kt` (214): Output of the on-device visibility heuristic.
- `YuvJpeg.kt` (144): Converts a CameraX `YUV_420_888` [ImageProxy] to JPEG bytes for `POST /api/vision/frame`.
**sensors/base**
- `SensorProvider.kt` (30): Universal contract for an onboard sensor provider.
**sensors/imu**
- `ImuProvider.kt` (26): Interface for Inertial Measurement Unit providers.
**sensors/light**
- `LightProvider.kt` (69): Interface and Android SensorManager implementation for ambient light sensing.
**sensors/location**
- `LocationProvider.kt` (14): Interface for GNSS / location providers.
**sensors/magnetometer**
- `MagnetometerProvider.kt` (78): Interface and Android SensorManager implementation for magnetic compass sensing.
**sensors/motion**
- `MotionProvider.kt` (16): Interface for phone motion and vibration detection providers.
**sensors/rotation**
- `RotationVectorProvider.kt` (83): Interface and Android SensorManager implementation for fused orientation vector.
**sim**
- `JpegLuma.kt` (38): Turns a JPEG into brightness values, the same thing a camera's Y plane holds.
- `SimBelief.kt` (55): What the app thinks (position, map, route), sent to the simulator so that it can draw it next to the truth and measure the error.
- `SimCamera.kt` (300): What the simulated rover's phone camera and motion sensor report right now.
- `SimCameraLink.kt` (226): One picture from the simulated rover's camera, with the motion sensor reading of the same moment.
**ui**
- `AndroPiScreen.kt` (164): App shell (landscape):
- `AndroPiViewModel.kt` (615): ViewModel powering the unified Rover Brain Android interface.
- `MainActivity.kt` (78): Main Activity for AndroPi.
**ui/components**
- `CameraPreviewView.kt` (500): Camera Preview View with:
- `DisplayState.kt` (37): For values that change many times a second and are only looked at.
- `LocalMapView.kt` (597): Tactical 2D Local Spatial Map Display.
- `RoverOperatorCards.kt` (522): Manual drive:
- `RoverSensorsCard.kt` (155): Rover sensors:
- `SimCameraView.kt` (52): Simulator mode:
- `VisualInertialMotionView.kt` (780): Real-time Camera + Phone IMU Visual-Inertial Motion & Geometric Free-Space Panel.
**ui/components/common**
- `Common.kt` (499): Compact chip:
**ui/screens**
- `CameraScreen.kt` (87): Live camera with detections (left) and the visual-inertial motion view (right).
- `DriveScreen.kt` (301): The one warning worth showing next to the drive buttons:
- `LogsScreen.kt` (273): Records pictures, sensors and decisions of a drive, to look at and run again on a PC.
- `SensorsScreen.kt` (169): SensorsScreen
- `SettingsScreen.kt` (818): Camera mount geometry + rover kinematics (sent to the ESP32 as CONFIG) and the performance profile.
- `StatusStrip.kt` (171): One subsystem's honest state.
**ui/theme**
- `Color.kt` (48): 
- `Dimens.kt` (27): Spacing, radius and touch-target tokens.
- `Theme.kt` (45): AndroPiTheme
- `Type.kt` (41): Type scale.
**vision**
- `EgoFlow.kt` (172): How the camera turned between two pictures, about its own axes:
- `Expansion.kt` (51): How much a followed point moved away from where the rover drives to, for its distance:
- `FastFeatureDetector.kt` (187): High-speed FAST (Features from Accelerated Segment Test) corner detector.
- `FeatureModels.kt` (13): 2D visual feature point on the camera image plane.
- `FloorShake.kt` (134): What the gyro leaves over when the phone rocks:
- `FlowValidator.kt` (77): Validates optical flow vectors and rejects outliers, extreme jumps, and noise.
- `FoeEstimator.kt` (20): Focus of Expansion horizontal coordinate in normalized [0, 1] frame space.
- `GeometricVisionPipeline.kt` (984): Production-ready lightweight Camera + IMU Visual-Inertial Geometric Vision Pipeline.
- `ImuRotationCompensator.kt` (134): Disentangles camera ego-rotation from scene translation in sparse optical flow.
- `LegFinder.kt` (803): One upright thin leg seen in a camera picture.
- `LocalVisualOccupancyGrid.kt` (162): Geometric state of a local visual occupancy cell.
- `LucasKanadeOpticalFlow.kt` (219): High-performance sparse Lucas-Kanade optical flow estimator with 2-level pyramid.
- `NativeVision.kt` (116): The heavy loops of the vision in Rust (`rust/robobrain`).
- `NativeVisionCheck.kt` (79): Compares the Rust loops with the Kotlin ones on this phone, see [NativeVision].
- `NoisyPicture.kt` (70): A camera in a dark room gives a grainy picture.
- `OpticalFlowEstimator.kt` (41): Lucas-Kanade sparse optical flow boundary interface.
- `RansacFlowFilter.kt` (121): Result of RANSAC geometric flow consensus filtering.
- `RegionalTtcEstimator.kt` (122): Regional Time-To-Collision (TTC) estimator based on first-principles radial optical flow expansion.
- `RobustFoeEstimator.kt` (124): Focus of Expansion (FOE) estimation using robust weighted least-squares line intersection.
- `SceneGeometryAssessor.kt` (88): Assesses whether current monocular camera and scene geometry is reliable enough to trust.
- `ShiTomasiFeatureDetector.kt` (145): Interface for 2D visual feature detection on [CameraFrame].
- `TtcEstimator.kt` (18): Minimum Time-To-Collision in seconds across the field of view.
- `VisionModels.kt` (143): Risk classification level for spatial sectors ahead of the rover.
- `VisionPipeline.kt` (33): Output packet produced by a vision pipeline execution pass.
- `VisualImuConsistencyChecker.kt` (157): Validates consistency between camera-derived motion and phone IMU telemetry.
- `VisualInertialMotionEstimator.kt` (276): Structured estimate produced by [VisualInertialMotionEstimator].
- `WallFoot.kt` (140): Where upright things meet the floor, from one picture, also standing still and also when they are plain.

## Rust: `rust/robobrain/src/`

**.**
- `brain.rs` (280): The functions Kotlin calls for the way, the map and the place of the rover (`NativeBrain`).
- `decide.rs` (1003): When the rover turns, stops or goes back:
- `floor_match.rs` (2603): Floor texture matching for drift correction on a small robot with a forward-looking phone camera.
- `gate.rs` (908): The last word before the motors:
- `jni.rs` (204): The functions Kotlin calls for the vision (`NativeVision`), and the way to Java's arrays.
- `lib.rs` (25): The computing of the rover's brain:
- `locate.rs` (362): Where the rover is:
- `map.rs` (271): Puts one picture into the map, see `LocalSpatialMapper.updateFromVision` and `ObstacleMemory.floorSeen`.
- `math.rs` (119): Numbers the way Java makes them, so that Rust and Kotlin agree to the last bit.
- `memory.rs` (969): Where something was seen standing on the floor, see `ObstacleMemory`; names and reasons are the same there.
- `picture.rs` (246): Corners, grain and small pictures.
- `places.rs` (95): What Kotlin calls to know a place again by its floor (`NativePlaces`), and to spread what was wrong over the way driven.
- `plan.rs` (450): Finds the way through the map, see `AStarGridPlanner`.
- `pose_graph.rs` (1458): 2D pose graph optimisation on SE(2) with node 0 fixed, robust loop rejection, and a block-sparse Cholesky solver ordered by greedy minimum degree.
- `split.rs` (383): Tells the floor from what stands on it, for all followed points of a picture at once:
- `track.rs` (226): Follows points from one picture to the next (Lucas-Kanade), see `LucasKanadeOpticalFlow` and `SmallImage.coarse`.
- `turns.rs` (1226): Turning on the spot in short steps (`TurnSteps`) and looking round for a way (`LookAround`).
- `ways.rs` (194): Tries out the directions of the next decimetres in the map, see `WayChooser`.

## Firmware (ESP32): `esp32_controller/firmware/`

**.**
- `config.cpp` (8): The compile-time sensor feature flags (ENABLE_ULTRASONIC / ENABLE_TOF / ENABLE_WHEEL_ENCODER) that used to live here were replaced in firmware 1.2 by runtime auto-dete...
- `config.h` (160): ============================================================================ ANDROPI — ESP32 ROVER CONTROLLER CONFIGURATION ===========================================...
- `firmware.ino` (5): AndroPi ESP32 rover firmware entry point Arduino CLI requires the primary sketch file to match the folder name ('firmware.ino').
- `rover_esp32_firmware.ino` (1018): ============================================================================ ANDROPI — ESP32 ROVER FIRMWARE PHYSICAL MOTOR CONTROL + FUTURE SENSOR-READY ARCHITECTURE =...
- `secrets.example.h` (6): Template:
**sensors**
- `sensor_hub.cpp` (469): Encoder verification state machine (encoders cannot be detected while the wheels are still):
- `sensor_hub.h` (63): ============================================================================ SENSOR HUB — runtime auto-detection + operator ON/OFF (protocol 1.2) =====================...

## Simulator (PC): `simulator/`

**public**
- `app.js` (586): 
- `eye.js` (322): How far the floor at the lower edge of the picture moves when the camera moves one metre.
- `index.html` (230): 
- `scene.js` (1247): 
- `textures.js` (871): Generates ONE non-repeating procedural stone/tile floor texture for the whole room (up to 2048 px).
**src**
- `belief.js` (207): 
- `cameraLink.js` (208): Lens ahead of the point the rover turns around.
- `conditions.js` (79): Real-world trouble the clean simulator leaves out.
- `firmware.js` (889): JavaScript port of the AndroPi ESP32 rover firmware behaviour (protocol 1.2).
- `main.js` (31): 
- `physics.js` (276): The rover from above, wheels included:
- `server.js` (515): Changes with every start:
- `simulator.js` (404): Another room; the rover starts anew in it.
- `world.js` (82): Four legs of 4 cm, `s` metres apart.

## Tools: `tools/`

**bench**
- `clearance.py` (31): clearance.py <runs...>, e.g.
- `curve.py` (32): 
- `depth_accuracy.py` (59): depth_accuracy.py <folder> <size> <every> <recordings...>:
- `depth_agree.py` (126): depth_agree.py:
- `shares.py` (16): 
**.**
- `code-map.mjs` (51): The first sentence of the first comment that says something, or the names declared in the file.
- `replay-flight.ps1` (28): Runs a recording from the phone again with the vision of this source code and opens a page about it.
