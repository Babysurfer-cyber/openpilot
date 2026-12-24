using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

# you can rename the struct, but don't change the identifier
struct CarrotMan @0x81c2f05a394cf4af {
	activeCarrot @0 : Int32;
	nRoadLimitSpeed @1 : Int32;
	remote @2 : Text;
	xSpdType @3 : Int32;
	xSpdLimit @4 : Int32;
	xSpdDist @5 : Int32;
	xSpdCountDown @6 : Int32;
	xTurnInfo @7 : Int32;
	xDistToTurn @8 : Int32;
	xTurnCountDown @9 : Int32;
	atcType @10 : Text;
	vTurnSpeed @11 : Int32;
	szPosRoadName @12 : Text;
	szTBTMainText @13 : Text;
	desiredSpeed @14 : Int32;
	desiredSource @15 : Text;
	carrotCmdIndex @16 : Int32;
	carrotCmd @17 : Text;
	carrotArg @18 : Text;
	xPosLat @19 : Float32;
	xPosLon @20 : Float32;
	xPosAngle @21 : Float32;
	xPosSpeed @22 : Float32;
	trafficState @23 : Int32;
	nGoPosDist @24 : Int32;
	nGoPosTime @25 : Int32;
	szSdiDescr @26 : Text;
	naviPaths @27 : Text;
	leftSec @28 : Int32;
	vehicleNaviActive @29 : Bool;
	vehicleNaviSpeed @30 : Int32;
	vehicleNaviSectionActive @31 : Bool;
	vehicleNaviAvailable @32 : Bool;
	positionFixMonoTime @33 : UInt64; # original fix receipt, never renewed by dead reckoning
	positionMonoTime @34 : UInt64; # time of the fused/predicted position
	positionSource @35 :Text;
	positionHeadingValid @36 :Bool;
	vehicleNaviCurveCurrentSpeed @37 : Float32; # distance-adjusted 0x094/0x4BA/0x098 curve candidate at current position, kph; 0 when unavailable
	vehicleNaviCurveIsRamp @38 : Bool; # true when the active curve candidate comes from a 0x098 branch ramp
	vehicleNaviJunctionType @39 : UInt8; # 0 none, 1 diverge/fork, 2 merge
	vehicleNaviJunctionSide @40 : UInt8; # 0 unknown, 1 left, 2 right
	vehicleNaviJunctionDistance @41 : Int32; # meters to junction (0 while inside taper zone)
	externalRouteActive @42 : Bool; # connected Carrot TBT/route owner; excludes Waze speed-only input
	vehicleNaviAtcActive @43 : Bool; # current ATC guidance comes from stock navigation
	# ms-xy fields, appended after carrot-wip ordinals.
	roadCategory @44 : Int32;
	roadCategoryValid @45 : Bool;
	roadCategoryMonoTimeNanos @46 : UInt64;
	atcGuideStartDistanceM @47 : Float32;
	atcHoldReason @48 : UInt8;
	accelPreview @49 :List(AccelPreview);
}

struct AccelPreview {
	source @0 :Text;
	distance @1 :Float32; # metres to desired speed point
	speedKph @2 :Float32;
	decel @3 :Float32; # positive m/s^2
}

struct CarrotNaviState @0xaedffd8f31e7b55d {
	schemaVersion @0 :UInt16;
	generation @1 :UInt64;
	sessionId @2 :Text;
	publishMonoTimeNanos @3 :UInt64;
	connected @4 :Bool;
	vehicle @5 :Vehicle;
	guidanceCurrent @6 :Guidance;
	guidanceNext @7 :Guidance;
	laneCurrent @8 :Lane;
	laneAhead @9 :List(Lane);
	speed @10 :Speed;
	trafficSignal @11 :TrafficSignal;
	crossroad @12 :Crossroad;
	route @13 :Route;
	navigationStatus @14 :NavigationStatus;

	struct ItemMeta {
		present @0 :Bool;
		sequence @1 :UInt64;
		sourceTimestampMillis @2 :UInt64;
		receivedMonoTimeNanos @3 :UInt64;
	}

	struct Vehicle {
		meta @0 :ItemMeta;
		latitude @1 :Float64;
		longitude @2 :Float64;
		headingDeg @3 :Float32;
		speedKph @4 :Float32;
		roadName @5 :Text;
		virtualGps @6 :Bool;
	}

	struct Guidance {
		meta @0 :ItemMeta;
		distanceM @1 :Int32;
		timeSec @2 :Int32;
		turnType @3 :Int32;
		roadName @4 :Text;
		mainText @5 :Text;
		nearDirection @6 :Text;
		midDirection @7 :Text;
		farDirection @8 :Text;
		pointValid @9 :Bool;
		latitude @10 :Float64;
		longitude @11 :Float64;
	}

	struct Lane {
		meta @0 :ItemMeta;
		count @1 :Int16;
		distanceM @2 :Int32;
		visible @3 :Bool;
		lanePlay @4 :Bool;
		currentLane @5 :Int16;
		turnCode @6 :Int32;
		turnInfo @7 :List(Int16);
		etcInfo @8 :List(Int16);
		available @9 :List(Int16);
		guideLineColor @10 :Int16;
		roadCategory @11 :Int16;
		voiceCode @12 :Int16;
		roadCategoryValid @13 :Bool; # explicit source field, not the default zero
	}

	struct Speed {
		meta @0 :ItemMeta;
		currentKph @1 :Float32;
		roadLimitValid @2 :Bool;
		roadLimitKph @3 :Int16;
		sdiPresent @4 :Bool;
		sdiType @5 :Int32;
		sdiDistanceM @6 :Int32;
		sdiSpeedLimitKph @7 :Int16;
		sectionPresent @8 :Bool;
		sectionActive @9 :Bool;
		sectionSpeedLimitKph @10 :Int16;
		sectionAverageKph @11 :Float32;
		sectionOverallAverageKph @12 :Float32;
		sectionRemainingDistanceM @13 :Float32;
		sectionRemainingTimeSec @14 :Int32;
		sectionProgress @15 :Float32;
		sectionSuspended @16 :Bool;
		sectionOffRoute @17 :Bool;
		sdiSectionType @18 :Int32;
		sdiBlockType @19 :Int32;
		sdiBlockSpeedKph @20 :Int16;
		sdiBlockDistanceM @21 :Int32;
		secondarySdiPresent @22 :Bool;
		secondarySdiType @23 :Int32;
		secondarySdiDistanceM @24 :Int32;
		secondarySdiSpeedLimitKph @25 :Int16;
		secondarySdiSectionType @26 :Int32;
		secondarySdiBlockType @27 :Int32;
		secondarySdiBlockSpeedKph @28 :Int16;
		secondarySdiBlockDistanceM @29 :Int32;
	}

	struct TrafficSignal {
		meta @0 :ItemMeta;
		visible @1 :Bool;
		distanceM @2 :Int32;
		source @3 :Text;
		redValid @4 :Bool;
		redOn @5 :Bool;
		redRemainSec @6 :Int16;
		leftValid @7 :Bool;
		leftOn @8 :Bool;
		leftRemainSec @9 :Int16;
		greenValid @10 :Bool;
		greenOn @11 :Bool;
		greenRemainSec @12 :Int16;
		rightValid @13 :Bool;
		rightOn @14 :Bool;
		rightRemainSec @15 :Int16;
		uturnValid @16 :Bool;
		uturnOn @17 :Bool;
		uturnRemainSec @18 :Int16;
		uiCounterValid @19 :Bool;
		uiCounterRemainSec @20 :Int16;
		# ms-xy fields, appended after carrot-wip ordinals.
		distanceValid @21 :Bool;
	}

	struct Crossroad {
		meta @0 :ItemMeta;
		visible @1 :Bool;
		distanceM @2 :Int32;
		imageCode @3 :Int32;
		imageUrl @4 :Text;
	}

	struct Coordinate {
		latitude @0 :Float64;
		longitude @1 :Float64;
	}

	struct Route {
		meta @0 :ItemMeta;
		remainingDistanceM @1 :Int32;
		remainingTimeSec @2 :Int32;
		movedDistanceM @3 :Int32;
		movedTimeSec @4 :Int32;
		totalDistanceM @5 :Int32;
		polyline @6 :List(Coordinate);
		# ms-xy fields, appended after carrot-wip ordinals.
		trafficPresent @7 :Bool;
		trafficSections @8 :List(TrafficSection);
		safeGuidanceAhead @9 :Bool;  # Explicit SafeGuiding preview; not destination guidance.
	}

	struct NavigationStatus {
		meta @0 :ItemMeta;
		mode @1 :Text;
		guidanceActive @2 :Bool;
		offRoute @3 :Bool;
		routePresent @4 :Bool;
	}
	# ms-xy fields, appended after carrot-wip ordinals.
	signalHud @15 :SignalHud;
	trafficEvents @16 :TrafficEvents;

	struct SignalHud {
		meta @0 :ItemMeta;
		directionMatchVerified @1 :Bool;
		candidates @2 :List(Candidate);

		struct Candidate {
			direction @0 :Text;
			state @1 :Text;
			remainingValid @2 :Bool;
			remainingSec @3 :Int16;
			groupIndex @4 :Int16; # junction grouping, not verified lane assignment
			signalIndex @5 :Int16;
		}
	}

	struct TrafficSection {
		startDistanceM @0 :Int32;
		lengthM @1 :Int32;
		congestionCode @2 :UInt8;  # 0 unknown, 1 good, 2 bad, 3 very_bad
	}

	struct TrafficEvents {
		meta @0 :ItemMeta;        # the navigation_status record that carried the list
		received @1 :Bool;        # the record had traffic_events (an APK with the collector)
		valid @2 :Bool;           # checked against the current path; events may still be empty
		transient @3 :Bool;       # invalid for a short position/path glitch: a HUD may hold <= 2 s
		reason @4 :Text;          # "ok", or why the list is not valid
		path @5 :Text;            # "route" (destination guidance), "safe" (SafeGuiding) or ""
		source @6 :Text;
		collector @7 :Text;
		events @8 :List(TrafficEvent);  # ahead on the path, nearest first, unique ids, at most 10
		onPathTotal @9 :Int16;    # Naver's events attached to the path
		aheadTotal @10 :Int16;
		passedCount @11 :Int16;
		unverifiedCount @12 :Int16;  # no update time from Naver: not shown, as in Naver's guidance
		expiredCount @13 :Int16;
		offPathCount @14 :Int16;
	}

	struct TrafficEvent {
		eventId @0 :Int64;
		category @1 :UInt8;       # 0 none, 1 accident, 2 construction, 3 event, 4 closure, 5 disaster, 6 other
		eventCode @2 :Int16;      # Naver EventCode
		eventSubCode @3 :Int16;   # Naver EventSubCode
		restricted @4 :Bool;      # Naver Restriction.RESTRICT
		grade @5 :Int8;           # Naver AccidentGrade: -1 undefined, 0 disaster, 1..4
		distanceM @6 :Int32;      # along the path from the vehicle when the record was sent
		latitude @7 :Float64;
		longitude @8 :Float64;
		sectionLengthM @9 :Int32;       # 0: not provided
		updateTimeMillis @10 :UInt64;   # epoch ms; 0: not provided
		startTimeMillis @11 :UInt64;    # 0: not provided
		endTimeMillis @12 :UInt64;      # 0: not provided
		eventCodeName @13 :Text;
		eventSubCodeName @14 :Text;
		roadName @15 :Text;
		title @16 :Text;
		description @17 :Text;
	}
}

struct CarrotNaviMedia @0xf35cc4560bbf6ec2 {
	schemaVersion @0 :UInt16;
	sessionId @1 :Text;
	kind @2 :Text;
	name @3 :Text;
	sequence @4 :UInt64;
	sourceTimestampMillis @5 :UInt64;
	receivedMonoTimeNanos @6 :UInt64;
	present @7 :Bool;
	messageType @8 :UInt8;
	formatOrReason @9 :UInt8;
	flags @10 :UInt16;
	width @11 :UInt16;
	height @12 :UInt16;
	reason @13 :Text;
	payload @14 :Data;
}

# ms-xy1.0: sunnypilot model manager state (sunnypilot custom.capnp ModelManagerSP), published by
# sunnypilot/models/manager.py for the model selector. Kept on the reserved slot 3 id.
struct ModelManagerSP @0xda96579883444c35 {
  activeBundle @0 :ModelBundle;
  selectedBundle @1 :ModelBundle;
  availableBundles @2 :List(ModelBundle);

  struct DownloadUri {
    uri @0 :Text;
    sha256 @1 :Text;
  }

  enum DownloadStatus {
    notDownloading @0;
    downloading @1;
    downloaded @2;
    cached @3;
    failed @4;
    verifying @5;
  }

  struct DownloadProgress {
    status @0 :DownloadStatus;
    progress @1 :Float32;
    eta @2 :UInt32;
    speed @3 :Float32;
    canceling @4 :Bool;
    resuming @5 :Bool;
  }

  struct Chunk {
    fileName @0 :Text;
    sha256 @1 :Text;
  }

  struct Artifact {
    fileName @0 :Text;
    downloadUri @1 :DownloadUri;
    downloadProgress @2 :DownloadProgress;
    chunks @3 :List(Chunk);
  }

  struct Model {
    type @0 :Type;
    artifact @1 :Artifact;  # Main artifact
    metadata @2 :Artifact;  # Metadata artifact

    enum Type {
      supercombo @0;
      navigation @1;
      vision @2;
      policy @3;
      offPolicy @4;
      onPolicy @5;
      chunked @6;
    }
  }

  enum Runner {
    snpe @0;
    tinygrad @1;
    stock @2;
  }

  struct Override {
    key @0 :Text;
    value @1 :Text;
  }

  struct ModelBundle {
    index @0 :UInt32;
    internalName @1 :Text;
    displayName @2 :Text;
    models @3 :List(Model);
    status @4 :DownloadStatus;
    generation @5 :UInt32;
    environment @6 :Text;
    runner @7 :Runner;
    is20hz @8 :Bool;
    ref @9 :Text;
    minimumSelectorVersion @10 :UInt32;
    overrides @11 :List(Override);
  }
}

# ms-xy1.0: Scarab next to another steering model, for its deceleration request only (ScarabDecel), published by
# selfdrive/modeld/scarabd.py. Kept on the reserved slot 4 id.
struct ScarabDecel @0x80ae746ee2596b11 {
  frameId @0 :UInt32;       # the road camera frame of this answer; 0 while there is none
  timestampEof @1 :UInt64;
  state @2 :State;
  desiredAcceleration @3 :Float32;  # m/s^2, smoothed like modelV2.action
  shouldStop @4 :Bool;
  leadProb @5 :Float32;             # Scarab's nearest lead, to compare with modelV2.leadsV3[0]
  leadDistance @6 :Float32;         # m

  # Timing, to judge whether Scarab fits next to the steering model
  pieceTimes @7 :List(Float32);     # ms per piece of the last pass
  longestSlot @8 :Float32;          # ms, the longest camera frame share of the last pass
  modelTime @9 :Float32;            # ms, mean execution time of the steering model
  lateFrames @10 :UInt32;           # steering model answers that came too late, last 10 s
  pauses @11 :UInt32;               # times Scarab gave way in this drive
  skippedSlots @12 :UInt32;         # shares moved to the next frame because modelV2 came too close to it
  loadTime @13 :Float32;            # ms, copying the camera pictures to the GPU while the steering model runs

  enum State {
    starting @0;     # loading, or the first seconds of history
    running @1;
    noRoom @2;       # the steering model leaves too little GPU time
    paused @3;       # the steering model ran late or the device is hot; tried again later
    stopped @4;      # ran late again and again: off until the next drive
    unavailable @5;  # not prepared at boot, or an error
  }
}

struct CustomReserved5 @0xa5cd762cd951a455 {
}

struct CustomReserved6 @0xf98d843bfd7004a3 {
}

struct CustomReserved7 @0xb86e6369214c01c8 {
}

struct CustomReserved8 @0xf416ec09499d9d19 {
}

struct CustomReserved9 @0xa1680744031fdb2d {
}

struct CustomReserved10 @0xcb9fd56c7057593a {
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

# BLE ELM327 OBD dongle (selfdrive/carrot/obd/obdd.py, dongle picked on the Carrot Web Bluetooth page). Display/logging only, never read by controls.
struct ObdTire {
  pressurePsi @0 :Float32;
  temperatureC @1 :Float32;
}

# One ELM327 response payload after the 62 xx xx echo, so old logs can be re-decoded when an offset is corrected.
struct ObdRaw {
  ecu @0 :UInt16;       # request header, e.g. 0x7A0
  did @1 :UInt16;       # UDS 0x22 data identifier, e.g. 0xC00B; 0xF400 | pid = OBD Mode 01 PID from 0x7E0 (non-EV cars)
  data @2 :Data;
  monoTime @3 :UInt64;  # monotonic ns when the response arrived
}

struct ObdData @0xa4f1eb3323f5f582 {
  state @0 :Text;            # off | waiting (car not identified yet) | radio | searching | connecting | polling | error:<why>
  connected @1 :Bool;
  tires @2 :List(ObdTire);   # FL, FR, RL, RR; empty until the first read
  tiresMonoTime @3 :UInt64;  # monotonic ns of the last good 7A0 22C00B
  # Unknown or unread values are NaN and lists are empty (cellVoltageMaxNo/MinNo: 0, cells count from 1).
  socBms @4 :Float32;
  socDisplay @5 :Float32;
  soh @6 :Float32;
  packVoltage @7 :Float32;   # V
  packCurrent @8 :Float32;   # A, + discharge
  packPower @9 :Float32;     # kW
  battTempMax @10 :Float32;
  battTempMin @11 :Float32;
  battHeaterTemp @12 :Float32;
  moduleTemps @13 :List(Float32);
  availChargePower @14 :Float32;     # kW
  availDischargePower @15 :Float32;  # kW
  cellVoltageMax @16 :Float32;
  cellVoltageMaxNo @17 :UInt8;
  cellVoltageMin @18 :Float32;
  cellVoltageMinNo @19 :UInt8;
  cellVoltages @20 :List(Float32);
  cumEnergyCharged @21 :Float32;     # kWh
  cumEnergyDischarged @22 :Float32;  # kWh
  cumChargeAh @23 :Float32;
  cumDischargeAh @24 :Float32;
  operatingHours @25 :Float32;
  isolationKohm @26 :Float32;
  auxBatteryVoltage @27 :Float32;
  motorRpmFront @28 :Float32;
  motorRpmRear @29 :Float32;
  motorTorque @30 :Float32;          # Nm
  dcLinkVoltage @31 :Float32;
  inverterCapVoltage @32 :Float32;
  mcuTemp @33 :Float32;
  remainingEnergy @34 :Float32;      # kWh
  indoorTemp @35 :Float32;
  outdoorTemp @36 :Float32;
  requestedChargeCurrent @37 :Float32;
  raw @38 :List(ObdRaw);     # every response received since the previous message
  # 7E4 220135/220136 per-module figure in %, as the owner's logger (det_m01..32): 100.0 = new, lower = more worn.
  moduleDeterioration @39 :List(Float32);  # modules 1..32 (6 cells each); NaN for a half not read
  deteriorationMax @40 :Float32;           # highest module % (least worn)
  deteriorationMaxCellNo @41 :UInt8;       # 220105 byte 30 (Torque "Minimum Deterioration Cell No"); 0 unknown
  deteriorationMin @42 :Float32;           # lowest module % (most worn)
  deteriorationMinCellNo @43 :UInt8;       # 220105 byte 27 (Torque "Maximum Deterioration Cell No"); 0 unknown
  # Read set by car (obdd profile_of, from CarParams): "ev" = Hyundai/Kia EV (fields above), "ice" = every other car
  # (SAE J1979 Mode 01 from 0x7E0 below, plus tires/indoor/outdoor); "" before the first connect.
  profile @44 :Text;
  engineRpm @45 :Float32;             # rpm
  coolantTemp @46 :Float32;           # degC
  engineLoad @47 :Float32;            # % (calculated load)
  intakeAirTemp @48 :Float32;         # degC
  fuelLevel @49 :Float32;             # %
  controlModuleVoltage @50 :Float32;  # V
  ambientAirTemp @51 :Float32;        # degC
}
