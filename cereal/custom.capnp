using Cxx = import "./include/c++.capnp";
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
	roadCategory @29 : Int32;
	roadCategoryValid @30 : Bool;
	roadCategoryMonoTimeNanos @31 : UInt64;
	# ATC road-speed-dependent preparation window (HUD icon visibility only).
	atcGuideStartDistanceM @32 : Float32;
	# Why ATC must not start a new lane change or turn for the published guidance item, 0 = none.
	# 1: the distance to the guidance point is not verified (odometer reset or jump, or no odometer this frame).
	atcHoldReason @33 : UInt8;
	# The current xTurnInfo/xDistToTurn come from the car's stock-navigation selected route
	# (ADASIS), not from an external navigation app. Distinguishes vNAVI ATC in logs and HUD.
	vehicleNaviAtcActive @34 : Bool;
	accelPreview @35 :List(AccelPreview);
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
	# Unverified signal observations: display-only in modes 0..2; mode 3 may
	# validate direct-source provenance for bounded assistance, never green authority.
	signalHud @15 :SignalHud;
	# Forward incidents (accident, construction, event, closure, disaster) on the guidance or
	# SafeGuiding path, from navigation_status.traffic_events. Display only, never a control input.
	trafficEvents @16 :TrafficEvents;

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
		# True only if this exact signal payload explicitly supplies its own distance_m.
		# Legacy packets default distanceM to zero; zero is NOT evidence of 0 meters.
		distanceValid @21 :Bool;
	}


	# Read-only, unverified Naver observations; no lane or departure permission.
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
		trafficPresent @7 :Bool;
		trafficSections @8 :List(TrafficSection);
		safeGuidanceAhead @9 :Bool;  # Explicit SafeGuiding preview; not destination guidance.
	}

	struct TrafficSection {
		startDistanceM @0 :Int32;
		lengthM @1 :Int32;
		congestionCode @2 :UInt8;  # 0 unknown, 1 good, 2 bad, 3 very_bad
	}

	struct NavigationStatus {
		meta @0 :ItemMeta;
		mode @1 :Text;
		guidanceActive @2 :Bool;
		offRoute @3 :Bool;
		routePresent @4 :Bool;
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

struct CustomReserved2 @0xf35cc4560bbf6ec2 {
}

struct CustomReserved3 @0xda96579883444c35 {
}

struct CustomReserved4 @0x80ae746ee2596b11 {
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

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}
