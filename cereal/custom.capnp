using Cxx = import "./include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct ModularAssistiveDrivingSystem {
  state @0 :ModularAssistiveDrivingSystemState;
  enabled @1 :Bool;
  active @2 :Bool;
  available @3 :Bool;

  enum ModularAssistiveDrivingSystemState {
    disabled @0;
    paused @1;
    enabled @2;
    softDisabling @3;
    overriding @4;
  }
}

struct IntelligentCruiseButtonManagement {
  state @0 :IntelligentCruiseButtonManagementState;
  sendButton @1 :SendButtonState;
  vTarget @2 :Float32;

  enum IntelligentCruiseButtonManagementState {
    inactive @0;      # No button press or default state
    preActive @1;     # Pre-active state before transitioning to increasing or decreasing
    increasing @2;    # Increasing speed
    decreasing @3;    # Decreasing speed
    holding @4;       # Holding steady speed
  }

  enum SendButtonState {
    none @0;
    increase @1;
    decrease @2;
  }
}

# Same struct as Log.RadarState.LeadData
struct LeadData {
  dRel @0 :Float32;
  yRel @1 :Float32;
  vRel @2 :Float32;
  aRel @3 :Float32;
  vLead @4 :Float32;
  dPath @6 :Float32;
  vLat @7 :Float32;
  vLeadK @8 :Float32;
  aLeadK @9 :Float32;
  fcw @10 :Bool;
  status @11 :Bool;
  aLeadTau @12 :Float32;
  modelProb @13 :Float32;
  radar @14 :Bool;
  radarTrackId @15 :Int32 = -1;

  aLeadDEPRECATED @5 :Float32;
}

struct SelfdriveStateSP @0x81c2f05a394cf4af {
  mads @0 :ModularAssistiveDrivingSystem;
  intelligentCruiseButtonManagement @1 :IntelligentCruiseButtonManagement;
  buttonsPressed @2 :UInt16;
  buttonsReleaseToggle @3 :UInt16;

  enum AudibleAlert {
    none @0;

    engage @1;
    disengage @2;
    refuse @3;

    warningSoft @4;
    warningImmediate @5;

    prompt @6;
    promptRepeat @7;
    promptDistracted @8;

    # unused, these are reserved for upstream events so we don't collide
    reserved9 @9;
    reserved10 @10;
    reserved11 @11;
    reserved12 @12;
    reserved13 @13;
    reserved14 @14;
    reserved15 @15;
    reserved16 @16;
    reserved17 @17;
    reserved18 @18;
    reserved19 @19;
    reserved20 @20;
    reserved21 @21;
    reserved22 @22;
    reserved23 @23;
    reserved24 @24;
    reserved25 @25;
    reserved26 @26;
    reserved27 @27;
    reserved28 @28;
    reserved29 @29;
    reserved30 @30;

    promptSingleLow @31;
    promptSingleHigh @32;
  }
}

struct ModelManagerSP @0xaedffd8f31e7b55d {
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
  }

  struct DownloadProgress {
    status @0 :DownloadStatus;
    progress @1 :Float32;
    eta @2 :UInt32;
  }

  struct Artifact {
    fileName @0 :Text;
    downloadUri @1 :DownloadUri;
    downloadProgress @2 :DownloadProgress;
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

struct LongitudinalPlanSP @0xf35cc4560bbf6ec2 {
  dec @0 :DynamicExperimentalControl;
  longitudinalPlanSource @1 :LongitudinalPlanSource;
  smartCruiseControl @2 :SmartCruiseControl;
  speedLimit @3 :SpeedLimit;
  vTarget @4 :Float32;
  aTarget @5 :Float32;
  events @6 :List(OnroadEventSP.Event);
  e2eAlerts @7 :E2eAlerts;
  ramShadow @8 :RamShadowLog;  # Ram 1500 passive longitudinal shadow (log only, never actuated)

  struct DynamicExperimentalControl {
    state @0 :DynamicExperimentalControlState;
    enabled @1 :Bool;
    active @2 :Bool;

    enum DynamicExperimentalControlState {
      acc @0;
      blended @1;
    }
  }

  struct SmartCruiseControl {
    vision @0 :Vision;
    map @1 :Map;

    struct Vision {
      state @0 :VisionState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      currentLateralAccel @3 :Float32;
      maxPredictedLateralAccel @4 :Float32;
      enabled @5 :Bool;
      active @6 :Bool;
    }

    struct Map {
      state @0 :MapState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      enabled @3 :Bool;
      active @4 :Bool;
    }

    enum VisionState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on vision range.
      entering @2; # A substantial turn is predicted ahead, adapting speed to turn comfort levels.
      turning @3; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      leaving @4; # Road ahead straightens. Start to allow positive acceleration.
      overriding @5; # System overriding with manual control.
    }

    enum MapState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on map range.
      turning @2; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      overriding @3; # System overriding with manual control.
    }
  }

  struct SpeedLimit {
    resolver @0 :Resolver;
    assist @1 :Assist;

    struct Resolver {
      speedLimit @0 :Float32;
      distToSpeedLimit @1 :Float32;
      source @2 :Source;
      speedLimitOffset @3 :Float32;
      speedLimitLast @4 :Float32;
      speedLimitFinal @5 :Float32;
      speedLimitFinalLast @6 :Float32;
      speedLimitValid @7 :Bool;
      speedLimitLastValid @8 :Bool;
    }

    struct Assist {
      state @0 :AssistState;
      enabled @1 :Bool;
      active @2 :Bool;
      vTarget @3 :Float32;
      aTarget @4 :Float32;
    }

    enum Source {
      none @0;
      car @1;
      map @2;
    }

    enum AssistState {
      disabled @0;
      inactive @1; # No speed limit set or not enabled by parameter.
      preActive @2;
      pending @3; # Awaiting new speed limit.
      adapting @4; # Reducing speed to match new speed limit.
      active @5; # Cruising at speed limit.
    }
  }

  enum LongitudinalPlanSource {
    cruise @0;
    sccVision @1;
    sccMap @2;
    speedLimitAssist @3;
  }

  struct E2eAlerts {
    greenLightAlert @0 :Bool;
    leadDepartAlert @1 :Bool;
  }
}

struct OnroadEventSP @0xda96579883444c35 {
  events @0 :List(Event);

  struct Event {
    name @0 :EventName;

    # event types
    enable @1 :Bool;
    noEntry @2 :Bool;
    warning @3 :Bool;   # alerts presented only when  enabled or soft disabling
    userDisable @4 :Bool;
    softDisable @5 :Bool;
    immediateDisable @6 :Bool;
    preEnable @7 :Bool;
    permanent @8 :Bool; # alerts presented regardless of openpilot state
    overrideLateral @10 :Bool;
    overrideLongitudinal @9 :Bool;
  }

  enum EventName {
    lkasEnable @0;
    lkasDisable @1;
    manualSteeringRequired @2;
    manualLongitudinalRequired @3;
    silentLkasEnable @4;
    silentLkasDisable @5;
    silentBrakeHold @6;
    silentWrongGear @7;
    silentReverseGear @8;
    silentDoorOpen @9;
    silentSeatbeltNotLatched @10;
    silentParkBrake @11;
    controlsMismatchLateral @12;
    hyundaiRadarTracksConfirmed @13;
    experimentalModeSwitched @14;
    wrongCarModeAlertOnly @15;
    pedalPressedAlertOnly @16;
    laneTurnLeft @17;
    laneTurnRight @18;
    speedLimitPreActive @19;
    speedLimitActive @20;
    speedLimitChanged @21;
    speedLimitPending @22;
    e2eChime @23;
    ramLiveCapOff @24;   # Ram live traffic cap stopped with the set speed possibly below the driver's (permanent type)
  }
}

struct CarParamsSP @0x80ae746ee2596b11 {
  flags @0 :UInt32;        # flags for car specific quirks in sunnypilot
  safetyParam @1 : Int16;  # flags for sunnypilot's custom safety flags
  pcmCruiseSpeed @3 :Bool;
  intelligentCruiseButtonManagementAvailable @4 :Bool;
  enableGasInterceptor @5 :Bool;

  neuralNetworkLateralControl @2 :NeuralNetworkLateralControl;

  struct NeuralNetworkLateralControl {
    model @0 :Model;
    fuzzyFingerprint @1 :Bool;

    struct Model {
      path @0 :Text;
      name @1 :Text;
    }
  }
}

struct CarControlSP @0xa5cd762cd951a455 {
  mads @0 :ModularAssistiveDrivingSystem;
  params @1 :List(Param);
  leadOne @2 :LeadData;
  leadTwo @3 :LeadData;
  intelligentCruiseButtonManagement @4 :IntelligentCruiseButtonManagement;

  struct Param {
    key @0 :Text;
    type @2 :ParamType;
    value @3 :Data;

    valueDEPRECATED @1 :Text; # The data type change may cause issues with backwards compatibility.
  }

  enum ParamType {
    string @0;
    bool @1;
    int @2;
    float @3;
    time @4;
    json @5;
    bytes @6;
  }
}

struct BackupManagerSP @0xf98d843bfd7004a3 {
  backupStatus @0 :Status;
  restoreStatus @1 :Status;
  backupProgress @2 :Float32;
  restoreProgress @3 :Float32;
  lastError @4 :Text;
  currentBackup @5 :BackupInfo;
  backupHistory @6 :List(BackupInfo);

  enum Status {
    idle @0;
    inProgress @1;
    completed @2;
    failed @3;
  }

  struct Version {
    major @0 :UInt16;
    minor @1 :UInt16;
    patch @2 :UInt16;
    build @3 :UInt16;
    branch @4 :Text;
  }

  struct MetadataEntry {
    key @0 :Text;
    value @1 :Text;
    tags @2 :List(Text);
  }

  struct BackupInfo {
    deviceId @0 :Text;
    version @1 :UInt32;
    config @2 :Text;
    isEncrypted @3 :Bool;
    createdAt @4 :Text;  # ISO timestamp
    updatedAt @5 :Text;  # ISO timestamp
    sunnypilotVersion @6 :Version;
    backupMetadata @7 :List(MetadataEntry);
  }
}

struct CarStateSP @0xb86e6369214c01c8 {
  speedLimit @0 :Float32;
  ramLiveCapBridge @1 :RamLiveCapBridge;   # written by card only when the live cap bridge was armed at start; one step old

  # State of the Ram live traffic cap tap bridge in card (docs/live_cap_design.md sections 7 and 15). Log only.
  struct RamLiveCapBridge {
    armed @0 :Bool;
    armWord @1 :UInt8;              # 0 none, 1 test, 2 once, 3 keep
    alive @2 :Bool;                 # false after an exception in either half: the hook is skipped for the drive
    rMph @3 :Int16;                 # R, the bridge's own reference; 0 while unknown
    dashMph @4 :Int16;
    sessionId @5 :UInt32;           # last session and sequence number acted on
    seqActed @6 :UInt32;
    tapId @7 :UInt32;               # own taps started
    tapDir @8 :Int8;                # direction of the open tap, 0 when none
    tapSteps @9 :UInt8;             # steps of the open tap in which the level was raised (first half's count)
    gateFrames @10 :UInt8;          # frames of the current tap the frame gate let through (second half's count)
    framesTotal @11 :UInt32;        # accel and decel frames let through
    removedFrames @12 :UInt16;      # frames the gate removed
    refusals @13 :UInt16;           # requests refused, counted apart from the controller's missed taps
    refusalMask @14 :UInt32;        # one bit per row of section 7.1 that has refused (live_bridge.BR_ROW_*)
    lastRefusal @15 :UInt8;         # row of the last refusal
    timingEnded @16 :UInt16;        # taps ended by timing
    seqFaults @17 :UInt16;
    unknownChanges @18 :UInt16;
    stopped @19 :Bool;              # stopped for this engagement by an unknown dash change
    latchCause @20 :UInt8;          # live_bridge.BL_*, 0 while not latched
    gateLatchCause @21 :UInt8;      # live_frame_gate.GATE_*
    stepGapMaxMs @22 :UInt16;       # longest gap between two card steps seen by the bridge
  }
}

struct LiveMapDataSP @0xf416ec09499d9d19 {
  speedLimitValid @0 :Bool;
  speedLimit @1 :Float32;
  speedLimitAheadValid @2 :Bool;
  speedLimitAhead @3 :Float32;
  speedLimitAheadDistance @4 :Float32;
  roadName @5 :Text;
}

struct ModelDataV2SP @0xa1680744031fdb2d {
  laneTurnDirection @0 :TurnDirection;

  enum TurnDirection {
    none @0;
    turnLeft @1;
    turnRight @2;
  }
}

# Ram 1500 passive longitudinal shadow log.
# Written by plannerd once per cycle (20 Hz) into longitudinalPlanSP.ramShadow so the
# prebuilt loggerd records it (rlog 20 Hz, qlog decimated 10x). Nothing reads it on device.
# Speeds are m/s unless the name ends in Mph (whole display units: mph, or km/h when IsMetric).
struct RamShadowLog {
  # bookkeeping
  enabled @0 :Bool;                 # platform gate and param both true
  frame @1 :UInt32;                 # planner frame counter
  monoTime @2 :UInt64;              # time.monotonic_ns() at compute
  computeTimeUs @3 :UInt16;         # wall time of the shadow update, saturates at 65535
  errorCount @4 :UInt32;            # exceptions caught in the shadow since start
  lastError @5 :Text;               # "ExcType: msg", truncated; empty if none
  isMetric @6 :Bool;

  # ego and driver
  vEgo @7 :Float32;
  aEgo @8 :Float32;
  standstill @9 :Bool;
  gear @10 :UInt8;                  # car.CarState.GearShifter raw value
  gasPressed @11 :Bool;
  brakePressed @12 :Bool;
  cruiseEnabled @13 :Bool;
  cruiseAvailable @14 :Bool;
  vCluster @15 :Float32;            # carState.cruiseState.speedCluster (dash set speed)
  vDriver @16 :Float32;             # carState.vCruise (equals the cluster with ICBM off)
  buttonsPressedMask @17 :UInt16;   # selfdriveStateSP.buttonsPressed, bit = ButtonEvent.Type raw
  buttonsReleasedMask @18 :UInt16;  # releases since last cycle (XOR of buttonsReleaseToggle)
  buttonsEventMask @19 :UInt16;     # types present in the sampled carState.buttonEvents
  accelHeldMs @20 :UInt16;          # current hold duration, 50 ms resolution
  decelHeldMs @21 :UInt16;
  lastReleasedHoldMs @22 :UInt16;   # duration of the most recent completed cruise-button press
  clusterChanged @23 :Bool;
  clusterDeltaMph @24 :Int16;

  # leads (radarState, vision-only on Ram)
  leadOne @25 :LeadSnapshot;
  leadTwo @26 :LeadSnapshot;
  # modelV2.leadsV3[0]
  modelLeadProb @27 :Float32;
  modelLeadX0 @28 :Float32;
  modelLeadV0 @29 :Float32;
  modelLeadA0 @30 :Float32;
  modelLeadXStd0 @31 :Float32;
  modelLeadVStd0 @32 :Float32;
  modelLeadX2 @33 :Float32;         # t = 2 s horizon
  modelLeadV2 @34 :Float32;
  modelLeadV4 @35 :Float32;         # t = 4 s horizon

  # trajectories, sampled
  modelVel @36 :List(Float32);      # modelV2.velocity.x at t ~ 0, 1, 2, 4, 6 s
  planSpeeds @37 :List(Float32);    # longitudinalPlan speeds at ~0, 0.5, 1, 2, 2.5 s (not actuated on Ram)
  planATarget @38 :Float32;
  planSource @39 :UInt8;            # log.LongitudinalPlan.LongitudinalPlanSource raw
  planHasLead @40 :Bool;            # equals leadOne.present: upstream sets longitudinalPlan.hasLead from radarState.leadOne.status

  # sunnypilot targets and states this cycle
  slaState @41 :LongitudinalPlanSP.SpeedLimit.AssistState;
  slaEnabled @42 :Bool;
  slaVTarget @43 :Float32;
  sccVisionState @44 :LongitudinalPlanSP.SmartCruiseControl.VisionState;
  sccVisionVTarget @45 :Float32;
  sccVisionCurLatAcc @46 :Float32;
  sccVisionMaxPredLatAcc @47 :Float32;
  sccMapState @48 :LongitudinalPlanSP.SmartCruiseControl.MapState;
  sccMapVTarget @49 :Float32;
  lpSource @50 :LongitudinalPlanSP.LongitudinalPlanSource;
  lpVTarget @51 :Float32;
  icbmState @52 :IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState;
  icbmSendButton @53 :IntelligentCruiseButtonManagement.SendButtonState;
  icbmVTarget @54 :Float32;
  icbmAvailable @55 :Bool;          # CP_SP.pcmCruiseSpeed is false

  # derived inputs the policy used
  leadValid @56 :Bool;
  vFlow @57 :Float32;
  vLeadFilt @58 :Float32;
  closing @59 :Float32;             # positive when the gap is shrinking
  timeGap @60 :Float32;
  vLeadPred2 @61 :Float32;

  # intended outputs (never sent)
  state @62 :State;
  reason @63 :Reason;
  vDriverTarget @64 :Float32;
  vShadowTarget @65 :Float32;
  shadowTargetMph @66 :Int16;
  vVirtual @67 :Float32;            # virtual dash = cluster + virtualOffset
  virtualMph @68 :Int16;
  virtualOffsetMph @69 :Int16;
  deltaTapsNow @70 :Int16;          # round(target) - round(cluster)
  plannedTaps @71 :Int16;           # round(target) - virtual, including in-flight taps
  intendedPress @72 :Press;
  pressActive @73 :Bool;
  tapsInFlight @74 :UInt8;
  timeSinceLastPress @75 :Float32;
  timeSinceLastRelease @76 :Float32;
  tapsLastSecond @77 :UInt8;

  # flags
  floorBlocked @78 :Bool;
  hysteresisSuppressed @79 :Bool;
  rateLimited @80 :Bool;
  wouldConflictSla @81 :Bool;
  wouldConflictScc @82 :Bool;
  yieldToLowerSource @83 :Bool;
  driverOverrideActive @84 :Bool;
  leadFar @85 :Bool;
  leadLowProb @86 :Bool;
  timeGapForcedRelease @87 :Bool;   # a virtual press was cut short because planner cycles were far apart
  inputsClamped @88 :UInt8;         # inputs replaced or range-clamped this cycle (NaN, inf, implausible). v0.1 and v0.2 logs
                                    # read 3 too many: the three "no opinion" SLA/SCC targets were counted (fixed in v0.3)
  triggerHeldS @89 :Float32;        # v0.2: longest accumulated presence of a raw coast condition this cycle
  closingThreshold @90 :Float32;    # v0.2: m/s, the closing threshold in force this cycle
  rawTrigger @91 :Reason;           # v0.2: first raw coast condition present this cycle (before persistence and pauses)

  # ---- v0.3 logging additions (append-only; every field reads 0 / none / false on a v0.1 or v0.2 log)
  # version
  logicVersion @92 :UInt16;         # 0 = v0.1 or v0.2 (tell apart by initData.gitBranch); 30 = v0.3 before its review (never driven), 31 = v0.3;
                                    # 38, 39 = v0.4 in the making (never driven), 40 = v0.4; 47, 48, 49 = v0.5 in the making (never driven), 50 = v0.5
  constantsCrc @93 :UInt32;         # zlib.crc32 of the sorted "NAME=repr(value)" lines of the numeric constants, computed once

  # episodes (an episode is one stay in trafficCap, earlyCoast or restore)
  episodeId @94 :UInt16;            # increments on every entry to an active state; 0 before the first; wraps
  episodeAgeS @95 :Float32;         # seconds since that entry (row time minus this is the episode start); 0 outside an episode
  episodeEntryReason @96 :Reason;   # reason at entry, latched (reason itself changes during a coast)
  episodePrevState @97 :State;      # policy state the episode was entered from, latched
  lastExitCause @98 :ExitCause;     # why the most recent episode ended, latched until the next exit. From v0.4 a brake press on the
                                    # exit cycle, or within 0.5 s after an exit logged as cruiseOff or cancel, makes it driverBrake
  lastExitState @99 :State;         # which state that was

  # values the decision used
  vLeadCap @100 :Float32;           # lead speed through CAP_LEAD_FILTER_TAU_S; cap enter/exit tests, and the cap target from v0.3
  vTargetWanted @101 :Float32;      # target the active state's rule asked for this cycle, before hysteresis, dwell and reversal hold
  leadDecelThreshold @102 :Float32; # m/s2, positive; the lead-decel threshold in force (graded by time gap from v0.3)
  rawConditions @103 :UInt8;        # bit0 lead decel, bit1 closing, bit2 predicted drop, bit3 range collapse; before persistence.
                                    # v0.4 adds two candidate triggers that are LOGGED ONLY and start nothing: bit4 lead speed drop
                                    # (filtered lead speed 2.0 m/s under its highest value of the last 1.5 s, same lead, time gap
                                    # at most 1.5 s), bit5 tight gap (time gap at most 0.9 s with closing at least 1.5 m/s).
                                    # rawTrigger and triggerHeldS only ever name bits 0 to 3.
                                    # v0.5, log only: bit6 the range-collapse condition was present and the blinker rule held it
                                    # back (blinker on, or off for less than CUTIN_BLINKER_HOLD_S); bit3 is clear on such a row;
                                    # bit7 no cap is running, the cap start test passes (capGateMask bits 0 to 2 and 4 clear,
                                    # capEntryHeldS at CAP_ENTER_PERSIST_S) and the blinker is recent (on, or off for less than
                                    # CAP_BLINKER_HOLD_S). Set on every engaged row where that holds, also through a driver pause,
                                    # a coast or under the minimum speed, where no cap could start anyway. "Only the blinker rule
                                    # kept a cap out" is bit7 on a row with state idle and reason leadNotSlower, or state restore:
                                    # read it on those rows only. It belongs with capGateMask, which has no free bit
  coastGateMask @104 :UInt16;       # which coast tests failed or held the policy this cycle, see bits below
  capGateMask @105 :UInt8;          # what kept the cap out, or limits its target, see bits below
  moveBlockMask @106 :UInt16;       # why the target or a tap did not move, see bits below
  decelHeldS @107 :Float32;         # accumulated presence of each raw coast condition (triggerHeldS reports only the first)
  closingHeldS @108 :Float32;
  predHeldS @109 :Float32;

  # driver accel press and the cap hold (v0.3)
  capHoldActive @110 :Bool;         # cap entry is being held off after a driver accel press; false on every disengaged row
  capHoldRemainingS @111 :Float32;  # seconds until the hold times out (CAP_ACCEL_HOLD_S after the LAST press: 60 s in v0.3, 30 s from v0.4); 0 when not active
  driverAccelPressCount @112 :UInt16;  # cumulative accel presses: vDriver steps up while engaged, steps on consecutive cycles counted once; wraps

  # cumulative chatter counters (never reset while plannerd runs; wrap at 65535)
  tapStartsAccel @113 :UInt16;
  tapStartsDecel @114 :UInt16;
  tapRunCount @115 :UInt16;         # runs of same-direction tap starts less than 1.0 s apart (shadow_eval "moves")
  tapReversalCount @116 :UInt16;    # consecutive runs in opposite directions (shadow_eval "reversals")

  # lead identity
  leadSwitchCount @117 :UInt16;     # cumulative lead switches. v0.3: lead became valid, or the range jumped 4 m in ONE cycle beyond what
                                    # vRel explains (counts range flicker; 351 in 4 min on route 3c in rain). v0.4: lead came back
                                    # after 1.5 s without one, or the median range of the last 0.5 s differs from the median of the
                                    # 0.5 s before by more than max(4 m, 15% of range) beyond what vRel explains
  leadAgeS @118 :Float32;           # seconds since the last such event, saturates at 600 (v0.4: a range step is seen about 0.3 s late)
  leadJumpM @119 :Float32;          # size of the last jump, m; negative = range jumped closer, positive = farther; 0 = lead came back

  # bookkeeping
  tPolicyNs @120 :UInt64;           # the clock the policy ran on (modelV2 logMonoTime); the sweep cache key
  virtualOffsetPendingMph @121 :Int16;  # landed plus in-flight taps, the offset the policy planned against
  offsetDiscardedMph @122 :Int16;   # last non-zero virtual offset thrown away by a reset (driver button, cancel, disengage), latched
  forcedReleaseCount @123 :UInt16;  # cumulative timeGapForcedRelease events

  # range-collapse (cut-in) trigger, v0.3: what it tests
  gapRef @124 :Float32;             # m, largest range to a valid lead over the last CUTIN_WINDOW_S (the gap being held); 0 = none
  gapRatio @125 :Float32;           # leadOne.dRel / gapRef; the trigger needs it at or under CUTIN_GAP_RATIO; 0 = no valid lead
  cutInHeldS @126 :Float32;         # accumulated presence of the range-collapse condition

  # ---- v0.4 additions (append-only; every field reads 0 on a v0.3 or older log)
  capEntryHeldS @127 :Float32;      # consecutive seconds the cap entry test on the lead (capGateMask bits 0 to 2 clear) has been
                                    # true; a cap may start at CAP_ENTER_PERSIST_S. Runs on every row, saturates at 60
  offsetDiscardCount @128 :UInt16;  # cumulative count of non-zero virtual offsets thrown away by a reset (driver button, cancel,
                                    # disengage, restore complete, shadow switched off); offsetDiscardedMph holds the last one; wraps

  # ---- v0.5 additions (append-only; every field reads 0 / false on a v0.4 or older log)
  blinkerOn @129 :Bool;             # carState.leftBlinker or rightBlinker this cycle, the policy input behind the blinker rules

  # ---- live traffic cap, stage 0 (append-only; every field reads 0 / false on a v0.5 or older log and on every row of a
  # drive that was not armed when plannerd started). docs/live_cap_design.md sections 7.2 and 15. Written by plannerd.
  # The tap bridge in card reads liveArmed, liveSessionId, liveTapSeq, liveTapDir, liveTapPurpose and liveTapDashMph
  # and nothing else of this struct; no limit is carried here (the bridge has its own).
  liveLogicVersion @130 :UInt16;    # live_constants.LIVE_LOGIC_VERSION on armed rows
  liveArmed @131 :Bool;             # armed at start and not disarmed since
  liveArmWord @132 :UInt8;          # 0 none, 1 test, 2 once, 3 keep (latched at start)
  liveSessionId @133 :UInt32;       # random, drawn when plannerd started; never 0 when armed
  liveTapSeq @134 :UInt32;          # rises by exactly one for each tap asked for
  liveTapDir @135 :Int8;            # direction of the tap liveTapSeq last rose for: 1 accel, -1 decel
  liveTapPurpose @136 :UInt8;       # 1 cap, 2 restore, 3 watchdog (section 6), 4 tap test, 5 cap watchdog (section 9.1)
  liveTapDashMph @137 :Int16;       # the dash set speed that request was computed against
  liveState @138 :UInt8;            # 0 off, 1 disarmed, 2 waiting, 3 capping, 4 restoring, 5 cap out, 6 paused, 7 lockout,
                                    # 8 engagement stopped, 9 hard latched, 10 tap test, 11 tap test done
  liveStopKind @139 :UInt8;         # 0 none, 1 pause, 2 cap out, 3 engagement, 4 hard latch, 5 disarmed
  liveStopCause @140 :UInt8;        # live_controller.SC_*: 1 two missed taps, 2 misread tap, 3 dash above D, 4 unknown change
                                    # twice, 5 unknown change, 6 ACC drop after a tap, 7 ACC drop, 8 ACC fault after a tap,
                                    # 9 ICBM on, 10 exception, 11 budget, 12 budget off for the drive, 13 planner gap,
                                    # 14 disarm, 15 to 17 tap test (driver, missed, ended wrong), 18 metric, 19 and 20 not
                                    # used, 21 an accel tap never answered left the dash under D (engagement stopped),
                                    # 22 the drive's allowance of ignored decel taps is used up (cap off for the drive),
                                    # 23 the third stop 21 of the drive (engagement stopped, cap off for the drive)
  liveCapEnvMask @141 :UInt16;      # one bit per FAILING row of the cap envelope (live_controller.CE_*)
  liveRestoreEnvMask @142 :UInt16;  # one bit per FAILING row of the restore envelope (live_controller.RE_*)
  liveDashMph @143 :Int16;          # the real dash set speed, whole mph
  liveDMph @144 :Int16;             # D, the driver's target; 0 while unknown
  liveChosenMph @145 :Int16;        # the last number the driver chose, kept across the stops that forget D (the message)
  liveTMph @146 :Int16;             # live cap target T; 0 outside a cap. The shadow instance's is shadowTargetMph
  livePolicyState @147 :UInt8;      # State of the live policy instance (coast entry off)
  livePolicyTargetMph @148 :Int16;
  liveTapsRequested @149 :UInt16;   # cumulative, wrap
  liveTapsConfirmed @150 :UInt16;
  liveTapsLate @151 :UInt16;        # confirmed after the tap's own window, inside 2.0 s
  liveTapsMissed @152 :UInt16;
  liveLastLatencyMs @153 :UInt16;   # request to classified dash change, last confirmed tap (includes the 0.1 s settle)
  liveUnknownChanges @154 :UInt16;
  liveBudgetUsed @155 :UInt8;       # cap taps in the last 60 s
  liveReversals @156 :UInt8;        # reversals among them
  liveBudgetStops @157 :UInt8;
  liveLockoutLeftS @158 :Float32;
  liveLowNoCapS @159 :Float32;      # cumulative seconds with the dash below D and no cap active
  liveWatchdogNear @160 :UInt16;    # section 6 watchdog taps with the dash within 3 mph of the truck (must stay 0)
  liveWatchdogLead @161 :UInt16;    # ... with the truck held back (expected)
  liveWatchdogCap @162 :UInt16;     # section 9.1 moves
  liveMessage @163 :Bool;           # the screen event is being published on this row
  liveErrorCount @164 :UInt16;      # exceptions in the live controller (each is a hard latch)
  liveTestStep @165 :UInt8;         # taps of the tap test asked for so far

  # ---- DASM tap, LOG ONLY (append-only; every field reads 0 on a log from before the tap, which dasmTapState 0 says).
  # docs/dasm_logging_design.md option C: the camera and radar module's own display bytes, read by a read-only `can`
  # subscriber inside the shadow (ram_shadow/dasm_tap.py) after the decision of the cycle is final. Nothing reads these
  # fields on the device and no decision uses them.
  dasmRangeM @166 :UInt8;           # DAS_4 (0x0E8, bus 2) byte 7 as sent: range to the module's own target, m; 254, 255 = no target
  dasmTargetKph @167 :UInt8;        # DAS_5 (0x0A3, bus 2) byte 3 as sent: that target's speed, kph (the set speed with no target)
  dasmFlags @168 :UInt8;            # bit 0 = DAS_4 byte 3 mask 0x40 (DBC bit 30, the module has a target), bit 1 = DAS_4 byte 5
                                    # mask 0x04 (DBC bit 42, target inside about 80 m), bit 2 = a DAS_4 frame arrived this cycle,
                                    # bit 3 = a DAS_5 frame arrived this cycle, bit 4 = DAS_4 byte 5 mask 0x01 (the distance
                                    # setting), bit 5 = target present by the tools' rule (range under 254, frame not all zero),
                                    # bit 6 = the tap counted a fault in this cycle and runs on (a bad message, a raising
                                    # socket); the values of the row are good ones. Rows with bit 6 = faults of the tap
  dasmRangeAgeMs @169 :UInt16;      # age of the DAS_4 frame behind the values, ms; 65535 = none seen yet
  dasmSpeedAgeMs @170 :UInt16;      # age of the DAS_5 frame, the same
  dasmTapState @171 :UInt8;         # 0 off (shadow off, or no tap in this process), 1 running, 2 no socket, 3 switched off after
                                    # DASM_ERROR_LIMIT faults (every later row, values 0), 4 switched off over its time budget.
                                    # 3 is also the row of a fault that got past the tap and was caught by the guard in
                                    # shadow.py (counted in errorCount, lastError "dasm: ..."). A fault counted inside the
                                    # tap leaves the state at 1 and sets dasmFlags bit 6 on its row. Once switched off (3 or
                                    # 4) it stays off until plannerd starts again, whatever the kill file does
  dasmTapEvents @172 :UInt8;        # `can` messages decoded this cycle (most are skipped undecoded: neither frame in them)
  dasmTapDropped @173 :UInt16;      # cumulative `can` messages left undecoded by the DASM_MAX_EVENTS bound (a planner stall); wraps
  dasmTapUs @174 :UInt16;           # time the tap took this cycle, microseconds, saturates at 65535
  dasmNeededDecel @175 :Float32;    # m/s2 to match the target's speed DASM_GAP_S behind it, from vEgo and the two bytes; 0 = no
                                    # target, not slower, or a frame older than DASM_STALE_MS. Log only

  # coastGateMask bits: 0 lead not valid, 1 time gap above COAST_TIME_GAP_MAX_S, 2 lead faster than ego plus margin,
  #   3 lead prob below COAST_PROB_MIN, 4 lead decel under its threshold, 5 closing under its threshold,
  #   6 predicted drop under its threshold, 7 a raw condition present but persistence not met,
  #   8 driver pause (gas or button), 9 below V_MIN_ACTIVE_MPH or standstill, 10 far-gap threshold in force (v0.3),
  #   11 lead-switch guard (reserved), 12 to 15 unused. Bits 2 to 6 and 10 are only evaluated when bits 0 and 1 are clear.
  # capGateMask bits: 0 lead not valid, 1 time gap above CAP_TIME_GAP_MAX_S, 2 lead not CAP_ENTER_GAP_MPH slower,
  #   3 lead not CAP_EXIT_GAP_MPH slower (cleared), 4 accel hold active (v0.3; from v0.4 clear on disengaged rows), 5 lost-hold timer running,
  #   6 target limited by ego plus CAP_EGO_MARGIN_MPH (v0.3), 7 target limited by the driver's set speed
  # moveBlockMask bits: 0 hysteresis, 1 dwell, 2 reversal dwell, 3 upward first set held at the virtual dash,
  #   4 upward move refused inside a coast, 5 policy floor clamp, 6 yield to a lower SLA/SCC target,
  #   7 (v0.5, not a block) an upward move went through by the opening rule: the lead was pulling away at
  #   OPEN_CLOSING_MS or more, REVERSAL_DWELL_UP_OPEN_S had passed and REVERSAL_DWELL_UP_S had not; bits 1 and 2 are clear then,
  #   8 scheduler tap gap, 9 scheduler cadence cap, 10 scheduler accel not allowed, 11 scheduler floor

  struct LeadSnapshot {
    present @0 :Bool;
    dRel @1 :Float32;
    vRel @2 :Float32;               # lead minus ego. v0.1 to v0.4 logs: limited to -10 m/s (a faster approach reads exactly -10);
                                    # from v0.5 (logicVersion 48 on) the range is -60 to 60
    vLead @3 :Float32;
    aLeadK @4 :Float32;
    aLeadTau @5 :Float32;
    modelProb @6 :Float32;
  }

  enum State {
    disabled @0;
    idle @1;
    trafficCap @2;
    earlyCoast @3;
    restore @4;
    pausedOverride @5;
  }

  enum Reason {
    none @0;
    notRamPlatform @1;
    paramOff @2;
    cruiseOff @3;
    standstill @4;
    belowMinSpeed @5;
    noLead @6;
    leadFar @7;
    leadLowProb @8;
    leadNotSlower @9;
    capping @10;
    coastClosing @11;
    coastLeadDecel @12;
    coastPredicted @13;
    restoring @14;
    restoreComplete @15;
    gasPressed @16;
    brakePressed @17;
    driverButton @18;
    cancel @19;
    yieldLowerSource @20;
    error @21;
    coastCutIn @22;                 # v0.3: range collapse relative to the gap being held (a cut-in)
    capHold @23;                    # v0.3: idle behind a slower lead because the cap is held out after a driver accel press
  }

  enum Press {
    none @0;
    accel @1;
    decel @2;
  }

  enum ExitCause {
    none @0;
    coastTriggerGoneToCap @1;       # no raw trigger for COAST_EXIT_HOLD_S, cap entry test passed
    coastTriggerGoneToRestore @2;   # no raw trigger for COAST_EXIT_HOLD_S, no cap
    capLeadCleared @3;              # valid lead within CAP_EXIT_GAP_MPH of the driver's set speed
    capLeadAbsent @4;               # no lead (or a low-probability one) for LEAD_LOST_HOLD_S. For @4 to @6 the cause is what
                                    # started the lost timer, not what the last cycle saw
    capLeadFar @5;                  # lead beyond LEAD_MAX_DIST_M for LEAD_LOST_HOLD_S
    capTimeGap @6;                  # time gap above CAP_TIME_GAP_MAX_S for LEAD_LOST_HOLD_S
    capToCoast @7;                  # a gated coast trigger took over
    restoreComplete @8;
    restoreToCap @9;
    restoreToCoast @10;
    driverButton @11;
    driverGas @12;
    driverBrake @13;
    cancel @14;
    cruiseOff @15;
    belowMinSpeed @16;
    standstill @17;
    shadowOff @18;                  # kill file or param
    error @19;                      # reserved; a controller fault does not reach the policy
  }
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
