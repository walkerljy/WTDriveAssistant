const IL28 = {
  "model": "il_28_china",
  "name": "IL-28",
  "referenceKmh": 500,
  "minSpeedRatio": 0.22, "maxSpeedRatio": 1.7,
  "delaySeconds": [0.05, 0.05, 0.05],
  "travelSeconds": [0.191, 0.282, 0.420],
  "maxTravelPerSecond": [2.93, 2.30, 1.53],
  "authorityStartKmh": [505, 606, 603],
  "authorityExponent": [2.05, 2.23, 1.98],
  "slowResponse": {
    "rangeKmh": [215, 300],
    "headingGain": 1.24, "yawGain": 3.5
  },
  "flaps": [
    {"pct": 0,   "lift": 0,    "shiftDeg": 0,    "elevator": 0},
    {"pct": 20,  "lift": 0.65, "shiftDeg": 1.25, "elevator": 34},
    {"pct": 33,  "lift": 0.84, "shiftDeg": 0.90, "elevator": 50},
    {"pct": 100, "lift": 1.73, "shiftDeg": 2.75, "elevator": 47}
  ],
  "flapPctPerSecond": 9,
  "lift": {
    "referenceKmh": 360, "base": 0.36, "alpha": 0.18,
    "lowSpeedBonus": 0.16, "fadeEndKmh": 470, "fadeWidthKmh": 110,
    "minDeg": -13, "maxDeg": 14, "stallDeg": 12, "stallWidthDeg": 14, "stallLoss": 0.85
  },
  "drag": {"base": 0.038, "induced": 0.035, "alpha": 1.8, "beta": 1.2, "stall": 0.35},
  "thrust": {"acceleration": 3.15, "heightScaleM": 12000, "speedLoss": 0.16},
  "side": {"bias": 0, "beta": -0.164, "rudder": -0.64, "yawRate": 0.007, "limitDeg": 15},
  "roll": {
    "lowSpeedRangeKmh": [260, 460], "lowSpeedBoost": 0.8,
    "bias": 0, "aileron": 129, "rudder": -36.5, "stallLoss": 0.65,
    "beta": -8.32, "rollRate": -2.59, "yawRate": 1.8, "pq": -1.28
  },
  "pitch": {
    "push": 158, "pull": 330, "bias": -3, "alpha": -18.8,
    "pitchRate": -2.35, "pr": 0.7, "limitDeg": 55,
    "scaleMin": 0.7, "scaleMax": 1.4, "exponent": -0.85
  },
  "yaw": {"bias": 0, "rudder": 171, "beta": 25.5, "rollRate": 0.16, "yawRate": -2.15, "pq": 0.34},
  "rotation": {"pitchDeg": 12, "lead": 0.5, "pull": 0.7, "startKmh": 250, "fullKmh": 290},
  "control": {
    "slew": 3.5, "ramp": 0.65, "rollGain": 4, "pitchGain": 6, "yawGain": 5,
    "rollDamping": 0.28, "pitchDamping": 0.3, "yawDamping": 0.24,
    "alphaLead": 0.1, "betaLead": 0.12, "recovery": 0.28, "alphaLimitDeg": 13,
    "bankDeg": 78, "bankBoostDeg": 8, "bankGain": 5.5, "slipGain": 3.6,
    "bankRateGain": 1.7, "bankLead": 0.24, "rollRate": 56, "headingRate": 18,
    "slowBankGain": 1.25, "bankResponseKmh": [400, 550],
    "bankRelief": 0.45, "captureRangeDeg": [4, 14], "captureRangeKmh": [350, 500],
    "headingGain": 2.25, "headingLead": 0.18, "bankPrediction": 0.18,
    "pitchLead": 0.25, "pitchLeadBoost": 0.1, "elevationGain": 1.25, "elevationBoost": 0.75,
    "pushRate": 16, "pullRate": 20, "yawRate": 9,
    "loopYawRate": 6, "loopYawGain": 1.5, "loopEnterDeg": 45, "loopExitDeg": 30,
    "bankRangeKmh": [400, 500], "leadRangeKmh": [350, 500], "elevationRangeKmh": [300, 500],
    "gainRangeRatio": [0.7, 1], "alphaGain": 2, "pullThresholdDeg": 15
  }
};
