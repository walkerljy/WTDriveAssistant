const P47D30 = {
  "model": "p-47d_30_china",
  "name": "P-47D-30",
  "referenceKmh": 500,
  "minSpeedRatio": 0.22, "maxSpeedRatio": 1.7,
  "delaySeconds": [0.05, 0.065, 0.05],
  "travelSeconds": [0.193, 0.283, 0.444],
  "maxTravelPerSecond": [8.6, 4.0, 6.9],
  "authorityStartKmh": [555, 555, 555],
  "authorityExponent": [2, 2, 2],
  "slowResponse": {
    "rangeKmh": [215, 300],
    "headingGain": 1.24, "yawGain": 3.5, "flapPitchPreview": 0.5
  },
  "flaps": [
    {"pct": 0,   "lift": 0,    "shiftDeg": 0,    "elevator": 0},
    {"pct": 20,  "lift": 0.508, "shiftDeg": 0.73, "elevator": 0},
    {"pct": 33,  "lift": 0.677, "shiftDeg": 0.856, "elevator": 0},
    {"pct": 100, "lift": 1.325, "shiftDeg": 1.84,  "elevator": 0}
  ],
  "flapPctPerSecond": 15,
  "lift": {
    "referenceKmh": 360, "base": 0.351, "alpha": 0.229,
    "lowSpeedBonus": 0, "fadeEndKmh": 470, "fadeWidthKmh": 110,
    "minDeg": -13, "maxDeg": 16, "stallDeg": 16, "stallWidthDeg": 12, "stallLoss": 0.85
  },
  "drag": {"base": 0.060, "induced": 0.019, "alpha": 0.20, "beta": 1.55, "stall": 0.35},
  "thrust": {"acceleration": 4.45, "heightScaleM": 12000, "speedLoss": 0.65},
  "side": {"bias": -0.020, "beta": -0.099, "rudder": -0.149, "yawRate": 0.0023, "limitDeg": 15},
  "roll": {
    "lowSpeedRangeKmh": [260, 460], "lowSpeedBoost": 0,
    "bias": -2.8, "aileron": 316, "rudder": -25.6, "stallLoss": 0.65,
    "beta": -18.64, "rollRate": -1.98, "yawRate": -0.027, "pq": -0.23
  },
  "pitch": {
    "push": 165.78, "pull": 297.82, "bias": 4.708, "alpha": -16.653,
    "pitchRate": -1.719, "pr": 0.588, "limitDeg": 55,
    "scaleMin": 0.7, "scaleMax": 1.4, "exponent": -0.5
  },
  "yaw": {"bias": 9.35, "rudder": 76.53, "beta": 5.63, "rollRate": 0.067, "yawRate": -1.08, "pq": -0.084},
  "rotation": {"pitchDeg": 12, "lead": 0.5, "pull": 0.55, "startKmh": 145, "fullKmh": 210},
  "control": {
    "slew": 3.5, "ramp": 0.65, "rollGain": 4, "pitchGain": 6, "yawGain": 5,
    "rollDamping": 0.28, "pitchDamping": 0.3, "yawDamping": 0.75,
    "alphaLead": 0.1, "betaLead": 0.12, "recovery": 0.28, "alphaLimitDeg": 15,
    "bankDeg": 78, "bankBoostDeg": 8, "bankGain": 5.5, "slipGain": 3.6,
    "bankRateGain": 1.7, "bankLead": 0.24, "rollRate": 85, "headingRate": 21,
    "slowBankGain": 1.25, "bankResponseKmh": [300, 450],
    "bankRelief": 0.45, "captureRangeDeg": [4, 14], "captureRangeKmh": [300, 450],
    "headingGain": 2.25, "headingLead": 0.18, "bankPrediction": 0.18,
    "pitchLead": 0.25, "pitchLeadBoost": 0.1, "elevationGain": 1.25, "elevationBoost": 0.75,
    "pushRate": 16, "pullRate": 24, "yawRate": 9,
    "loopYawRate": 6, "loopYawGain": 1.5, "loopEnterDeg": 45, "loopExitDeg": 30,
    "bankRangeKmh": [350, 450], "leadRangeKmh": [300, 450], "elevationRangeKmh": [260, 450],
    "gainRangeRatio": [0.7, 1], "alphaGain": 2, "pullThresholdDeg": 15
  }
};
