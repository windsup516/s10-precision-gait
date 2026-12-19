// Deterministic simulation calibration. Units: m, rad, s, N, Nm.
#pragma once
namespace s10precise {
struct Parameters {
    double T, swing, lift, height, ratio, shift, width, roll, pitch;
    double yscale, ybias, xscale, wscale, kp, kd, wd, forward;
    double settle, ramp, grav, blend, lead, initial, spin, camber, slope;
    double dg, dp, dx, krot, dyaw, tracking, rate, diagonal, shape, rmix;
};

// For lateral stepping only, ybias is the part of the stance-width
// change made during each leg's first swing, wscale is the initial
// shift fraction, and initial selects the diagonal that lifts first.
// ramp and blend set body travel on the first stance and entry.
inline constexpr Parameters tunes[3] = {
    { // straight rolling
        1, 0.36, 0.015, 0.342975781, 0.745122697, 0.000823997078, -0.0213029943, 0.258426581, -0.0502173451,
        1, 0, 1.02377416, 1, 0.515475865, 0.114499137, 1.37575739, 0,
        0.404262918, 0.7, 0.600754604, 0.55, 0, 0, 0, 0.497034435, 0.7,
        0, 0, 0, 1, 1.85993199, 0.637503026, 0.014662894, 0, 0, 0,
    },
    { // lateral stepping
        1.08128270335, 0.438522764569, 0.0171156145664, 0.339256611512, 0.890193112726, 0.00698657801038, -0.047086179186, -0.759219266027, -0.445610601847,
        0.805021054609, 1.05686073573, 1, 0.490033708771, 1.86733481753, 0.059011099131, 2.99459420537, -0.000388892155813,
        0.19, 0.437278611454, 0.453500072598, 1.51304110584, 0.0645801760086, 0.979492478628, 0.760541322228, 1.12028514768, 0.931688610598,
        0.00794216205137, -0.0056116915008, 0.630791477551, 1.6519098482, 3.39717209496, 2.56287866168, 0.0980588233343, -0.0175902903164, 0.0493611204478, -0.226164583867,
    },
    { // yaw stepping
        1.2301393, 0.285683171, 0.0186849244, 0.338103951, 0.921801781, 0.0260422336, -0.0430249175, -0.116563213, 0.682486786,
        1.07723672, 0.00225486597, 1, 0.990340606, 1.88144357, 0.100877044, 0.320290962, 0.00177792599,
        0.831446023, 0.799603861, 0.233874853, 0.391263545, 0.0115230076, 0.252507419, 0.281234294, 0.679149932, 0.0745117281,
        0.0142906864, -0.0067370174, 0.416418624, 1, 0.959841485, 1.18704919, 0.0674300722, -0.0191273786, 0.121001705, -0.112056994,
    },
};

// Encoder travel estimate and bounded speed correction (m and s).
inline constexpr double camber_arm = 0.090051687581;
inline constexpr double contact_band = 0.000155013153046;
inline constexpr double distance_gain = 1.39608504861;
inline constexpr double distance_leak = 0.0327694462004;
inline constexpr double trim_alpha = 0.0644686100028;
}  // namespace s10precise
