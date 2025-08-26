#include "multi_encoder_estimator.hpp"

MultiEncoderEstimator::MultiEncoderEstimator(int encoderRes, double gearRatio, int maxRotations, int errorThreshold)
    : encoder_resolution_(encoderRes),
    gear_ratio_(gearRatio),
    max_rotations_(maxRotations),
    error_threshold_(errorThreshold),
    sensor1_offset_(0),
    sensor2_offset_(0)
{
}

int MultiEncoderEstimator::circularDiff(int a, int b, int mod) const {
    int diff = std::abs(a - b);
    return std::min(diff, mod - diff);
}

bool MultiEncoderEstimator::estimateAbsolutePulses(int sensor1, int sensor2, long &estimatedPulses) const {
    bool found = false;
    int bestError = std::numeric_limits<int>::max();
    long bestCandidate = 0;

    int adjusted_sensor1 = sensor1 - sensor1_offset_;
    int adjusted_sensor2 = sensor2 - sensor2_offset_;
    adjusted_sensor1 = adjusted_sensor1 < 0 ? adjusted_sensor1 + encoder_resolution_ : adjusted_sensor1;
    adjusted_sensor2 = adjusted_sensor2 < 0 ? adjusted_sensor2 + encoder_resolution_ : adjusted_sensor2;
    adjusted_sensor1 = adjusted_sensor1 >= encoder_resolution_ ? adjusted_sensor1 - encoder_resolution_ : adjusted_sensor1;
    adjusted_sensor2 = adjusted_sensor2 >= encoder_resolution_ ? adjusted_sensor2 - encoder_resolution_ : adjusted_sensor2;

    // sensor1 を基準として候補 n = sensor1 + k * encoder_resolution_ (k = 0,..., max_rotations_-1) を探索
    for (int k = 0; k < max_rotations_; ++k) {
        long candidate = adjusted_sensor1 + static_cast<long>(k) * encoder_resolution_;
        // sensor2 の予測値: round(gear_ratio_ * candidate) を modulo 演算
        int predictedSensor2 = static_cast<int>(std::round(gear_ratio_ * candidate)) % encoder_resolution_;
        int error = circularDiff(predictedSensor2, adjusted_sensor2, encoder_resolution_);
        if (error < bestError) {
            bestError = error;
            bestCandidate = candidate;
            found = true;
        }
    }

    if (found && bestError <= error_threshold_) {
        estimatedPulses = bestCandidate;
        return true;
    }
    return false;
}

bool MultiEncoderEstimator::estimateRotation(int sensor1, int sensor2, double &rotation) const {
    long absolutePulses = 0;
    if (estimateAbsolutePulses(sensor1, sensor2, absolutePulses)) {
        rotation = static_cast<double>(absolutePulses) / encoder_resolution_;
        
        return true;
    }
    return false;
}

void MultiEncoderEstimator::setEncoderResolution(int res) {
    encoder_resolution_ = res;
}

void MultiEncoderEstimator::setGearRatio(double ratio) {
    gear_ratio_ = ratio;
}

void MultiEncoderEstimator::setMaxRotations(int rotations) {
    max_rotations_ = rotations;
}

void MultiEncoderEstimator::setErrorThreshold(int threshold) {
    error_threshold_ = threshold;
}

void MultiEncoderEstimator::setOffset(int sensor1, int sensor2) {
    sensor1_offset_ = sensor1 + encoder_resolution_ / 2;
    sensor2_offset_ = sensor2 + encoder_resolution_ / 2;
    sensor1_offset_ = sensor1_offset_ >= encoder_resolution_ ? sensor1_offset_ - encoder_resolution_ : sensor1_offset_;
    sensor2_offset_ = sensor2_offset_ >= encoder_resolution_ ? sensor2_offset_ - encoder_resolution_ : sensor2_offset_;
}
