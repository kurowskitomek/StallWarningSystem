#ifndef __KF__
#define __KF__

#include "../linAlg/Matrix.hpp"
#include "../linAlg/Vector.hpp"

#define M_PI 3.14159265358979323846

namespace kf
{
    struct Measurement
    {
        int millis;
        double a;
    };

    struct Data
    {
        int millis;
        double a_raw;
        double a_kf_lpf;
        double w_kf;
        double a_kf;
    };

    struct KalmanData
    {
        Matrix F;
        Matrix R;
        Matrix Q;
        Matrix H;
        Matrix P;
        Matrix K;

        Matrix F_T;
        Matrix H_T;

        Matrix I;

        Vector x_hat;
        Vector z;
    };

    int predictEstimate(KalmanData &data);
    int predictCovariance(KalmanData &data);
    int updateKalmanGain(KalmanData &data);
    int updateEstimate(KalmanData &data);
    int updateCovariance(KalmanData &data);
    int kalmanPredict(KalmanData &data);
    int kalmanUpdate(KalmanData &data);
}

#endif // __KF__