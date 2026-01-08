#ifndef __KF__
#define __KF__

#include "../linAlg/Matrix.hpp"
#include "../linAlg/Vector.hpp"

namespace kf
{
    struct Measurement
    {
        int millis;
        double a;
    };

    struct DataPoint
    {
        int millis;
        double a_raw;
        double a_disp;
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

    void kalmanSetup(KalmanData &data);

    class KalmanFilter
    {
    private:
        KalmanData &_data;

        int predictEstimate();
        int predictCovariance();
        int updateKalmanGain();
        int updateEstimate();
        int updateCovariance();

    public:
        KalmanFilter(KalmanData &data);

        int kalmanPredict();
        int kalmanUpdate();

        KalmanData &getData();
    };

    DataPoint kalmanRun(
        KalmanFilter &filter,
        Measurement &measurement);
}

#endif // __KF__