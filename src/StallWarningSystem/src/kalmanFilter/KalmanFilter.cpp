#include <iostream>
#include <vector>
#include <cmath>
#include "KalmanFilter.hpp"
#include "../sensor/aoaSensor.hpp"

namespace kf
{
    float roundAngle(float angle)
    {
        return std::roundf(angle * 10.0) / 10.0;
    }

    DataPoint kalmanRun(
        KalmanFilter &filter,
        Measurement &measurement)
    {
        KalmanData &data = filter.getData();

        filter.kalmanPredict();
        data.z = {measurement.a};
        filter.kalmanUpdate();

        DataPoint dataPoint = {
            measurement.millis,
            measurement.a * 180.0 / M_PI,
            roundAngle(data.x_hat(2) * 180.0 / M_PI),
            data.x_hat(2) * 180.0 / M_PI,
            data.x_hat(1) * 180.0 / M_PI,
            data.x_hat(0) * 180.0 / M_PI};

        return dataPoint;
    }

    void kalmanSetup(KalmanData &data)
    {
        data.I = Identity(3);

        const float dt = AOA_INTERVAL / 1000.0;
        const float k_drag = 0.25;
        const float k_damp = 2.0;
        const float f_c = 2.0;
        const float tau_LPF = 1.0 / (2.0 * M_PI * f_c);
        const float sigma_xm = 5.63168e-4;
        const float sigma_omega = 1.9016536e-2;

        const kf::Matrix A = {{0, 1.0, 0.0},
                              {-k_drag, -k_damp, 0},
                              {1.0 / tau_LPF, 0.0, -1.0 / tau_LPF}};

        data.F = data.I + dt * A;

        data.F_T = tp(data.F);

        data.H = {{1.0, 0.0, 0.0}};
        data.H_T = tp(data.H);
        data.R = {{sigma_xm * sigma_xm}};
        data.P = {{1.0, 0.0, 0.0},
                  {0.0, 1.0, 0.0},
                  {0.0, 0.0, 1.0}};

        data.P *= M_PI * M_PI / 4.0;

        Matrix Qa = {{0, 0, 0},
                     {0, 1, 0},
                     {0, 0, 0}};

        Qa *= sigma_omega * sigma_omega;

        data.Q = data.F * Qa * tp(data.F);

        data.x_hat = {0.0,
                      0.0,
                      0.0};

        data.z = {0.0,
                  0.0,
                  0.0};
    }

    KalmanFilter::KalmanFilter(KalmanData &data) : _data(data)
    {
    }

    KalmanData &KalmanFilter::getData()
    {
        return _data;
    }

    int KalmanFilter::predictEstimate()
    {
        try
        {
            _data.x_hat = _data.F * _data.x_hat;
        }
        catch (const std::invalid_argument &iaEx)
        {
            std::cerr << iaEx.what() << '\n';
            return -1;
        }
        catch (const std::out_of_range &oorEx)
        {
            std::cerr << oorEx.what() << '\n';
            return -1;
        }

        return 0;
    }

    int KalmanFilter::predictCovariance()
    {
        try
        {
            _data.P = _data.F * _data.P * _data.F_T + _data.Q;
        }
        catch (const std::invalid_argument &iaEx)
        {
            std::cerr << iaEx.what() << '\n';
            return -1;
        }
        catch (const std::out_of_range &oorEx)
        {
            std::cerr << oorEx.what() << '\n';
            return -1;
        }

        return 0;
    }

    int KalmanFilter::updateKalmanGain()
    {
        try
        {
            Matrix PH_Ttemp = _data.P * _data.H_T;
            _data.K = PH_Ttemp * inv(_data.H * PH_Ttemp + _data.R);
        }
        catch (const std::invalid_argument &iaEx)
        {
            std::cerr << iaEx.what() << '\n';
            return -1;
        }
        catch (const std::out_of_range &oorEx)
        {
            std::cerr << oorEx.what() << '\n';
            return -1;
        }

        return 0;
    }

    int KalmanFilter::updateEstimate()
    {
        try
        {
            _data.x_hat += _data.K * (_data.z - _data.H * _data.x_hat);
        }
        catch (const std::invalid_argument &iaEx)
        {
            std::cerr << iaEx.what() << '\n';
            return -1;
        }
        catch (const std::out_of_range &oorEx)
        {
            std::cerr << oorEx.what() << '\n';
            return -1;
        }

        return 0;
    }

    int KalmanFilter::updateCovariance()
    {
        try
        {
            Matrix KH_temp = _data.I - _data.K * _data.H;

            _data.P =
                KH_temp * _data.P * tp(KH_temp) +
                _data.K * _data.R * tp(_data.K);
        }
        catch (const std::invalid_argument &iaEx)
        {
            std::cerr << iaEx.what() << '\n';
            return -1;
        }
        catch (const std::out_of_range &oorEx)
        {
            std::cerr << oorEx.what() << '\n';
            return -1;
        }

        return 0;
    }

    int KalmanFilter::kalmanPredict()
    {
        int resultCode = predictEstimate();

        if (resultCode != 0)
            return -1;

        resultCode = predictCovariance();

        if (resultCode != 0)
            return -1;

        return 0;
    }

    int KalmanFilter::kalmanUpdate()
    {
        int resultCode = updateKalmanGain();

        if (resultCode != 0)
            return -1;

        resultCode = updateEstimate();

        if (resultCode != 0)
            return -1;

        resultCode = updateCovariance();

        if (resultCode != 0)
            return -1;

        return 0;
    }
}