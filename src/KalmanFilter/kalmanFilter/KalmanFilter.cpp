#include <iostream>
#include <vector>
#include <cmath>
#include "KalmanFilter.hpp"

namespace kf
{
    int predictEstimate(KalmanData &data)
    {
        try
        {
            data.x_hat = data.F * data.x_hat;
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

    int predictCovariance(KalmanData &data)
    {
        try
        {
            data.P = data.F * data.P * data.F_T + data.Q;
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

    int updateKalmanGain(KalmanData &data)
    {
        try
        {
            Matrix PH_Ttemp = data.P * data.H_T;
            data.K = PH_Ttemp * inv(data.H * PH_Ttemp + data.R);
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

    int updateEstimate(KalmanData &data)
    {
        try
        {
            data.x_hat += data.K * (data.z - data.H * data.x_hat);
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

    int updateCovariance(KalmanData &data)
    {
        try
        {
            Matrix KH_temp = data.I - data.K * data.H;

            data.P = KH_temp * data.P * tp(KH_temp) + data.K * data.R * tp(data.K);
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

    int kalmanPredict(KalmanData &data)
    {
        int resultCode = predictEstimate(data);

        if (resultCode != 0)
            return -1;

        resultCode = predictCovariance(data);

        if (resultCode != 0)
            return -1;

        return 0;
    }

    int kalmanUpdate(KalmanData &data)
    {
        int resultCode = updateKalmanGain(data);

        if (resultCode != 0)
            return -1;

        resultCode = updateEstimate(data);

        if (resultCode != 0)
            return -1;

        resultCode = updateCovariance(data);

        if (resultCode != 0)
            return -1;

        return 0;
    }
}