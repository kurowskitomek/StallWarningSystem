#include <gtest/gtest.h>
#include <math.h>
#include "KalmanFilter.hpp"
#include "Matrix.hpp"
#include "Vector.hpp"
#include <vector>
#include <iostream>

const std::vector<kf::Vector> z_list = {
    {301.50, -401.46},
    {298.23, -375.44},
    {297.83, -346.15},
    {300.42, -320.20},
    {301.94, -300.08},
    {299.50, -274.12},
    {305.98, -253.45},
    {301.25, -226.40},
    {299.73, -200.65},
    {299.20, -171.62},
    {298.62, -152.11},
    {301.84, -125.19},
    {299.60, -93.40},
    {295.30, -74.79},
    {299.30, -49.12},
    {301.95, -28.73},
    {296.30, 2.99},
    {295.11, 25.65},
    {295.12, 49.86},
    {289.90, 72.87},
    {283.51, 96.34},
    {276.42, 120.4},
    {264.22, 144.69},
    {250.25, 168.06},
    {236.66, 184.99},
    {217.47, 205.11},
    {199.75, 221.82},
    {179.70, 238.30},
    {160.00, 253.02},
    {140.92, 267.19},
    {113.53, 270.71},
    {93.68, 285.86},
    {69.71, 288.48},
    {45.93, 292.90},
    {20.87, 298.77},
};

void setupKalmanFilterTest(kf::KalmanData &data)
{
    data.I = kf::Identity(6);

    const float dt = 1.0;
    const float sigma_a = 0.2;
    const float sigma_x_m = 3.0;

    data.F = {{1.0, dt, 0.5 * dt * dt, 0.0, 0.0, 0.0},
              {0.0, 1.0, dt, 0.0, 0.0, 0.0},
              {0.0, 0.0, 1.0, 0.0, 0.0, 0.0},
              {0.0, 0.0, 0.0, 1.0, dt, 0.5 * dt * dt},
              {0.0, 0.0, 0.0, 0.0, 1.0, dt},
              {0.0, 0.0, 0.0, 0.0, 0.0, 1.0}};

    data.F_T = tp(data.F);

    data.H = {{1.0, 0.0, 0.0, 0.0, 0.0, 0.0},
              {0.0, 0.0, 0.0, 1.0, 0.0, 0.0}};

    data.H_T = tp(data.H);

    data.R = {{sigma_x_m * sigma_x_m, 0.0},
              {0.0, sigma_x_m * sigma_x_m}};

    data.P = {{500, 0.0, 0.0, 0.0, 0.0, 0.0},
              {0.0, 500, 0.0, 0.0, 0.0, 0.0},
              {0.0, 0.0, 500, 0.0, 0.0, 0.0},
              {0.0, 0.0, 0.0, 500, 0.0, 0.0},
              {0.0, 0.0, 0.0, 0.0, 500, 0.0},
              {0.0, 0.0, 0.0, 0.0, 0.0, 500}};

    kf::Matrix Qa = {{0, 0, 0, 0, 0, 0},
                     {0, 0, 0, 0, 0, 0},
                     {0, 0, 1, 0, 0, 0},
                     {0, 0, 0, 0, 0, 0},
                     {0, 0, 0, 0, 0, 0},
                     {0, 0, 0, 0, 0, 1}};

    Qa *= sigma_a * sigma_a;

    data.Q = data.F * Qa * tp(data.F);

    data.x_hat = {0.0,
                  0.0,
                  0.0,
                  0.0,
                  0.0,
                  0.0};

    kf::Vector z = {0.0,
                    0.0};
    data.z = z;
}

void runKalman(kf::KalmanFilter &filter, kf::Vector z)
{
    kf::KalmanData &data = filter.getData();
    data.z = z;
    filter.kalmanUpdate();
    filter.kalmanPredict();
}

TEST(KalmanFilterTest, PredictEstimateWorks)
{
    // Arrange
    kf::Vector x_hat = {-7.05,
                        -26.73,
                        -0.74,
                        298.89,
                        0.17,
                        -1.87};

    kf::KalmanData _data;
    setupKalmanFilterTest(_data);
    kf::KalmanFilter filter(_data);

    // Act
    for (const auto &z : z_list)
        runKalman(filter, z);

    // Assert
    kf::KalmanData data = filter.getData();

    for (int i = 0; i < 6; i++)
        EXPECT_NEAR(x_hat(i), data.x_hat(i), 0.01);
}

TEST(KalmanFilterTest, PredictCovarianceWorks)
{
    // Arrange
    kf::Matrix P = {{11.25, 4.5, 0.9, 0.0, 0.0, 0.0},
                    {4.5, 2.4, 0.6, 0.0, 0.0, 0.0},
                    {0.9, 0.6, 0.2, 0.0, 0.0, 0.0},
                    {0.0, 0.0, 0.0, 11.25, 4.5, 0.9},
                    {0.0, 0.0, 0.0, 4.5, 2.4, 0.6},
                    {0.0, 0.0, 0.0, 0.9, 0.6, 0.2}};

    kf::KalmanData _data;
    setupKalmanFilterTest(_data);
    kf::KalmanFilter filter(_data);

    // Act
    for (const auto &z : z_list)
        runKalman(filter, z);

    // Assert
    kf::KalmanData data = filter.getData();

    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++)
            EXPECT_NEAR(P(i, j), data.P(i, j), 0.01);
}

TEST(KalmanFilterTest, UpdateKalmanGainWorks)
{
    // Arrange
    kf::Matrix K = {{0.5556, 0},
                    {0.2222, 0},
                    {0.0444, 0},
                    {0, 0.5556},
                    {0, 0.2222},
                    {0, 0.0444}};

    kf::KalmanData _data;
    setupKalmanFilterTest(_data);
    kf::KalmanFilter filter(_data);

    // Act
    for (const auto &z : z_list)
        runKalman(filter, z);

    // Assert
    kf::KalmanData data = filter.getData();

    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 2; j++)
            EXPECT_NEAR(K(i, j), data.K(i, j), 0.01);
}

TEST(KalmanFilterTest, UpdateEstimateWorks)
{
    // Arrange
    kf::Vector x_hat = {19.3,
                        -25.99,
                        -0.74,
                        297.79,
                        2.03,
                        -1.86};

    kf::KalmanData _data;
    setupKalmanFilterTest(_data);
    kf::KalmanFilter filter(_data);

    // Act
    for (int i = 0; i < 35; i++)
    {
        kf::KalmanData &data = filter.getData();
        data.z = z_list[i];
        filter.kalmanUpdate();

        if (i < 34)
            filter.kalmanPredict();
    }

    // Assert
    kf::KalmanData data = filter.getData();

    for (int i = 0; i < 6; i++)
        EXPECT_NEAR(x_hat(i), data.x_hat(i), 0.01);
}

TEST(KalmanFilterTest, UpdateCovarianceWorks)
{
    kf::Matrix P = {{5.0, 2.0, 0.4, 0.0, 0.0, 0.0},
                    {2.0, 1.4, 0.4, 0.0, 0.0, 0.0},
                    {0.4, 0.4, 0.16, 0.0, 0.0, 0.0},
                    {0.0, 0.0, 0.0, 5.0, 2.0, 0.4},
                    {0.0, 0.0, 0.0, 2.0, 1.4, 0.4},
                    {0.0, 0.0, 0.0, 0.4, 0.4, 0.16}};

    kf::KalmanData _data;
    setupKalmanFilterTest(_data);
    kf::KalmanFilter filter(_data);

    // Act
    for (int i = 0; i < 35; i++)
    {
        kf::KalmanData &data = filter.getData();
        data.z = z_list[i];
        filter.kalmanUpdate();

        if (i < 34)
            filter.kalmanPredict();
    }

    // Assert
    kf::KalmanData data = filter.getData();

    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++)
            EXPECT_NEAR(P(i, j), data.P(i, j), 0.01);
}