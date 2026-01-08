#include <iostream>
#include <cmath>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cctype>
#include <deque>

#include "./kalmanFilter/KalmanFilter.hpp"

#define M_PI 3.14159265358979323846

void removeBOM(std::string &s)
{
    static const unsigned char bom[] = {0xEF, 0xBB, 0xBF};
    if (s.size() >= 3 &&
        (unsigned char)s[0] == bom[0] &&
        (unsigned char)s[1] == bom[1] &&
        (unsigned char)s[2] == bom[2])
    {
        s.erase(0, 3);
    }
}

std::string trim(const std::string &s)
{
    auto start = std::find_if_not(s.begin(), s.end(), ::isspace);
    auto end = std::find_if_not(s.rbegin(), s.rend(), ::isspace).base();
    return (start < end) ? std::string(start, end) : std::string();
}

std::vector<kf::Measurement> readCSV(const std::string &filename)
{
    std::vector<kf::Measurement> data;
    std::ifstream file(filename);

    if (!file.is_open())
    {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return data;
    }

    std::string line;
    while (std::getline(file, line))
    {
        kf::Measurement row;
        std::stringstream ss(line);
        std::string cell;

        for (int i = 0; std::getline(ss, cell, ';'); i++)
        {
            removeBOM(cell);
            cell = trim(cell);

            switch (i)
            {
            case 0:
                row.millis = std::stoi(cell);
                break;
            case 1:
                row.a = std::stod(cell);
                break;
            default:
                break;
            }
        }

        data.push_back(row);
    }

    file.close();
    return data;
}

kf::Vector measure(int i, std::vector<kf::Measurement> measurements)
{
    kf::Measurement measurement = measurements[i];
    kf::Vector z = {measurement.a * M_PI / 180.0};

    return z;
}

void logMeasurement(std::ofstream &output, kf::Data &measurement)
{
    output
        << measurement.millis << ";"
        << measurement.a_raw << ";"
        << measurement.a_kf_lpf << ";"
        << measurement.w_kf << ";"
        << measurement.a_kf << std::endl;
}

void kalmanRun(
    kf::KalmanData &data,
    std::vector<kf::Measurement> &measurements,
    std::ofstream &output)
{
    for (int i = 0; i < measurements.size(); i++)
    {
        data.z = measure(i, measurements);
        kf::kalmanPredict(data);
        kf::kalmanUpdate(data);

        kf::Data measurement = {
            measurements[i].millis,
            measurements[i].a,
            data.x_hat(2) * 180.0 / M_PI,
            data.x_hat(1) * 180.0 / M_PI,
            data.x_hat(0) * 180.0 / M_PI};

        logMeasurement(output, measurement);
    }
}

void kalmanSetup(kf::KalmanData &data)
{
    data.I = kf::Identity(3);

    float dt = 0.009;
    float k_drag = 0.25;
    float k_damp = 2.0;
    float f_c = 2.0;
    float tau_LPF = 1.0 / (2.0 * M_PI * f_c);
    float sigma_xm = 5.63168e-4;
    float sigma_omega = 1.9016536e-2;

    kf::Matrix A = {{0, 1.0, 0.0},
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

    kf::Matrix Qa = {{0, 0, 0},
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

int main()
{
    std::ofstream output("data.csv");

    if (!output.is_open())
    {
        std::cerr << "Failed to open file!" << std::endl;
        return 1;
    }

    output << "t" << ";" << "a_raw" << ";" << "a_kf_lpf" << ";" << "w_kf" << ";" << "a_kf" << std::endl;

    std::vector<kf::Measurement> measurements = readCSV("./AoACar.csv");

    kf::KalmanData data;

    kalmanSetup(data);
    kalmanRun(data, measurements, output);

    output.close();

    return 0;
}
