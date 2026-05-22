#pragma once

#include <deque>
#include <Eigen/Dense>
#include <mutex>
#include <chrono>

class TorqueBuffer
{
public:
    struct TorqueData {
        double timestamp;
        Eigen::VectorXd torques;
        
        TorqueData() : timestamp(0.0), torques(Eigen::VectorXd::Zero(6)) {}
        TorqueData(double t, const Eigen::VectorXd& tau) 
            : timestamp(t), torques(tau) {}
    };

    TorqueBuffer(int max_size = 3000);  // ~50 seconds at 60Hz
    
    void addTorque(double time, const Eigen::VectorXd& tau);
    
    std::deque<TorqueData> getBuffer() const;
    
    void clear();
    
    size_t size() const;

private:
    std::deque<TorqueData> buffer_;
    size_t max_size_;
    mutable std::mutex mutex_;
};
