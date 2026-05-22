#include "torque_buffer.hpp"

TorqueBuffer::TorqueBuffer(int max_size) : max_size_(max_size) {}

void TorqueBuffer::addTorque(double time, const Eigen::VectorXd& tau)
{
    std::lock_guard<std::mutex> lock(mutex_);
    buffer_.emplace_back(time, tau);
    
    if (buffer_.size() > max_size_) {
        buffer_.pop_front();
    }
}

std::deque<TorqueBuffer::TorqueData> TorqueBuffer::getBuffer() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return buffer_;
}

void TorqueBuffer::clear()
{
    std::lock_guard<std::mutex> lock(mutex_);
    buffer_.clear();
}

size_t TorqueBuffer::size() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return buffer_.size();
}
