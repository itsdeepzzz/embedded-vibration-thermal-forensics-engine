#ifndef RING_BUFFER_HPP
#define RING_BUFFER_HPP

#include <cstddef>
#include <cstdint>

struct SensorSample {
    uint64_t timestamp_us;
    float ax;
    float ay;
    float az;
    float temp_c;
    bool valid;
};

template <typename T, std::size_t Capacity>
class RingBuffer {
public:
    RingBuffer() : head_(0), count_(0) {}

    void push(const T& item) {
        buffer_[head_] = item;
        head_ = (head_ + 1) % Capacity;
        if (count_ < Capacity) {
            ++count_;
        }
    }

    std::size_t size() const { return count_; }
    constexpr std::size_t capacity() const { return Capacity; }
    bool isFull() const { return count_ == Capacity; }

    void clear() {
        head_ = 0;
        count_ = 0;
    }

    // index 0 = oldest item currently in buffer, size()-1 = newest item
    const T& getOrdered(std::size_t index) const {
        std::size_t start = (count_ == Capacity) ? head_ : 0;
        std::size_t pos = (start + index) % Capacity;
        return buffer_[pos];
    }

private:
    T buffer_[Capacity];
    std::size_t head_;
    std::size_t count_;
};

#endif