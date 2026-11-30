#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stddef.h>

template <typename T, size_t Capacity>
class RingBuffer {
  static_assert(Capacity > 0, "RingBuffer capacity must be greater than 0");

private:
  T data_[Capacity];
  size_t head_ = 0;  // Index where the next element will be written
  size_t tail_ = 0;  // Index of the oldest element
  size_t count_ = 0; // Current number of stored elements

public:
  RingBuffer() = default;

  // Insert an item (overwrites the oldest item automatically if full)
  void push(const T& item) {
    data_[head_] = item;
    head_ = (head_ + 1) % Capacity;

    if (count_ == Capacity) {
      // Buffer was full; advance tail so it continues pointing to the oldest item
      tail_ = (tail_ + 1) % Capacity;
    } else {
      count_++;
    }
  }

  // Remove and retrieve the oldest item (FIFO). Returns false if empty.
  bool pop(T& outItem) {
    if (isEmpty()) {
      return false;
    }
    outItem = data_[tail_];
    tail_ = (tail_ + 1) % Capacity;
    count_--;
    return true;
  }

  // Read an item in chronological order without removing it (0 = oldest, size()-1 = newest)
  bool peek(size_t index, T& outItem) const {
    if (index >= count_) {
      return false;
    }
    size_t actualIndex = (tail_ + index) % Capacity;
    outItem = data_[actualIndex];
    return true;
  }

  // Access the most recently added item without removing it
  bool latest(T& outItem) const {
    if (isEmpty()) {
      return false;
    }
    size_t newestIndex = (head_ == 0) ? (Capacity - 1) : (head_ - 1);
    outItem = data_[newestIndex];
    return true;
  }

  // Reset the buffer to empty
  void clear() {
    head_ = 0;
    tail_ = 0;
    count_ = 0;
  }

  size_t size() const { return count_; }
  constexpr size_t capacity() const { return Capacity; }
  bool isEmpty() const { return count_ == 0; }
  bool isFull() const { return count_ == Capacity; }
};

#endif