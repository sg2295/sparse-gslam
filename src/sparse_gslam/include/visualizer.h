#pragma once

#include <memory>

struct SlamConfig;
class Drone;

class Visualizer {
   public:
    Visualizer(Drone& drone, const SlamConfig& config) noexcept;
    ~Visualizer();
    void visualize_landmarks(double stamp);
    void start(int rate);
    void stop();

   private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
